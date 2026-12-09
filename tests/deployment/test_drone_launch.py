"""The drone launch without a ROS installation."""

import importlib.util
import json
import math
import re
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

REPO = Path(__file__).parents[2]


@pytest.fixture
def drone_launch(monkeypatch):
    def action(*args, **kwargs):
        return SimpleNamespace(args=args, **kwargs)

    for name, attributes in {
        "launch": {"LaunchDescription": list},
        "launch.actions": {"ExecuteProcess": action},
        "launch_ros": {},
        "launch_ros.actions": {"Node": action},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.syspath_prepend(str(REPO / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(REPO / "swarmdeck_ros/src"))
    spec = importlib.util.spec_from_file_location(
        "drone_launch_under_test", REPO / "deploy/drone/drone.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_ego_reads_the_drones_own_odometry_and_odom_frame_cloud(drone_launch):
    remaps = dict(drone_launch.ego_remappings("robot_4", 0))
    assert remaps["odom_world"] == "/robot_4/odom"
    assert remaps["grid_map/odom"] == "/robot_4/odom"
    assert remaps["grid_map/cloud"] == "/robot_4/scan/points_odom"
    assert remaps["grid_map/cloud_origin"] == "/robot_4/scan/origin_odom"
    # Drones share trajectories with each other on one topic.
    assert remaps["planning/broadcast_bspline_from_planner"] == "/ego/broadcast_bspline"
    assert remaps["planning/broadcast_bspline_to_planner"] == "/ego/broadcast_bspline"


def test_each_drone_starts_after_the_previous_one_on_shared_topics(drone_launch):
    first = dict(drone_launch.ego_remappings("robot_2", 0))
    second = dict(drone_launch.ego_remappings("robot_5", 1))
    # Drone 0 publishes its first trajectory where drone 1 listens for it.
    assert first["drone_0_planning/swarm_trajs"] == "/ego/drone_0_planning/swarm_trajs"
    assert second["drone_0_planning/swarm_trajs"] == "/ego/drone_0_planning/swarm_trajs"
    assert second["drone_1_planning/swarm_trajs"] == "/ego/drone_1_planning/swarm_trajs"
    assert "drone_1_planning/swarm_trajs" not in first


def test_launch_remaps_only_relative_names(drone_launch):
    planner, server = drone_launch.ego_nodes("robot_4", 1, 3.0, 3.0)
    keys = [key for key, _ in planner.remappings + server.remappings]
    assert not [key for key in keys if key.startswith("/")]


def test_traj_server_feeds_the_setpoint_bridge(drone_launch):
    planner, server = drone_launch.ego_nodes("robot_4", 0, 3.0, 3.0)
    assert planner.executable == "ego_planner_node"
    assert server.executable == "traj_server"
    assert planner.namespace == server.namespace == "/robot_4/ego"
    assert ("position_cmd", "/robot_4/flight/position_cmd") in server.remappings
    assert ("planning/bspline", "planning/bspline") in server.remappings


def test_planner_speed_and_frame_come_from_the_caller(drone_launch):
    params = drone_launch.ego_parameters("robot_4", 1, 5.0, 3.5)
    assert params["manager/max_vel"] == params["optimization/max_vel"] == 5.0
    assert params["bspline/limit_vel"] == 5.0
    assert params["manager/max_acc"] == 3.5
    assert params["manager/drone_id"] == 1
    assert params["grid_map/frame_id"] == "robot_4/odom"
    assert (
        params["grid_map/window_size_x"],
        params["grid_map/window_size_y"],
        params["grid_map/window_size_z"],
    ) == (24.0, 24.0, 8.0)
    assert params["grid_map/resolution"] == 0.1
    assert not any(key.startswith("grid_map/map_size") for key in params)
    assert params["fsm/flight_type"] == 1  # goals from a topic


def test_robots_come_from_the_environment(drone_launch, monkeypatch):
    monkeypatch.setenv("SWARMDECK_DRONE_ROBOTS", json.dumps(["robot_4"]))
    monkeypatch.setenv("SWARMDECK_DRONE_MAX_VEL", "3.0")
    nodes = drone_launch.generate_launch_description()
    assert [n.namespace for n in nodes] == ["/robot_4/ego", "/robot_4/ego"]


def write_config(tmp_path, types):
    config = tmp_path / "fleet.yaml"
    lines = ["fleet:", "  robot_count: 3", "  robot_type: bunker", "  robot_types:"]
    lines += [f"    {robot}: {platform}" for robot, platform in types.items()]
    config.write_text("\n".join(lines) + "\n")
    return config


def test_only_drones_get_ego_in_fleet_order(drone_launch, tmp_path):
    import yaml

    config = yaml.safe_load(write_config(tmp_path, {"robot_2": "drone"}).read_text())
    robots = drone_launch.drone_robots(config)
    assert [(robot, drone_id) for robot, drone_id, _spec in robots] == [("robot_2", 0)]


def test_ego_speed_defaults_to_cruise_and_never_exceeds_max(drone_launch):
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec

    flight = robot_spec("drone").flight
    assert drone_launch.ego_speed(flight, None) == 3.0
    assert drone_launch.ego_speed(flight, "5") == 5.0
    assert drone_launch.ego_speed(flight, "9") == 5.0


def test_each_drone_gets_ego_and_a_setpoint_bridge(drone_launch, tmp_path, monkeypatch):
    monkeypatch.delenv("SWARMDECK_DRONE_ROBOTS", raising=False)
    monkeypatch.setenv(
        "SWARMDECK_CONFIG", str(write_config(tmp_path, {"robot_1": "drone"}))
    )
    nodes = drone_launch.generate_launch_description()
    assert [getattr(n, "executable", None) for n in nodes] == [
        "ego_planner_node",
        "traj_server",
        None,
    ]
    bridge = nodes[2]
    assert bridge.cmd[1].endswith("drone_setpoint_bridge.py")
    assert bridge.cmd[2:] == ["--robot", "robot_1"]


def test_vertical_goal_spacing_fits_the_documented_window_margin(drone_launch):
    text = (REPO / "docs/operations/drone-scout.md").read_text()
    spacing = re.search(r"consecutive EGO goals must lie within ([0-9.]+) m", text)
    assert spacing, "Document the vertical EGO goal spacing"
    params = drone_launch.ego_parameters("robot_4", 0, 3.0, 3.0)
    assert params["grid_map/window_size_z"] / 2 - 0.5 >= float(spacing[1])


def test_the_adapters_short_stop_arrival_is_egos_no_replan_radius(drone_launch):
    """A scouting route arrives when EGO waits within this of its goal
    (adapters/ego_route.EGO_NO_REPLAN_M): within it EGO never replans."""
    from adapters.ego_route import EGO_NO_REPLAN_M

    params = drone_launch.ego_parameters("robot_4", 0, 3.0, 3.0)
    assert params["fsm/thresh_no_replan_meter"] == EGO_NO_REPLAN_M


def test_egos_inflation_is_the_footprint_budget_on_its_grid(drone_launch):
    """One clearance budget (adapters/drone_config.py, lane drone-door): EGO
    plans a point, so its inflation is the drone's footprint radius rounded
    down to EGO's grid: 0.3 m, three 0.1 m cells (0.354 m itself would be
    four, ceil, and no 0.9 m door would be passable)."""
    from adapters.drone_config import (
        EGO_GRID_RESOLUTION_M,
        EGO_OBSTACLES_INFLATION_M,
        FOOTPRINT_RADIUS_M,
        ego_obstacles_inflation_m,
    )

    params = drone_launch.ego_parameters("robot_4", 0, 3.0, 3.0)
    assert params["grid_map/resolution"] == EGO_GRID_RESOLUTION_M
    assert params["grid_map/obstacles_inflation"] == EGO_OBSTACLES_INFLATION_M
    assert EGO_OBSTACLES_INFLATION_M == ego_obstacles_inflation_m(FOOTPRINT_RADIUS_M)
    assert EGO_OBSTACLES_INFLATION_M == 0.3
    cells = math.ceil(
        params["grid_map/obstacles_inflation"] / params["grid_map/resolution"] - 1e-9
    )
    assert cells == 3
    wider = drone_launch.ego_parameters("robot_4", 0, 3.0, 3.0, footprint_radius=0.45)
    assert wider["grid_map/obstacles_inflation"] == 0.4


def test_generate_launch_derives_egos_inflation_from_the_sessions_footprint(
    drone_launch, tmp_path, monkeypatch
):
    import yaml
    from adapters.drone_config import DroneConfig, ego_obstacles_inflation_m
    from swarmdeck_sim.scenario import spawn_fleet

    path = write_config(tmp_path, {"robot_1": "drone"})
    monkeypatch.delenv("SWARMDECK_DRONE_ROBOTS", raising=False)
    monkeypatch.setenv("SWARMDECK_CONFIG", str(path))
    params = drone_launch.generate_launch_description()[0].parameters[0]
    spec = spawn_fleet.robot_spec("drone")
    resolved = DroneConfig.from_session(
        yaml.safe_load(path.read_text())["fleet"],
        spec.flight,
        spec.footprint_radius,
        spec.base_height,
    )
    assert params["grid_map/obstacles_inflation"] == ego_obstacles_inflation_m(
        resolved.footprint_radius_m
    )


def test_ground_relative_band_is_opt_in_and_uses_the_drone_config(drone_launch):
    defaults = drone_launch.ego_parameters("robot_0", 0, 3.0, 3.0)
    assert not defaults.get("grid_map/flight_band_enabled", False)
    params = drone_launch.ego_parameters(
        "robot_0", 0, 3.0, 3.0, height_band=(0.8, 2.5), base_height=0.12
    )
    assert params["grid_map/flight_band_enabled"]
    assert params["grid_map/flight_band_min"] == 0.8
    assert params["grid_map/flight_band_max"] == 2.5
    assert params["grid_map/base_height"] == 0.12
    assert params["fsm/report_occupied_start"]


@pytest.mark.parametrize("block", [None, {}, {"height_band_m": [0.9, 2.1]}])
def test_generate_launch_passes_the_same_resolved_band_as_the_adapter(
    drone_launch, tmp_path, monkeypatch, block
):
    from dataclasses import replace
    import yaml
    from adapters.drone_config import DroneConfig
    from swarmdeck_sim.scenario import spawn_fleet

    spec = spawn_fleet.robot_spec("drone")
    spec = replace(spec, flight=replace(spec.flight, height_band_m=(1.0, 3.0)))
    monkeypatch.setitem(spawn_fleet.ROBOT_PROFILES, "drone", spec)
    path = write_config(tmp_path, {"robot_1": "drone"})
    config = yaml.safe_load(path.read_text())
    config["fleet"]["drone"] = block
    path.write_text(yaml.safe_dump(config))
    monkeypatch.delenv("SWARMDECK_DRONE_ROBOTS", raising=False)
    monkeypatch.setenv("SWARMDECK_CONFIG", str(path))
    params = drone_launch.generate_launch_description()[0].parameters[0]
    resolved = DroneConfig.from_session(
        config["fleet"], spec.flight, spec.footprint_radius, spec.base_height
    )
    assert params["grid_map/flight_band_enabled"]
    assert (params["grid_map/flight_band_min"], params["grid_map/flight_band_max"]) == (
        resolved.height_band_m
    )
    assert params["grid_map/base_height"] == resolved.base_height_m


def test_ordered_ego_commands_are_set_only_when_asked_for(drone_launch):
    """fsm/ordered_commands (lane ego-exec) when the session's drone config
    resolves to ordered; the probe path (legacy goals) leaves it unset."""
    assert "fsm/ordered_commands" not in drone_launch.ego_parameters(
        "robot_4", 0, 3.0, 3.0
    )
    params = drone_launch.ego_parameters("robot_4", 0, 3.0, 3.0, ordered_commands=True)
    assert params["fsm/ordered_commands"] is True


def test_generate_launch_passes_the_sessions_ego_commands(
    drone_launch, tmp_path, monkeypatch
):
    import yaml

    path = write_config(tmp_path, {"robot_1": "drone"})
    config = yaml.safe_load(path.read_text())
    config["fleet"]["drone"] = {"ego_commands": "ordered"}
    path.write_text(yaml.safe_dump(config))
    monkeypatch.delenv("SWARMDECK_DRONE_ROBOTS", raising=False)
    monkeypatch.setenv("SWARMDECK_CONFIG", str(path))
    params = drone_launch.generate_launch_description()[0].parameters[0]
    assert params["fsm/ordered_commands"] is True


@pytest.mark.parametrize("block", [None, {}, {"ego_commands": "ordered"}])
def test_ego_takes_ordered_commands_by_default(
    drone_launch, tmp_path, monkeypatch, block
):
    import yaml

    path = write_config(tmp_path, {"robot_1": "drone"})
    config = yaml.safe_load(path.read_text())
    config["fleet"]["drone"] = block
    path.write_text(yaml.safe_dump(config))
    monkeypatch.delenv("SWARMDECK_DRONE_ROBOTS", raising=False)
    monkeypatch.setenv("SWARMDECK_CONFIG", str(path))
    params = drone_launch.generate_launch_description()[0].parameters[0]
    assert params["fsm/ordered_commands"] is True


def test_a_legacy_session_keeps_ego_on_the_goal_and_cancel_topics(
    drone_launch, tmp_path, monkeypatch
):
    import yaml

    path = write_config(tmp_path, {"robot_1": "drone"})
    config = yaml.safe_load(path.read_text())
    config["fleet"]["drone"] = {"ego_commands": "legacy"}
    path.write_text(yaml.safe_dump(config))
    monkeypatch.delenv("SWARMDECK_DRONE_ROBOTS", raising=False)
    monkeypatch.setenv("SWARMDECK_CONFIG", str(path))
    params = drone_launch.generate_launch_description()[0].parameters[0]
    assert "fsm/ordered_commands" not in params


@pytest.mark.parametrize(
    "name, ego_commands",
    [("5robot_subt_drone.yaml", "ordered"), ("1drone_subt.yaml", "legacy")],
)
def test_the_drone_configs_ego_commands(drone_launch, monkeypatch, name, ego_commands):
    """The SubT drone scenario orders EGO's commands; the scripted flight
    check's scenario stays on the legacy topics it publishes on."""
    monkeypatch.delenv("SWARMDECK_DRONE_ROBOTS", raising=False)
    monkeypatch.delenv("SWARMDECK_ROBOT_COUNT", raising=False)
    monkeypatch.setenv("SWARMDECK_CONFIG", str(REPO / "configs" / name))
    planners = [
        node
        for node in drone_launch.generate_launch_description()
        if getattr(node, "executable", None) == "ego_planner_node"
    ]
    assert planners
    for planner in planners:
        ordered = planner.parameters[0].get("fsm/ordered_commands", False)
        assert ordered is (ego_commands == "ordered")


def test_every_drone_config_names_its_ego_commands():
    """No drone scenario relies on the default silently."""
    import yaml

    sys.path.insert(0, str(REPO / "swarmdeck_ros/src"))
    try:
        from swarmdeck_sim.scenario.spawn_fleet import robot_spec, robot_types
    finally:
        sys.path.remove(str(REPO / "swarmdeck_ros/src"))
    drones = []
    for path in sorted((REPO / "configs").glob("*.yaml")):
        fleet = (yaml.safe_load(path.read_text()) or {}).get("fleet") or {}
        if not fleet:
            continue
        count = int(fleet.get("robot_count", 4))
        prefix = fleet.get("robot_prefix", "robot_")
        types = robot_types(fleet, count, prefix)
        if any(robot_spec(platform).flight is not None for platform in types):
            drones.append(path.name)
            assert (fleet.get("drone") or {}).get("ego_commands") in (
                "ordered",
                "legacy",
            ), path.name
    assert "5robot_subt_drone.yaml" in drones and "1drone_subt.yaml" in drones


def test_ego_and_its_trajectory_server_respawn_after_a_short_delay(drone_launch):
    """Run drone-r5 (diag-drone7): EGO-Planner was OOM-killed and nothing
    started it again. Both EGO nodes respawn; the adapter sees the new
    session and plans afresh (adapters/ego_health.py)."""
    for node in drone_launch.ego_nodes("robot_4", 0, 3.0, 3.0):
        assert node.respawn is True
        assert node.respawn_delay == drone_launch.EGO_RESPAWN_DELAY_S
    assert 0.0 < drone_launch.EGO_RESPAWN_DELAY_S <= 5.0


def test_the_adapter_watches_the_node_the_launch_starts(drone_launch):
    """The drone adapter looks for EGO's node in the ROS graph by the name
    and namespace this launch gives it (adapters/ego_health.py)."""
    from adapters.ego_health import EGO_NODE_NAME, ego_node_namespace

    planner, _server = drone_launch.ego_nodes("robot_4", 0, 3.0, 3.0)
    assert EGO_NODE_NAME == planner.name
    assert ego_node_namespace("robot_4") == planner.namespace
