"""Static contract for the controller-only ground v2 Nav2 stack (C3).

MGG's local planner owns the route and
the ground admission; Nav2 only tracks the spliced path (Regulated Pure Pursuit
in simulation, reversing only on paths MGG marks reverse; MPPI on hardware)
and keeps live collision data. The terrain MGG refused
reaches the costmap as a static layer that no live sensor may clear.
"""

import ast
import importlib.util
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest
import yaml

REPO = Path(__file__).resolve().parents[4]
NAV = REPO / "swarmdeck_ros/src/swarmdeck_nav"
CONFIG_DIR = NAV / "config"
NAV_LAUNCH = NAV / "launch/nav.launch.py"
SESSION = REPO / "swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py"

# (params, (vx max, vx min, yaw rate max)).
V2_PARAMS = {
    "simulation": (CONFIG_DIR / "nav2_params_v2.yaml", (1.5, -1.5, 0.85)),
    "hardware": (CONFIG_DIR / "botman_nav2_params_v2.yaml", (1.5, -1.5, 0.90)),
}

# nav2_costmap_2d cost values.
FREE_SPACE = 0
LETHAL_OBSTACLE = 254
NO_INFORMATION = 255
# MGG's traversability grid (mgg_ros local_planner_node publishGrid).
GRID_ADMITTED = 0
GRID_REFUSED = 100
GRID_UNKNOWN = -1


def _document(path: Path) -> dict:
    return yaml.safe_load(path.read_text().replace("<robot_namespace>", "robot_0"))


def _costmap(path: Path) -> dict:
    return _document(path)["local_costmap"]["local_costmap"]["ros__parameters"]


def _managed_nodes() -> set:
    for node in ast.walk(ast.parse(NAV_LAUNCH.read_text())):
        if (
            isinstance(node, ast.Assign)
            and isinstance(node.targets[0], ast.Name)
            and node.targets[0].id == "managed_nodes"
        ):
            return set(ast.literal_eval(node.value))
    raise AssertionError("nav.launch.py names no managed_nodes")


def static_layer_cost(costmap: dict, value: int) -> int:
    """nav2_costmap_2d::StaticLayer::interpretValue for one grid value. The
    layer reads each int8 cell as an unsigned char, so -1 is 255."""
    value &= 0xFF
    unknown = costmap["unknown_cost_value"]
    if value == unknown:
        return NO_INFORMATION if costmap["track_unknown_space"] else FREE_SPACE
    if value >= costmap["lethal_cost_threshold"]:
        return LETHAL_OBSTACLE
    if costmap["trinary_costmap"]:
        return FREE_SPACE
    return int(value / costmap["lethal_cost_threshold"] * LETHAL_OBSTACLE)


def combine(combination_method: int, master: int, cost: int) -> int:
    """CostmapLayer::updateWithOverwrite (0) and updateWithMax (1) for one
    cell, as ObstacleLayer applies them to the master grid."""
    if combination_method == 0:
        return master if cost == NO_INFORMATION else cost
    if combination_method == 1:
        if cost == NO_INFORMATION:
            return master
        if master == NO_INFORMATION or master < cost:
            return cost
        return master
    raise AssertionError(f"unmodelled combination_method {combination_method}")


@pytest.mark.parametrize("target", V2_PARAMS)
def test_v2_controller_contract(target):
    path, (vx_max, vx_min, wz_max) = V2_PARAMS[target]
    document = _document(path)
    # Controller-only: no planner, behavior tree or recovery server config.
    assert set(document) == {"controller_server", "local_costmap", "velocity_smoother"}
    controller = document["controller_server"]["ros__parameters"]
    follow = controller["FollowPath"]
    plugin = follow["plugin"]
    managed = _managed_nodes()
    assert managed == {"controller_server", "velocity_smoother"}
    if target == "simulation":
        assert controller["controller_plugins"] == ["FollowPath", "FollowReversePath"]
        assert plugin == (
            "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
        )
        assert follow["desired_linear_vel"] == vx_max == -vx_min
        # The robot reverses only on a path MGG marks reverse (the adapter
        # sends it to FollowReversePath); FollowPath turns on the spot to a
        # lookahead point behind it, as fast as the adapter turns MGG's turns.
        assert follow["allow_reversing"] is False
        assert follow["use_rotate_to_heading"] is True
        turn_rate = follow["rotate_to_heading_angular_vel"]
        assert turn_rate == wz_max
        # FollowPath turns on the spot until the path is nearly ahead, and
        # never turns faster than that rate while driving (RPP 1.3.12:
        # angular = linear * curvature; inside min_radius linear scales by
        # radius / min_radius, floored at min_speed).
        min_angle = follow["rotate_to_heading_min_angle"]
        assert min_angle <= math.radians(15.0)
        assert (
            follow["desired_linear_vel"] / follow["regulated_linear_scaling_min_radius"]
            <= turn_rate + 1e-9
        )
        # While driving, the lookahead point lies within min_angle and at
        # least the goal tolerance away (inside it RPP turns to the goal
        # heading), so the tightest radius it asks for is:
        goal_tolerance = controller["goal_checker"]["xy_goal_tolerance"]
        tightest = goal_tolerance / (2.0 * math.sin(min_angle))
        assert follow["regulated_linear_scaling_min_speed"] / tightest <= turn_rate
        assert follow["use_fixed_curvature_lookahead"] is False
        reverse = controller["FollowReversePath"]
        assert reverse["allow_reversing"] is True
        assert reverse["use_rotate_to_heading"] is False
        # Otherwise one tracking: the same parameters.
        direction = {"allow_reversing", "use_rotate_to_heading"}
        assert {k: v for k, v in reverse.items() if k not in direction} == {
            k: v
            for k, v in follow.items()
            if k
            not in direction
            | {"rotate_to_heading_angular_vel", "rotate_to_heading_min_angle"}
        }
        assert follow["use_collision_detection"] is False
        # Slows near obstacles, so its speed-scaled lookahead shortens there.
        assert follow["use_cost_regulated_linear_velocity_scaling"] is True
    else:  # Hardware uses Humble Regulated Pure Pursuit for deterministic turns and reverse.
        assert controller["controller_plugins"] == ["FollowPath", "FollowReversePath"]
        assert plugin == (
            "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
        )
        assert follow["desired_linear_vel"] == vx_max == -vx_min
        assert follow["allow_reversing"] is False
        assert follow["use_rotate_to_heading"] is True
        assert follow["rotate_to_heading_angular_vel"] == wz_max
        assert follow["rotate_to_heading_min_angle"] <= math.radians(45.0)
        # Prevent RPP's closed-loop angular accel clamp from stalling Bunker
        # Mini tracked rotations at 0.16 rad/s when /laser_odometry twist is 0.
        assert follow["max_angular_accel"] >= 16.0
        assert (
            follow["desired_linear_vel"] / follow["regulated_linear_scaling_min_radius"]
            <= wz_max + 1e-9
        )
        assert follow["use_collision_detection"] is False
        assert follow["use_cost_regulated_linear_velocity_scaling"] is True
        reverse = controller["FollowReversePath"]
        assert reverse["allow_reversing"] is True
        assert reverse["use_rotate_to_heading"] is False
        direction = {"allow_reversing", "use_rotate_to_heading"}
        assert {k: v for k, v in reverse.items() if k not in direction} == {
            k: v
            for k, v in follow.items()
            if k
            not in direction
            | {"rotate_to_heading_angular_vel", "rotate_to_heading_min_angle"}
        }
    # The smoother after the controller never clips its envelope.
    smoother = document["velocity_smoother"]["ros__parameters"]
    assert smoother["max_velocity"][0] >= vx_max
    assert smoother["min_velocity"][0] <= vx_min
    assert smoother["max_velocity"][2] >= wz_max


def test_hardware_rpp_lookahead_and_tolerance_bounds():
    controller = _document(V2_PARAMS["hardware"][0])["controller_server"][
        "ros__parameters"
    ]
    follow = controller["FollowPath"]
    goal_tol = controller["goal_checker"]["xy_goal_tolerance"]
    prog_rad = controller["progress_checker"]["required_movement_radius"]
    assert 0.0 < prog_rad < goal_tol <= 0.25
    assert 0.0 < follow["min_lookahead_dist"] <= follow["lookahead_dist"]
    assert follow["lookahead_dist"] <= follow["max_lookahead_dist"]


@pytest.mark.parametrize("target", V2_PARAMS)
def test_terrain_cannot_be_cleared_by_live_obstacle(target):
    path, _ = V2_PARAMS[target]
    costmap = _costmap(path)
    assert costmap["rolling_window"] is True
    assert costmap["plugins"] == ["terrain_layer", "obstacle_layer", "inflation_layer"]
    terrain = costmap["terrain_layer"]
    assert terrain["plugin"] == "nav2_costmap_2d::StaticLayer"
    assert terrain["map_topic"] == "/robot_0/mgg/local_planner/traversability"
    # MGG publishes whole grids, latched; the robot standing on refused
    # terrain does not clear it.
    assert terrain["map_subscribe_transient_local"] is True
    assert terrain["subscribe_to_updates"] is False
    assert terrain["footprint_clearing_enabled"] is False
    obstacle = costmap["obstacle_layer"]
    assert obstacle["plugin"] == "nav2_costmap_2d::ObstacleLayer"
    assert costmap["inflation_layer"]["plugin"] == "nav2_costmap_2d::InflationLayer"

    refused = static_layer_cost(costmap, GRID_REFUSED)
    merged_cost = combine(obstacle["combination_method"], refused, FREE_SPACE)
    assert merged_cost == 254
    assert static_layer_cost(costmap, GRID_ADMITTED) == FREE_SPACE
    assert static_layer_cost(costmap, GRID_UNKNOWN) == NO_INFORMATION
    # A live obstacle still marks admitted ground lethal.
    assert (
        combine(obstacle["combination_method"], FREE_SPACE, LETHAL_OBSTACLE)
        == LETHAL_OBSTACLE
    )


def _stub_launch(monkeypatch):
    def action(*args, **kwargs):
        return SimpleNamespace(args=args, **kwargs)

    class LaunchConfiguration:
        def __init__(self, name, **kwargs):
            self.name = name

        def perform(self, context):
            return context[self.name]

    for name, attributes in {
        "launch": {"LaunchDescription": list},
        "launch.actions": {
            "DeclareLaunchArgument": action,
            "ExecuteProcess": action,
            "IncludeLaunchDescription": action,
            "OpaqueFunction": action,
            "TimerAction": action,
        },
        "launch.conditions": {"IfCondition": action},
        "launch.launch_description_sources": {"PythonLaunchDescriptionSource": action},
        "launch.substitutions": {
            "LaunchConfiguration": LaunchConfiguration,
            "PathJoinSubstitution": list,
        },
        "launch_ros": {},
        "launch_ros.actions": {"Node": action},
        "launch_ros.substitutions": {"FindPackageShare": action},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)


def _load(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("robot", ["botman", "aslan"])
def test_hardware_launch_uses_the_controller_only_params(monkeypatch, robot):
    _stub_launch(monkeypatch)
    module = _load(NAV / f"launch/{robot}.launch.py", f"{robot}_v2_launch")
    (include,) = module.nav2_include({"use_sim_time": "false"})
    params = dict(include.launch_arguments)["params_file"]
    assert params[-1] == "botman_nav2_params_v2.yaml"
    assert (CONFIG_DIR / params[-1]).is_file()


def _sim_nav_includes(monkeypatch, tmp_path, config):
    _stub_launch(monkeypatch)
    monkeypatch.setenv("SWARMDECK_ROBOT_COUNT", "5")
    module = _load(SESSION, f"session_v2_{config.stem}")
    context = {
        "config": str(config),
        "headless": "true",
        "runtime_dir": str(tmp_path),
        "launch_argos": "false",
        "targets": "10",
        "odometry": "fast_livo2",
    }
    includes = {}
    for action in module.setup(context):
        nested = getattr(action, "actions", None) or []
        for include in nested:
            arguments = dict(getattr(include, "launch_arguments", None) or {})
            if "namespace" in arguments:
                includes[arguments["namespace"]] = arguments
    return includes


def test_simulation_uses_the_controller_only_params(monkeypatch, tmp_path):
    v2 = _sim_nav_includes(
        monkeypatch, tmp_path, REPO / "configs/5robot_subt_drone_v2.yaml"
    )
    # The drone has no Nav2; every ground robot tracks with the v2 params.
    assert sorted(v2) == [f"robot_{i}" for i in range(4)]
    for arguments in v2.values():
        assert arguments["params_file"][-1] == "/config/nav2_params_v2.yaml"
    assert (CONFIG_DIR / "nav2_params_v2.yaml").is_file()
