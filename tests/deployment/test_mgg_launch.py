"""Exercise deployment map selection without requiring a ROS installation."""

import math
import re
import importlib.util
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

from adapters import terrain_exclusions


@pytest.fixture
def launch_module(monkeypatch):
    def action(*args, **kwargs):
        return SimpleNamespace(args=args, **kwargs)

    for name, attributes in {
        "launch": {"LaunchDescription": list},
        "launch.actions": {
            "DeclareLaunchArgument": action,
            "OpaqueFunction": action,
            "ExecuteProcess": action,
            "EmitEvent": action,
            "RegisterEventHandler": action,
        },
        "launch.substitutions": {"LaunchConfiguration": action},
        "launch.event_handlers": {"OnProcessExit": action},
        "launch.events": {"Shutdown": action},
        "launch_ros": {},
        "launch_ros.actions": {"Node": action},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    for key in (
        "SWARMDECK_MGG_MAP_BACKEND",
        "SWARMDECK_MISSION_ID",
        "SWARMDECK_MAPS_ROOT",
        "SWARMDECK_PLANNING_FRAME_TEMPLATE",
        "SWARMDECK_MGG_ROBOT",
        "SWARMDECK_ROBOT_POSES",
        "SWARMDECK_PEER_NAMES",
        "SWARMDECK_MGG_TOUR",
        "SWARMDECK_MGG_FLEET",
    ):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    path = Path(__file__).parents[2] / "deploy/mgg/robot.launch.py"
    spec = importlib.util.spec_from_file_location("mgg_launch_under_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_mola_launch_binds_exact_robot_and_mission(launch_module, monkeypatch):
    mission = "6f6afc5c-9a34-4eb4-8243-731629872d25"
    monkeypatch.setenv("SWARMDECK_MGG_MAP_BACKEND", "mola_snapshot")
    monkeypatch.setenv("SWARMDECK_MISSION_ID", mission)
    monkeypatch.setenv("SWARMDECK_MAPS_ROOT", "/custom/maps")
    nodes = launch_module.robot_nodes(
        "robot_2",
        "robot_2/odom",
        "/robot_2/odom",
        "/tf",
        "/tf_static",
        "params.yaml",
        True,
    )
    planner = next(
        node for node in nodes if getattr(node, "executable", "") == "mggplanner_node"
    )
    overrides = planner.parameters[-1]
    assert overrides["map.backend"] == "mola_snapshot"
    assert overrides["map.mola.peer_root"] == f"/custom/maps/{mission}/robot_2/planning"
    assert overrides["map.resolution"] == 0.20
    assert overrides["PlanningParams.global_frame_id"] == "robot_2/odom"
    assert "indexed_map_query_service" not in overrides
    assert "objective_body_evidence_policy" not in overrides
    assert "objective_ground_evidence_policy" not in overrides
    controller = next(
        node for node in nodes if getattr(node, "package", "") == "mgg_pci"
    )
    assert controller.parameters[-1]["world_frame"] == "robot_2/odom"


def test_planner_reads_the_graph_solution_the_bridge_writes(launch_module, monkeypatch):
    # Runs 9 and 10: the peer root MGG is given is the planning product
    # directory, <peer>/planning. MGG derived its keyframe file and robot id
    # from it, <peer>/planning/graph_solution.json of robot "planning", which
    # the bridge never writes: no robot had a standing start, and every one
    # was boxed in where it was placed. Both are given explicitly, the file
    # where the bridge writes it.
    from autonomy.map_epochs import GRAPH_SOLUTION_FILE

    mission = "6f6afc5c-9a34-4eb4-8243-731629872d25"
    monkeypatch.setenv("SWARMDECK_MISSION_ID", mission)
    monkeypatch.setenv("SWARMDECK_MAPS_ROOT", "/custom/maps")
    overrides = launch_module.map_backend_parameters("robot_2")
    peer = Path("/custom/maps") / mission / "robot_2"
    assert overrides["roadmap_rebuild.graph_solution"] == str(
        peer / GRAPH_SOLUTION_FILE
    )
    assert overrides["roadmap_rebuild.robot_id"] == "robot_2"
    assert Path(overrides["map.mola.peer_root"]).parent == peer


def test_planner_and_pci_share_mgg_default_reach(launch_module, monkeypatch):
    # The planner drops a best path ending within reach_distance, PCI's goal
    # tolerance. Both default to 0.3 m, so neither may be set on its own.
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    nodes = launch_module.robot_nodes(
        "robot_0", "odom", "/odom", "/tf", "/tf_static", "params.yaml", True
    )
    for node in nodes:
        if getattr(node, "package", "") in ("mgg_ros", "mgg_pci"):
            assert "reach_distance" not in node.parameters[-1]
    hardware = Path(__file__).parents[2] / "deploy/mgg/config/hardware.yaml"
    assert "reach_distance" not in hardware.read_text()


@pytest.mark.parametrize(
    "mission", ["", "../old-mission", "6F6AFC5C-9A34-4EB4-8243-731629872D25"]
)
def test_mola_rejects_ambiguous_mission(launch_module, monkeypatch, mission):
    monkeypatch.setenv("SWARMDECK_MGG_MAP_BACKEND", "mola_snapshot")
    monkeypatch.setenv("SWARMDECK_MISSION_ID", mission)
    with pytest.raises(ValueError):
        launch_module.map_backend_parameters("robot_0")


@pytest.mark.parametrize(
    "robot,root", [("../robot_0", "/maps"), ("robot/0", "/maps"), ("robot_0", "maps")]
)
def test_mola_rejects_paths_outside_robot_scope(
    launch_module, monkeypatch, robot, root
):
    monkeypatch.setenv("SWARMDECK_MGG_MAP_BACKEND", "mola_snapshot")
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    monkeypatch.setenv("SWARMDECK_MAPS_ROOT", root)
    with pytest.raises(ValueError):
        launch_module.map_backend_parameters(robot)


def test_misspelled_backend_does_not_fall_back(launch_module, monkeypatch):
    monkeypatch.setenv("SWARMDECK_MGG_MAP_BACKEND", "mola")
    with pytest.raises(ValueError, match="SWARMDECK_MGG_MAP_BACKEND"):
        launch_module.map_backend_parameters("robot_0")


def test_sim_fleet_models_the_selected_lidar_fov(launch_module, monkeypatch, tmp_path):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text("""fleet:
  robot_count: 3
  robot_type: bunker
  robot_types:
    robot_1: scout_mini
    robot_2: spot
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    path = repo / "deploy/mgg/fleet.launch.py"
    spec = importlib.util.spec_from_file_location("mgg_fleet_launch_under_test", path)
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)

    nodes = fleet_module.generate_launch_description()
    planners = [
        node for node in nodes if getattr(node, "executable", "") == "mggplanner_node"
    ]
    overrides = [planner.parameters[-1] for planner in planners]
    assert len(overrides) == 3
    for params in overrides:
        assert params["SensorParams.VLP16.fov"] == pytest.approx(
            [2.0 * 3.141592653589793, 2.0 * 0.2618]
        )
    assert [params["PlanningParams.edge_length_max"] for params in overrides] == [
        3.0,
        2.0,
        4.0,
    ]
    # The native Jolt Bunker and Scout Mini climb 0.05 m and stop at 0.06 m
    # (_lanes/p1-qualification-20261007/native-step-limit); the pose-changing
    # step helper is gone. MGG's 0.2 m voxels cannot resolve that, so its step
    # tolerance and its collision sweep stay where the map puts them.
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec

    assert robot_spec("bunker").max_step_height == 0.05
    assert robot_spec("scout_mini").max_step_height == 0.05
    assert [params["PlanningParams.max_step_height"] for params in overrides[:2]] == [
        0.15,
        0.15,
    ]
    assert [params["PlanningParams.max_ground_height"] for params in overrides] == (
        pytest.approx([0.2 + 0.15 + 0.175, 0.1225 + 0.15 + 0.175, 0.5 + 0.30 + 0.175])
    )
    # Native CJoltSpotModel::MAX_STEP_HEIGHT is 0.35 m.
    native_spot_step_limit = 0.35
    assert overrides[2]["PlanningParams.max_step_height"] <= native_spot_step_limit


def test_mola_initial_edges_reach_the_selected_lidars_first_ground_ring(
    launch_module, monkeypatch, tmp_path
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text("""fleet:
  robot_count: 3
  robot_type: bunker
  robot_types:
    robot_1: scout_mini
    robot_2: spot
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    monkeypatch.setenv("SWARMDECK_MGG_MAP_BACKEND", "mola_snapshot")
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    path = repo / "deploy/mgg/fleet.launch.py"
    spec = importlib.util.spec_from_file_location("mgg_mola_reach_launch", path)
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)

    nodes = fleet_module.generate_launch_description()
    planners = [
        node for node in nodes if getattr(node, "executable", "") == "mggplanner_node"
    ]
    overrides = [planner.parameters[-1] for planner in planners]
    expected = [3.0, 2.0, 4.0]
    assert [
        params["PlanningParams.edge_length_max"] for params in overrides
    ] == expected
    pathological_robot = SimpleNamespace(base_height=2.0, lidar_x=0.0, lidar_z=2.0)
    with pytest.raises(ValueError, match="exceeds bounded reach"):
        fleet_module.mola_initial_ground_reach(
            pathological_robot, SimpleNamespace(vfov=0.1)
        )


def test_sim_fleet_uses_configured_robot_prefix_for_every_mgg_boundary(
    launch_module, monkeypatch, tmp_path
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text("""fleet:
  robot_count: 2
  robot_prefix: rover_
  robot_type: bunker
  robot_types:
    rover_1: spot
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    path = repo / "deploy/mgg/fleet.launch.py"
    spec = importlib.util.spec_from_file_location("mgg_custom_prefix_launch", path)
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)

    nodes = fleet_module.generate_launch_description()
    planners = [
        node for node in nodes if getattr(node, "executable", "") == "mggplanner_node"
    ]
    controllers = [node for node in nodes if getattr(node, "package", "") == "mgg_pci"]
    assert [
        node.parameters[-1]["PlanningParams.global_frame_id"] for node in planners
    ] == ["rover_0/odom", "rover_1/odom"]
    assert planners[1].parameters[-1]["PlanningParams.max_step_height"] == 0.30
    monkeypatch.setenv("SWARMDECK_MGG_ROBOT", "rover_1")
    selected = fleet_module.generate_launch_description()
    assert [
        node.namespace
        for node in selected
        if getattr(node, "executable", "") == "mggplanner_node"
    ] == ["rover_1/mgg"]
    assert [
        node.namespace for node in selected if getattr(node, "package", "") == "mgg_pci"
    ] == ["rover_1/mgg"]


def load_fleet_launch(monkeypatch, tmp_path, name):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text("""fleet:
  robot_count: 2
  robot_type: bunker
  robot_types:
    robot_1: spot
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    spec = importlib.util.spec_from_file_location(
        name, repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    return fleet_module


def robot_pose_processes(nodes):
    return [node for node in nodes if getattr(node, "name", "").endswith("_poses")]


def test_sim_planners_share_roadmaps_on_one_topic(launch_module, monkeypatch, tmp_path):
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_share_launch")
    nodes = fleet_module.generate_launch_description()
    planners = [
        node for node in nodes if getattr(node, "executable", "") == "mggplanner_node"
    ]
    for planner in planners:
        assert ("neighbour_graph_out", "/mgg/graphs") in planner.remappings
        assert ("neighbour_graph_in", "/mgg/graphs") in planner.remappings
        assert planner.parameters[-1]["neighbour_pose_source"] == "topic"
        # No static offset names a real (1-based) robot id.
        assert planner.parameters[-1]["neighbour_offsets"] == [0.0, 0.0, 0.0, 0.0]
    # One transform publisher per robot, naming the other robots; cslam is
    # the default source.
    processes = robot_pose_processes(nodes)
    assert [p.name for p in processes] == ["robot_0_robot_poses", "robot_1_robot_poses"]
    command = processes[0].cmd
    assert command[1].endswith("deploy/mgg/robot_poses.py")
    assert command[2:] == [
        "--robot",
        "robot_0",
        "--peers",
        '["robot_1"]',
        "--robot-poses",
        "cslam",
    ]


def test_every_planner_shares_the_fleet_auction_topics(
    launch_module, monkeypatch, tmp_path
):
    """MGG publishes bids and awards on tour_bid_out/tour_award_out and reads
    its peers' on tour_bid_in/tour_award_in, expecting the deployment to remap
    each pair to one shared topic (MGG 2eafb80, planner_node.cpp). Without it
    every planner holds an auction of one. The pubs and subs exist only with
    fleet.enabled, so the remaps are inert while the auction is off."""
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_auction_launch")
    planners = [
        node
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    assert len(planners) == 2
    for planner in planners:
        assert ("tour_bid_out", "/mgg/tour_bids") in planner.remappings
        assert ("tour_bid_in", "/mgg/tour_bids") in planner.remappings
        assert ("tour_award_out", "/mgg/tour_awards") in planner.remappings
        assert ("tour_award_in", "/mgg/tour_awards") in planner.remappings


def test_the_drone_scenario_plans_the_drone_aerial_and_the_rest_on_the_ground(
    launch_module, monkeypatch
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    monkeypatch.setenv("SWARMDECK_CONFIG", str(repo / "configs/5robot_subt_drone.yaml"))
    spec = importlib.util.spec_from_file_location(
        "mgg_subt_drone_launch", repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    planners = [
        node
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    assert [p.namespace for p in planners] == [f"robot_{i}/mgg" for i in range(5)]
    kinds = [p.parameters[-1].get("RobotParams.type") for p in planners]
    assert kinds == [None, None, None, None, "kAerialRobot"]
    # Distinct 1-based ids: the merge and the auction drop their own id.
    assert [p.parameters[-1]["PlanningParams.robot_id"] for p in planners] == [
        1,
        2,
        3,
        4,
        5,
    ]
    # Ground planners ignore the drone's frontiers (its wire id is 5) and use
    # the sparse ground gain model; the drone's planner gets neither.
    for ground in planners[:4]:
        params = ground.parameters[-1]
        assert params["aerial_peer_robot_ids"] == [5]
        assert params["PlanningParams.ground_gain_angular_resolution_deg"] == 7.5
        assert params["PlanningParams.ground_gain_max_range"] == 10.0
    drone = planners[4].parameters[-1]
    assert "aerial_peer_robot_ids" not in drone
    assert "PlanningParams.ground_gain_angular_resolution_deg" not in drone


def test_sim_robot_poses_source_is_selectable(launch_module, monkeypatch, tmp_path):
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_truth_launch")
    monkeypatch.setenv("SWARMDECK_ROBOT_POSES", "ground_truth")
    processes = robot_pose_processes(fleet_module.generate_launch_description())
    assert all(p.cmd[-1] == "ground_truth" for p in processes)
    monkeypatch.setenv("SWARMDECK_ROBOT_POSES", "odometry")
    with pytest.raises(ValueError, match="SWARMDECK_ROBOT_POSES"):
        fleet_module.generate_launch_description()


def test_hardware_roadmap_sharing_accepts_only_cslam(launch_module, monkeypatch):
    path = Path(__file__).parents[2] / "deploy/mgg/hardware.launch.py"
    spec = importlib.util.spec_from_file_location("mgg_hardware_peers", path)
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    assert hardware.hardware_fleet("botman") == (1, [])
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["botman", "aslan"]')
    # Distinct 1-based ids, or the merge drops the other robot as itself.
    assert hardware.hardware_fleet("botman") == (1, ["aslan"])
    assert hardware.hardware_fleet("aslan") == (2, ["botman"])
    monkeypatch.setenv("SWARMDECK_ROBOT_POSES", "ground_truth")
    with pytest.raises(ValueError, match="only cslam"):
        hardware.hardware_fleet("botman")


def test_sim_fleet_rejects_robot_prefix_that_is_not_a_ros_namespace(
    launch_module, monkeypatch, tmp_path
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text("""fleet:
  robot_count: 1
  robot_prefix: bad-name-
  robot_type: bunker
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    path = repo / "deploy/mgg/fleet.launch.py"
    spec = importlib.util.spec_from_file_location("mgg_invalid_prefix_launch", path)
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)

    with pytest.raises(ValueError, match="fleet.robot_prefix"):
        fleet_module.generate_launch_description()


def test_sim_objective_budget_does_not_change_hardware_defaults(
    launch_module, monkeypatch
):
    repo = Path(__file__).parents[2]
    path = repo / "deploy/mgg/hardware.launch.py"
    spec = importlib.util.spec_from_file_location(
        "mgg_hardware_launch_under_test", path
    )
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    settings = hardware.hardware_settings(
        {
            "footprint": [[-0.4, -0.3], [0.4, 0.3]],
            "exploration": {
                "planner": {
                    "body_height_m": 0.5,
                    "bounds_min": [-10.0, -10.0, -2.0],
                    "bounds_max": [10.0, 10.0, 2.0],
                }
            },
        }
    )
    assert "objective_grid_timeout_ms" not in settings
    assert "grid_refinement_resolution_m" not in settings


@pytest.mark.parametrize("profile", ["generic_2d", "legacy_360"])
def test_sim_mgg_rejects_planar_lidar_gain_models(
    launch_module, monkeypatch, tmp_path, profile
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text(f"""fleet:
  robot_count: 1
  robot_type: bunker
  lidar:
    profile: {profile}
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    path = repo / "deploy/mgg/fleet.launch.py"
    spec = importlib.util.spec_from_file_location(
        "mgg_planar_fleet_launch_under_test", path
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)

    with pytest.raises(ValueError, match="qualified multi-ring"):
        fleet_module.generate_launch_description()


@pytest.mark.parametrize("template", ["", "odom", "{other}/odom", "{robot}/bad frame"])
def test_invalid_planning_frame_fails_at_launch(launch_module, monkeypatch, template):
    monkeypatch.setenv("SWARMDECK_PLANNING_FRAME_TEMPLATE", template)
    with pytest.raises(ValueError, match="PLANNING_FRAME_TEMPLATE"):
        launch_module.robot_nodes(
            "robot_2",
            "robot_2/odom",
            "/robot_2/odom",
            "/tf",
            "/tf_static",
            "params",
            True,
        )


def test_sim_global_bounds_cover_the_whole_mesh_world_in_odom(
    launch_module, monkeypatch
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    path = repo / "deploy/mgg/fleet.launch.py"
    spec = importlib.util.spec_from_file_location("mgg_bounds_launch", path)
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)

    # The procedural building keeps the fixed box.
    assert fleet_module.global_bounds({"fleet": {}}, "robot_0") == (
        fleet_module.DEFAULT_GLOBAL_BOUNDS
    )
    # SubT: arena 453.5 x 213.5 x 36.5 m centred at (191.9, 10, -1.7), seen
    # from robot_0's spawn at (-14.5, 1.0, 0.15): from the hangar's back wall
    # to the network's far end at x = 411 m, and down to z = -15 m.
    config = {
        "world": "subt_finals",
        "fleet": {},
        "map": {"start_poses": {"robot_0": {"x": -14.5, "y": 1.0, "z": 0.15}}},
    }
    low, high = fleet_module.global_bounds(config, "robot_0")
    # Arena x [-34.85, 418.65], y [-96.75, 116.75], z [-19.95, 16.55].
    assert low == pytest.approx([-34.85 + 14.5, -96.75 - 1.0, -19.95 - 0.15])
    assert high == pytest.approx([418.65 + 14.5, 116.75 - 1.0, 16.55 - 0.15])
    assert high[0] > 411.0 + 14.5 and low[2] < -15.0 - 0.15


def test_sim_cross_slope_limit_is_per_platform(launch_module, monkeypatch, tmp_path):
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_cross_slope_launch")
    planners = [
        node
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    limits = [
        node.parameters[-1]["PlanningParams.max_cross_slope"] for node in planners
    ]
    assert limits == pytest.approx([math.radians(18.0), math.radians(12.0)])


def test_hardware_cross_slope_limit_is_optional(launch_module):
    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "mgg_hardware_cross_slope", repo / "deploy/mgg/hardware.launch.py"
    )
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    planner = {
        "body_height_m": 0.5,
        "bounds_min": [-10.0, -10.0, -2.0],
        "bounds_max": [10.0, 10.0, 2.0],
    }
    config = {
        "footprint": [[-0.4, -0.3], [0.4, 0.3]],
        "exploration": {"planner": planner},
    }
    assert "PlanningParams.max_cross_slope" not in hardware.hardware_settings(config)
    planner["max_cross_slope_deg"] = 15
    assert hardware.hardware_settings(config)[
        "PlanningParams.max_cross_slope"
    ] == pytest.approx(math.radians(15))


def test_sim_terrain_limits_are_per_platform(launch_module, monkeypatch, tmp_path):
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_terrain_launch")
    planners = [
        node.parameters[-1]
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    # robot_0 is a Bunker, robot_1 a Spot.
    assert [p["PlanningParams.max_inclination"] for p in planners] == pytest.approx(
        [math.radians(27.0), math.radians(30.0)]
    )
    assert [p["PlanningParams.max_footprint_tilt"] for p in planners] == (
        pytest.approx([math.radians(20.0), math.radians(25.0)])
    )
    assert [p["PlanningParams.max_footprint_step"] for p in planners] == (
        pytest.approx([0.10, 0.25])
    )
    assert [p["PlanningParams.departure_reverse_allowed"] for p in planners] == [
        True,
        True,
    ]
    assert [p["PlanningParams.viewpoint_clearance_margin"] for p in planners] == (
        pytest.approx([0.1, 0.1])
    )
    # Gain rays start at each platform's lidar height over the ground.
    assert [p["SensorParams.VLP16.mount_height"] for p in planners] == (
        pytest.approx([0.72, 0.97])
    )


def test_viewpoint_clearance_margin_is_mgg_default(
    launch_module, monkeypatch, tmp_path
):
    # MGG keeps a ground robot's path end its turning radius + 0.05 m from
    # walls itself; the margin only adds its default 0.1 m on top.
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_viewpoint_clearance")
    assert fleet_module.VIEWPOINT_CLEARANCE_MARGIN_M == {
        "scout_mini": 0.1,
        "bunker": 0.1,
        "spot": 0.1,
    }


def test_sim_scout_terrain_limits(launch_module, monkeypatch, tmp_path):
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_scout_terrain")
    assert fleet_module.TERRAIN_LIMITS["scout_mini"] == {
        "max_inclination_deg": 27.0,
        "tilt_deg": 25.0,
        "step_m": 0.08,
    }
    assert fleet_module.DEPARTURE_REVERSE_ALLOWED["scout_mini"] is True


def test_hardware_footprint_limits_and_reverse_are_optional(launch_module):
    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "mgg_hardware_footprint", repo / "deploy/mgg/hardware.launch.py"
    )
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    planner = {
        "body_height_m": 0.5,
        "bounds_min": [-10.0, -10.0, -2.0],
        "bounds_max": [10.0, 10.0, 2.0],
    }
    config = {
        "footprint": [[-0.4, -0.3], [0.4, 0.3]],
        "exploration": {"planner": planner},
    }
    settings = hardware.hardware_settings(config)
    for name in (
        "PlanningParams.max_footprint_tilt",
        "PlanningParams.max_footprint_step",
        "PlanningParams.departure_reverse_allowed",
    ):
        assert name not in settings
    planner["max_footprint_tilt_deg"] = 22
    planner["max_footprint_step_m"] = 0.12
    planner["departure_reverse_allowed"] = False
    settings = hardware.hardware_settings(config)
    assert settings["PlanningParams.max_footprint_tilt"] == pytest.approx(
        math.radians(22)
    )
    assert settings["PlanningParams.max_footprint_step"] == pytest.approx(0.12)
    assert settings["PlanningParams.departure_reverse_allowed"] is False


def test_hardware_settings_align_aslan_lidar_height_and_inclination(launch_module):
    import yaml

    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "mgg_hardware_aslan", repo / "deploy/mgg/hardware.launch.py"
    )
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    config = yaml.safe_load(
        (repo / "adapters/adapter_ros2/config/aslan_bunker.yaml").read_text()
    )
    settings = hardware.hardware_settings(config)
    assert settings["PlanningParams.robot_height"] == pytest.approx(0.25)
    assert settings["RobotParams.size"] == pytest.approx([0.68, 0.60, 0.25])
    assert settings["PlanningParams.max_ground_height"] == pytest.approx(0.63)
    assert settings["RobotParams.center_offset"] == pytest.approx([-0.12, 0.0, 0.0])
    assert hardware._odom_z_offset(config) == pytest.approx(-0.505)
    assert settings["SensorParams.VLP16.mount_height"] == pytest.approx(0.63)
    assert settings["PlanningParams.max_step_height"] == pytest.approx(0.22)
    assert settings["PlanningParams.min_observed_ground_fraction"] == pytest.approx(
        0.50
    )
    assert settings["hanging_root_edge_length_max"] == pytest.approx(1.6)
    assert settings["PlanningParams.edge_length_max"] == pytest.approx(1.6)
    assert settings["local_map.resolution"] == pytest.approx(0.15)
    assert settings["local_map.window_size_m"] == pytest.approx([12.0, 12.0, 4.0])
    assert settings["local_map.max_step_height"] == pytest.approx(0.17)
    assert settings["PlanningParams.v_max"] == pytest.approx(1.5)
    assert settings["PlanningParams.path_clearance_margin"] == pytest.approx(0.25)
    assert settings["PlanningParams.max_footprint_tilt"] == pytest.approx(
        math.radians(22.0)
    )
    assert settings["PlanningParams.max_footprint_step"] == pytest.approx(0.16)
    assert settings["PlanningParams.max_footprint_cell_rise"] == pytest.approx(0.18)
    assert settings["RobotParams.size_extension"] == pytest.approx([0.01, 0.01, 0.05])
    assert settings["PlanningParams.departure_reverse_allowed"] is True
    assert settings["ground_recheck_s"] == pytest.approx(0.05)
    assert settings["PlanningParams.max_inclination"] == pytest.approx(0.5236)
    assert settings["PlanningParams.max_cross_slope"] == pytest.approx(
        math.radians(25.0)
    )
    assert settings["allow_unknown_lattice_body"] is True
    assert settings["BoundedSpaceParams.Local.min_val"][2] < -1.0
    assert settings["BoundedSpaceParams.GridGraphLocal.min_val"][2] < -0.9


def test_hardware_launch_wires_shifted_odom_for_aslan(launch_module, monkeypatch):
    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "mgg_hardware_aslan_odom", repo / "deploy/mgg/hardware.launch.py"
    )
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    monkeypatch.setenv(
        "SWARMDECK_ROBOT_CONFIG",
        str(repo / "adapters/adapter_ros2/config/aslan_bunker.yaml"),
    )
    monkeypatch.setenv("SWARMDECK_ROBOT_ID", "platform_0")
    nodes = hardware.generate_launch_description()
    shim = next(
        node
        for node in nodes
        if getattr(node, "name", "") == "platform_0_cloud_filter_sync"
    )
    assert "--odom-z-offset=-0.5050" in shim.cmd
    assert "/platform_0/mgg/odom" in shim.cmd
    assert "--self-box=-0.520,0.280,-0.360,0.360,-0.530,0.350" in shim.cmd
    assert "--stride=8" in shim.cmd
    assert "--min-period-s=0.25" in shim.cmd
    assert "--veil-jump-m=0.15" in shim.cmd
    assert "--level-cloud" not in shim.cmd
    for exe in ("mggplanner_node", "mgg_local_planner_node"):
        node = next(n for n in nodes if getattr(n, "executable", "") == exe)
        assert ("odometry", "/platform_0/mgg/odom") in node.remappings

    low_lidar = {
        "lidar_height_m": 0.30,
        "exploration": {"planner": {"body_height_m": 0.20}},
    }
    assert hardware._odom_z_offset(low_lidar) == pytest.approx(-0.20)


def test_hardware_launch_wires_shifted_odom_for_botman(launch_module, monkeypatch):
    import yaml

    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "mgg_hardware_botman_odom", repo / "deploy/mgg/hardware.launch.py"
    )
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    config_path = repo / "adapters/adapter_ros2/config/bunker.yaml"
    config = yaml.safe_load(config_path.read_text())
    settings = hardware.hardware_settings(config)
    assert hardware._odom_z_offset(config) == pytest.approx(-0.505)
    assert settings["PlanningParams.robot_height"] == pytest.approx(0.25)
    assert settings["PlanningParams.max_ground_height"] == pytest.approx(0.63)
    assert settings["PlanningParams.edge_length_max"] == pytest.approx(1.6)
    assert settings["BoundedSpaceParams.GridGraphLocal.min_val"][2] < -0.9
    assert settings["BoundedSpaceParams.Local.min_val"][2] < -1.0

    monkeypatch.setenv("SWARMDECK_ROBOT_CONFIG", str(config_path))
    monkeypatch.setenv("SWARMDECK_ROBOT_ID", "botman_0")
    nodes = hardware.generate_launch_description()
    shim = next(
        node
        for node in nodes
        if getattr(node, "name", "") == "botman_0_cloud_filter_sync"
    )
    assert "--odom-z-offset=-0.5050" in shim.cmd
    assert "--self-box=-0.520,0.280,-0.360,0.360,-0.530,0.350" in shim.cmd
    local = next(
        n for n in nodes if getattr(n, "executable", "") == "mgg_local_planner_node"
    )
    assert local.parameters[-1]["PlanningParams.num_vertices_max"] == 350
    assert local.parameters[-1]["BoundedSpaceParams.GridGraphLocal.max_val"] == [
        4.0,
        4.0,
        0.3,
    ]


def test_robot_poses_cross_domain_helpers_and_thread_safety():
    import numpy as np

    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "mgg_robot_poses_under_test", repo / "deploy/mgg/robot_poses.py"
    )
    rp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rp)

    assert (
        rp.peer_domain_id({"ROS_DOMAIN_ID": "49", "SWARMDECK_PEER_DOMAIN_ID": "60"})
        == 60
    )
    assert (
        rp.peer_domain_id({"ROS_DOMAIN_ID": "60", "SWARMDECK_PEER_DOMAIN_ID": "60"})
        is None
    )
    assert rp.peer_domain_id({"ROS_DOMAIN_ID": "49"}) is None

    assert rp.peer_robot_id_map(
        "aslan_0", ["botman_0"], {"SWARMDECK_PEER_NAMES": '["aslan_0", "botman_0"]'}
    ) == {"aslan_0": 1, "botman_0": 2}
    assert rp.peer_robot_id_map("aslan_0", ["botman_0"], {}) is None

    assert rp.qualified_peer_frame("botman_0", "map", True) == "botman_0/map"
    assert rp.qualified_peer_frame("botman_0", "botman_0/map", True) == "botman_0/map"
    assert rp.qualified_peer_frame("botman_0", "/map", False) == "map"

    now = [100.0]
    poses = rp.CslamPoses(clock=lambda: now[0])
    t_a = np.eye(4).tolist()
    t_b = np.eye(4)
    t_b[0, 3] = 2.5
    poses.update(
        "aslan_0",
        {
            "robot_id": "aslan_0",
            "component_id": "c1",
            "planning_frame": "map",
            "T_component_planning": t_a,
        },
    )
    poses.update(
        "botman_0",
        {
            "robot_id": "botman_0",
            "component_id": "c1",
            "planning_frame": "map",
            "T_component_planning": t_b.tolist(),
        },
    )
    frame, placed = poses.transforms("aslan_0")
    assert frame == "map"
    assert "botman_0" in placed
    peer_frame, t_rel = placed["botman_0"]
    assert peer_frame == "map"
    assert t_rel[0, 3] == pytest.approx(2.5)


def test_cloud_filter_level_rotmat_removes_pitch_and_roll(monkeypatch):
    import math
    import types
    import numpy as np

    # Stub ROS 2 imports so cloud_filter_sync.py can be imported without rclpy.
    for mod_name in (
        "nav_msgs",
        "nav_msgs.msg",
        "rclpy",
        "rclpy.duration",
        "rclpy.node",
        "rclpy.qos",
        "rclpy.time",
        "sensor_msgs",
        "sensor_msgs.msg",
        "std_msgs",
        "std_msgs.msg",
        "tf2_ros",
    ):
        if mod_name not in sys.modules:
            stub = types.ModuleType(mod_name)
            for attr in (
                "Odometry",
                "Duration",
                "Node",
                "qos_profile_sensor_data",
                "Time",
                "PointCloud2",
                "PointField",
                "Header",
                "String",
                "Buffer",
                "TransformException",
                "TransformListener",
            ):
                setattr(
                    stub,
                    attr,
                    type(attr, (), {"FLOAT32": 7, "__init__": lambda self, **kw: None}),
                )
            monkeypatch.setitem(sys.modules, mod_name, stub)

    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "cloud_filter_sync_test", repo / "deploy/mgg/cloud_filter_sync.py"
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    roll = math.radians(0.40)
    pitch = math.radians(1.78)
    yaw = math.radians(-24.0)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy

    r_level = mod._level_rotmat_from_quat(qx, qy, qz, qw)
    r_odom = mod._quat_to_rotmat(qx, qy, qz, qw)
    # Build points on a flat world floor z = -0.62, transform into body frame,
    # then level them back: resulting z must be constant -0.62 and yaw unchanged.
    world_pts = np.array(
        [[0.0, 0.0, -0.62], [3.0, 0.0, -0.62], [0.0, 3.0, -0.62], [-2.0, 1.5, -0.62]],
        dtype=np.float32,
    )
    c, s = math.cos(yaw), math.sin(yaw)
    r_yaw = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
    planar_pts = world_pts @ r_yaw
    body_pts = world_pts @ r_odom
    leveled = body_pts @ r_level.T
    assert np.allclose(leveled, planar_pts, atol=1e-4)


def test_cloud_filter_on_odom_clamps_planar_z_when_level_cloud(monkeypatch):
    import types

    class _FakeOdometry:
        def __init__(self):
            self.header = None
            self.child_frame_id = ""
            self.pose = SimpleNamespace(
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                ),
                covariance=[],
            )
            self.twist = None

    for mod_name in (
        "nav_msgs",
        "nav_msgs.msg",
        "rclpy",
        "rclpy.duration",
        "rclpy.node",
        "rclpy.qos",
        "rclpy.time",
        "sensor_msgs",
        "sensor_msgs.msg",
        "std_msgs",
        "std_msgs.msg",
        "tf2_ros",
    ):
        if mod_name not in sys.modules:
            stub = types.ModuleType(mod_name)
            for attr in (
                "Odometry",
                "Duration",
                "Node",
                "qos_profile_sensor_data",
                "Time",
                "PointCloud2",
                "PointField",
                "Header",
                "String",
                "Buffer",
                "TransformException",
                "TransformListener",
            ):
                cls = (
                    _FakeOdometry
                    if attr == "Odometry"
                    else type(
                        attr, (), {"FLOAT32": 7, "__init__": lambda self, **kw: None}
                    )
                )
                setattr(stub, attr, cls)
            monkeypatch.setitem(sys.modules, mod_name, stub)

    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "cloud_filter_sync_odom_test", repo / "deploy/mgg/cloud_filter_sync.py"
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    monkeypatch.setattr(mod, "Odometry", _FakeOdometry)

    incoming = _FakeOdometry()
    incoming.pose.pose.position.x = 14.5
    incoming.pose.pose.position.y = 2.2
    incoming.pose.pose.position.z = 0.08

    published = []
    node = mod.CloudFilterSyncNode.__new__(mod.CloudFilterSyncNode)
    node.odom_z_offset = -0.505
    node.odom_pub = SimpleNamespace(publish=published.append)

    node.level_cloud = True
    node._on_odom(incoming)
    assert published[-1].pose.pose.position.z == pytest.approx(-0.505)

    node.level_cloud = False
    node._on_odom(incoming)
    assert published[-1].pose.pose.position.z == pytest.approx(-0.425)


def _load_cloud_filter_sync_module(monkeypatch, module_name: str):
    import types

    for mod_name in (
        "nav_msgs",
        "nav_msgs.msg",
        "rclpy",
        "rclpy.duration",
        "rclpy.node",
        "rclpy.qos",
        "rclpy.time",
        "sensor_msgs",
        "sensor_msgs.msg",
        "std_msgs",
        "std_msgs.msg",
        "tf2_ros",
    ):
        if mod_name not in sys.modules:
            stub = types.ModuleType(mod_name)
            for attr in (
                "Odometry",
                "Duration",
                "Node",
                "qos_profile_sensor_data",
                "Time",
                "PointCloud2",
                "PointField",
                "Header",
                "String",
                "Buffer",
                "TransformException",
                "TransformListener",
            ):
                setattr(
                    stub,
                    attr,
                    type(attr, (), {"FLOAT32": 7, "__init__": lambda self, **kw: None}),
                )
            monkeypatch.setitem(sys.modules, mod_name, stub)

    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        module_name, repo / "deploy/mgg/cloud_filter_sync.py"
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_cloud_filter_veil_mask_removes_mixed_pixels_and_keeps_structures(monkeypatch):
    import numpy as np

    mod = _load_cloud_filter_sync_module(monkeypatch, "cloud_filter_sync_veil_test")

    # (8 rings, 16 azimuth cols, 3) organized range image along +X for clean range values.
    pts = np.zeros((8, 16, 3), dtype=np.float32)
    # Background at r = 5.0 m everywhere.
    pts[:, :, 0] = 5.0
    # Flat floor band at rings 6..7 (r = 1.20 m).
    pts[6:8, :, 0] = 1.20
    # Thin vertical pole: 1 col wide (col 2), 4 rings tall (rings 1..4) at r = 2.00 m.
    pts[1:5, 2, 0] = 2.00
    # Horizontal bar: 1 ring tall (ring 2), 4 cols wide (cols 6..9) at r = 2.00 m.
    pts[2, 6:10, 0] = 2.00
    # Chassis region at ring 5 (r = 0.35 m) above floor (r = 1.20 m), with:
    # - isolated 1-pixel mixed-pixel veil point at (5, 4) -> r = 0.55 m
    # - 2-pixel horizontal veil pair at (5, 11..12) -> r = 0.55 m
    pts[5, :, 0] = 0.35
    pts[5, 4, 0] = 0.55
    pts[5, 11:13, 0] = 0.55
    # No-return (0, 0, 0) pixel at (0, 0).
    pts[0, 0, :] = 0.0

    valid, veil = mod._veil_mask_organized(pts, max_jump_m=0.15)

    assert not valid[0, 0]
    assert not veil[0, 0]
    # Floor band is kept.
    assert np.all(valid[6:8, :])
    assert not np.any(veil[6:8, :])
    # Thin vertical pole interior rings (u_ok & d_ok -> nb_ok == 2) are kept.
    assert not veil[2, 2]
    assert not veil[3, 2]
    # Horizontal bar interior cols (l_ok & r_ok) are kept.
    assert not veil[2, 7]
    assert not veil[2, 8]
    # Isolated 1-pixel veil point is removed.
    assert valid[5, 4] and veil[5, 4]
    # 2-pixel horizontal veil pair is completely removed.
    assert valid[5, 11] and veil[5, 11]
    assert valid[5, 12] and veil[5, 12]


def test_cloud_filter_deck_shadow_mask(monkeypatch):
    import numpy as np

    mod = _load_cloud_filter_sync_module(monkeypatch, "cloud_filter_sync_shadow_test")
    self_box = (-0.530, 0.290, -0.370, 0.370, -0.530, 0.350)
    origin = np.array([0.0, 0.0, 0.0], dtype=np.float32)

    pts = np.array(
        [
            [0.45, 0.10, -0.40],  # phantom in lower deck shadow -> removed
            [0.70, 0.00, -0.63],  # floor (z < zmin) -> kept
            [0.50, 0.00, 0.00],  # real obstacle above deck -> kept
            [1.00, 0.00, -0.40],  # real obstacle outside range -> kept
            [0.60, 0.00, -0.40],  # real low brick outside deck shadow -> kept
        ],
        dtype=np.float32,
    )
    mask = mod._deck_shadow_mask(pts, origin, self_box, max_range_m=0.78)
    assert mask.tolist() == [True, False, False, False, False]


def test_hardware_launch_uses_the_same_fast_planning_root(launch_module, monkeypatch):
    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "mgg_hardware_fast_root", repo / "deploy/mgg/hardware.launch.py"
    )
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    monkeypatch.setenv(
        "SWARMDECK_ROBOT_CONFIG", str(repo / "adapters/adapter_ros2/config/bunker.yaml")
    )
    monkeypatch.setenv("SWARMDECK_ROBOT_ID", "botman_0")
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["botman_0"]')
    description = hardware.generate_launch_description()
    planner = next(
        node
        for node in description
        if getattr(node, "executable", "") == "mggplanner_node"
    )
    assert planner.parameters[-1]["map.mola.peer_root"].endswith("/botman_0/planning")


def _planner_overrides(launch_module):
    nodes = launch_module.robot_nodes(
        "robot_1",
        "robot_1/odom",
        "/robot_1/odom",
        "/tf",
        "/tf_static",
        "params.yaml",
        True,
    )
    planner = next(
        node for node in nodes if getattr(node, "executable", "") == "mggplanner_node"
    )
    return planner.parameters[-1]


def test_mgg_runs_the_tour_without_the_fleet_auction_by_default(launch_module):
    overrides = _planner_overrides(launch_module)
    assert overrides["tour.enabled"] is True
    assert overrides["fleet.enabled"] is False


@pytest.mark.parametrize(
    ("tour", "fleet", "expected"),
    [("0", "", (False, False)), ("1", "1", (True, True)), ("off", "on", (False, True))],
)
def test_mgg_tour_and_fleet_follow_the_environment(
    launch_module, monkeypatch, tour, fleet, expected
):
    monkeypatch.setenv("SWARMDECK_MGG_TOUR", tour)
    monkeypatch.setenv("SWARMDECK_MGG_FLEET", fleet)
    overrides = _planner_overrides(launch_module)
    assert (overrides["tour.enabled"], overrides["fleet.enabled"]) == expected


def test_mgg_rejects_a_malformed_tour_flag(launch_module, monkeypatch):
    monkeypatch.setenv("SWARMDECK_MGG_TOUR", "maybe")
    with pytest.raises(ValueError, match="SWARMDECK_MGG_TOUR"):
        _planner_overrides(launch_module)


# The adapter's no-go reach covers every simulated robot MGG keeps out. MGG
# blocks a no-go zone out to PlanningParams.no_go_radius_m plus half the
# robot's planning box (NoGoZones reach). The adapter decides whether a robot
# stands inside a zone (TerrainExclusions.robot_inside_zone, which keeps a
# "no path" recovery waiting for the planner) from its own copy,
# no_go_reach_m. That copy must cover the radius plus the largest planning
# footprint's half-diagonal.
#
# MGG's simulation parameters (mgg_ros/config/bistro.yaml at the pinned MGG
# revision): RobotParams.size_extension, added to RobotParams.size (length,
# width) for the planning box (RobotParams::getPlanningSize, kExtendedBound).
MGG_SIM_SIZE_EXTENSION_M = 0.05
SPAWN_FLEET = (
    Path(__file__).parents[2]
    / "swarmdeck_ros/src/swarmdeck_sim/scenario/spawn_fleet.py"
)


def robot_profiles():
    """The simulated platforms, as the spawner and fleet.launch.py see them."""
    spec = importlib.util.spec_from_file_location("spawn_fleet_under_test", SPAWN_FLEET)
    module = importlib.util.module_from_spec(spec)
    # Its dataclasses look their module up while being defined.
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.ROBOT_PROFILES


def test_adapter_reach_covers_mgg_radius_and_the_largest_footprint(launch_module):
    radius = _planner_overrides(launch_module)["PlanningParams.no_go_radius_m"]
    half_diagonal = max(
        0.5
        * math.hypot(
            spec.length + MGG_SIM_SIZE_EXTENSION_M,
            spec.width + MGG_SIM_SIZE_EXTENSION_M,
        )
        for spec in robot_profiles().values()
    )
    assert terrain_exclusions.DEFAULT_NO_GO_REACH_M >= radius + half_diagonal


def test_sim_planners_have_no_peer_disc_and_nothing_sized_from_one(
    launch_module, monkeypatch, tmp_path
):
    """MGG has no peer disc: the launch sets none, and the 0.6 m radius of
    the old one sizes nothing any more (it bounded the separation monitor's
    margin until 2026-11-14)."""
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_peer_clearance")
    from swarmdeck_sim.scenario import spawn_fleet

    assert not hasattr(spawn_fleet, "MGG_PEER_BODY_RADIUS_M")
    assert not hasattr(spawn_fleet, "mgg_peer_clearance_m")
    assert spawn_fleet.MGG_SIZE_EXTENSION_M == MGG_SIM_SIZE_EXTENSION_M
    planners = [
        node.parameters[-1]
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    assert len(planners) == 2
    for overrides in planners:
        assert "peer_body_radius_m" not in overrides
        assert overrides["RobotParams.size_extension"] == pytest.approx(
            [spawn_fleet.MGG_SIZE_EXTENSION_M] * 3
        )


def test_sim_wheeled_and_tracked_robots_never_plan_over_a_rise_they_cannot_climb(
    launch_module, monkeypatch, tmp_path
):
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_cell_rise")
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec

    # Per 0.2 m map cell: what the steepest admitted grade (27 degrees) rises
    # plus the 0.05 m step the body climbs. fleet6-integ4-r1's Scout tipped
    # on a rock whose edge cells rose 0.15-0.16 m over the floor's; the
    # recorded Bunker ramp and rubble maps keep their ways at this value
    # (lane fleettip-20261118).
    rise = {
        platform: fleet_module.max_footprint_cell_rise_m(platform, robot_spec(platform))
        for platform in ("scout_mini", "bunker", "spot")
    }
    assert rise == pytest.approx(
        {"scout_mini": 0.1519, "bunker": 0.1519, "spot": 0.25}, abs=1e-4
    )
    planners = [
        node.parameters[-1]
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    assert [p["PlanningParams.max_footprint_cell_rise"] for p in planners] == (
        pytest.approx([rise["bunker"], 0.25])
    )


def test_sim_drone_plans_in_aerial_mode_with_its_own_lidar(
    launch_module, monkeypatch, tmp_path
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text("""fleet:
  robot_count: 2
  robot_type: bunker
  robot_types:
    robot_1: drone
  odometry_types:
    robot_1: drift
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    spec = importlib.util.spec_from_file_location(
        "mgg_drone_launch", repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    planners = [
        node
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    ground, drone = (planner.parameters[-1] for planner in planners)
    assert drone["RobotParams.type"] == "kAerialRobot"
    assert drone["PlanningParams.v_max"] == 3.0
    assert drone["SensorParams.VLP16.fov"][1] == pytest.approx(math.radians(90.0))
    assert "PlanningParams.max_step_height" not in drone
    assert "RobotParams.type" not in ground
    assert ground["SensorParams.VLP16.fov"][1] == pytest.approx(2 * 0.2618)


def load_drone_fleet_launch(monkeypatch, tmp_path, name, drone_block=""):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text(f"""fleet:
  robot_count: 2
  robot_type: bunker
  robot_types:
    robot_1: drone
  lidar:
    profile: vlp16
{drone_block}""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    spec = importlib.util.spec_from_file_location(
        name, repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    planners = [
        node.parameters[-1]
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    return fleet_module, planners


def test_a_drones_planner_pins_the_same_peer_clearance_as_the_ground_ones(
    launch_module, monkeypatch, tmp_path
):
    """MGG's peer bodies are unbounded-height discs in every planner, aerial
    or ground (MolaMap::setTransientDiscs, PlannerNode::peerBlocksSegment),
    and the drone's adapter hands its planner the peers' positions as a
    ground robot's does, so both kinds of planner take the one clearance."""
    from swarmdeck_sim.scenario import spawn_fleet

    _module, (ground, drone) = load_drone_fleet_launch(
        monkeypatch, tmp_path, "mgg_drone_peer_clearance"
    )
    for planner in (ground, drone):
        assert "peer_body_radius_m" not in planner
    assert ground["RobotParams.size_extension"] == pytest.approx(
        [spawn_fleet.MGG_SIZE_EXTENSION_M] * 3
    )
    # The drone's box is its footprint budget, with no extension on top
    # (lane drone-door, test_a_drones_planning_box_is_its_footprint_budget).
    assert drone["RobotParams.size_extension"] == [0.0] * 3


def test_a_drones_planning_box_is_its_footprint_budget(
    launch_module, monkeypatch, tmp_path
):
    """One clearance budget (adapters/drone_config.py, lane drone-door):
    MGG's sweep contains the circumscribed physical square and enforces
    the four-voxel minimum free run, with unchanged body height and zero
    size extension. Ground robot geometry is unchanged."""
    from adapters.drone_config import DroneConfig, mgg_aerial_box_side_m
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec

    _module, (ground, drone) = load_drone_fleet_launch(
        monkeypatch, tmp_path, "mgg_drone_budget"
    )
    spec = robot_spec("drone")
    resolved = DroneConfig.from_session(
        {}, spec.flight, spec.footprint_radius, spec.base_height
    )
    side = mgg_aerial_box_side_m(
        resolved.footprint_radius_m, _module.MOLA_MAP_RESOLUTION_M
    )
    # The square circumscribing the rotor circle (lane dronebox).
    assert side == pytest.approx(2 * resolved.footprint_radius_m)
    assert drone["RobotParams.size"] == pytest.approx([side, side, 0.25])
    assert drone["RobotParams.size"] == pytest.approx([side, side, 0.25])
    bunker = robot_spec("bunker")
    assert ground["RobotParams.size"] == pytest.approx(
        [bunker.length, bunker.width, 2 * bunker.base_height]
    )


def test_a_drones_roadmap_may_link_across_heights(launch_module, monkeypatch, tmp_path):
    """Task 17 C: bistro.yaml's 0.15 m vertical window refuses every aerial
    climb beyond 1 m of home; any value past edge_length_max makes it inert
    for the drone, whose edges keep their collision checks."""
    _module, (ground, drone) = load_drone_fleet_launch(
        monkeypatch, tmp_path, "mgg_drone_window"
    )
    assert drone["PlanningParams.nearest_range_z"] == 100.0
    assert "PlanningParams.nearest_range_z" not in ground


@pytest.mark.parametrize(
    "block, height",
    [("", 1.2), ("  drone:\n    takeoff_height_m: 1.6\n", 1.6)],
)
def test_a_drones_home_is_anchored_at_its_take_off_height(
    launch_module, monkeypatch, tmp_path, block, height
):
    """MGG lifts a landed drone's home by aerial_home_height_m over its pad:
    where the adapter's take-off climbs to (the session's resolved
    DroneConfig) and where Return Home flies to."""
    from adapters.drone_config import DroneConfig
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec

    _module, (ground, drone) = load_drone_fleet_launch(
        monkeypatch, tmp_path, f"mgg_drone_home_{height}", block
    )
    spec = robot_spec("drone")
    fleet = {"drone": {"takeoff_height_m": 1.6}} if block else {}
    resolved = DroneConfig.from_session(
        fleet, spec.flight, spec.footprint_radius, spec.base_height
    )
    assert drone["aerial_home_height_m"] == resolved.takeoff_height_m == height
    assert "aerial_home_height_m" not in ground


def test_the_mgg_image_has_the_shared_drone_configuration():
    repo = Path(__file__).parents[2]
    dockerfile = (repo / "deploy/docker/Dockerfile.mgg").read_text()
    assert "COPY adapters/drone_config.py /app/adapters/drone_config.py" in dockerfile
    compose = (repo / "deploy/compose/docker-compose.yml").read_text()
    mgg = compose.split("\n  mgg:\n", 1)[1].split("\n  drone:\n", 1)[0]
    assert "../../adapters/drone_config.py:/app/adapters/drone_config.py:ro" in mgg


def test_every_ground_robot_bids_at_its_controllers_top_speed(
    launch_module, monkeypatch, tmp_path
):
    """MGG costs every fleet bid in time at PlanningParams.v_max and refuses
    a planner without a positive one (drone scout Task 17). Its 0.2 m/s
    default made a ground robot some 15x costlier than the 3 m/s drone.
    v_max sets bid speed only; single-robot planning does not read it. Each
    simulated ground platform tracks MGG's paths through the sim Nav2
    Regulated Pure Pursuit, whose desired_linear_vel is its top speed."""
    import yaml

    repo = Path(__file__).parents[2]
    nav2 = yaml.safe_load(
        (
            repo / "swarmdeck_ros/src/swarmdeck_nav/config/nav2_params_v2.yaml"
        ).read_text()
    )
    follow = nav2["controller_server"]["ros__parameters"]["FollowPath"]
    fleet_module = load_fleet_launch(monkeypatch, tmp_path, "mgg_ground_speeds")
    from swarmdeck_sim.scenario.spawn_fleet import GROUND_PROFILES

    assert set(fleet_module.GROUND_CRUISE_MPS) == set(GROUND_PROFILES)
    assert all(
        speed == follow["desired_linear_vel"]
        for speed in fleet_module.GROUND_CRUISE_MPS.values()
    )
    planners = [
        node.parameters[-1]
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    # robot_0 is a Bunker, robot_1 a Spot.
    assert [p["PlanningParams.v_max"] for p in planners] == [
        fleet_module.GROUND_CRUISE_MPS["bunker"],
        fleet_module.GROUND_CRUISE_MPS["spot"],
    ]
    assert all(p["PlanningParams.v_max"] > 0.0 for p in planners)


@pytest.mark.parametrize("tour, fleet", [("", ""), ("0", "1")])
def test_a_drone_fleet_keeps_planning_refactors_parameters_beside_the_aerial_ones(
    launch_module, monkeypatch, tmp_path, tour, fleet
):
    """The merge of planning-refactor and the drone scout: every planner of
    a fleet with a drone reads its own keyframes (explicit graph_solution and
    robot_id) and follows the tour and fleet flags; the drone's aerial
    overrides take none of the ground-only terrain and gain parameters, and
    the ground robot keeps its bid speed, lidar height and cell rise."""
    from autonomy.map_epochs import GRAPH_SOLUTION_FILE

    monkeypatch.setenv("SWARMDECK_MGG_TOUR", tour)
    monkeypatch.setenv("SWARMDECK_MGG_FLEET", fleet)
    module, (ground, drone) = load_drone_fleet_launch(
        monkeypatch, tmp_path, f"mgg_drone_merge_{tour}_{fleet}"
    )
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec

    mission = "6f6afc5c-9a34-4eb4-8243-731629872d25"
    for robot, planner in (("robot_0", ground), ("robot_1", drone)):
        peer = Path("/maps") / mission / robot
        assert planner["map.mola.peer_root"] == str(peer / "planning")
        assert planner["roadmap_rebuild.graph_solution"] == str(
            peer / GRAPH_SOLUTION_FILE
        )
        assert planner["roadmap_rebuild.robot_id"] == robot
        assert (planner["tour.enabled"], planner["fleet.enabled"]) == (
            tour != "0",
            fleet == "1",
        )
        assert planner["PlanningParams.no_go_radius_m"] == 1.5
    assert drone["RobotParams.type"] == "kAerialRobot"
    assert drone["PlanningParams.nearest_range_z"] == 100.0
    assert drone["aerial_home_height_m"] == 1.2
    assert drone["PlanningParams.v_max"] == 3.0
    for ground_only in (
        "PlanningParams.max_footprint_cell_rise",
        "SensorParams.VLP16.mount_height",
        "PlanningParams.max_step_height",
    ):
        assert ground_only not in drone
    assert ground["PlanningParams.v_max"] == module.GROUND_CRUISE_MPS["bunker"]
    assert ground["PlanningParams.max_footprint_cell_rise"] == pytest.approx(
        module.max_footprint_cell_rise_m("bunker", robot_spec("bunker"))
    )
    assert ground["SensorParams.VLP16.mount_height"] == pytest.approx(0.72)
    assert "PlanningParams.nearest_range_z" not in ground


# MGG's reach_distance default (mgg_ros planner_node.h, mgg_pci pci_node.h);
# no SwarmDeck launch sets it (test_planner_and_pci_share_mgg_default_reach).
MGG_DEFAULT_REACH_DISTANCE_M = 0.3


def test_sim_reverse_departures_match_the_controller(
    launch_module, monkeypatch, tmp_path
):
    """The operator-approved reverse-capable platforms, Spot, Bunker and
    Scout, may back out to a refuge (MGG's reverse exit and DEPARTURE_FIRST
    legs). The sim DWB every one of them runs must reverse, and a leg ends
    within the controller's goal tolerance of where MGG takes it as reached."""
    import yaml

    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text("""fleet:
  robot_count: 4
  robot_type: bunker
  robot_types:
    robot_1: scout_mini
    robot_2: spot
    robot_3: drone
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    spec = importlib.util.spec_from_file_location(
        "mgg_reverse_departure_launch", repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    # Only these ground platforms reverse; the fleet may also contain a drone.
    assert fleet_module.DEPARTURE_REVERSE_ALLOWED == {
        "scout_mini": True,
        "bunker": True,
        "spot": True,
    }
    nodes = fleet_module.generate_launch_description()
    planners = [
        node.parameters[-1]
        for node in nodes
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    assert len(planners) == 4
    for params in planners[:3]:
        assert params["PlanningParams.departure_reverse_allowed"] is True
    drone = planners[3]
    assert drone["RobotParams.type"] == "kAerialRobot"
    assert "PlanningParams.departure_reverse_allowed" not in drone

    nav2 = yaml.safe_load(
        (repo / "swarmdeck_ros/src/swarmdeck_nav/config/nav2_params_v2.yaml")
        .read_text()
        .replace("<robot_namespace>", "robot_0")
    )["controller_server"]["ros__parameters"]
    # MGG's reverse paths go to the controller that may reverse.
    assert nav2["FollowReversePath"]["allow_reversing"] is True
    tolerance = nav2["goal_checker"]["xy_goal_tolerance"]
    assert tolerance == 0.25
    for node in nodes:
        if getattr(node, "package", "") in ("mgg_ros", "mgg_pci"):
            reach = node.parameters[-1].get(
                "reach_distance", MGG_DEFAULT_REACH_DISTANCE_M
            )
            assert reach >= tolerance


def test_planners_do_not_configure_peer_collision_overlays(
    launch_module, monkeypatch, tmp_path
):
    _module, planners = load_drone_fleet_launch(
        monkeypatch, tmp_path, "mgg_no_peer_overlays"
    )
    for planner in planners:
        assert "peer_body_radius_m" not in planner
        assert "aerial_peer_margin_m" not in planner


def test_the_one_clearance_budget_drives_every_layer(
    launch_module, monkeypatch, tmp_path
):
    """Lane drone-door: the drone's footprint radius (DroneConfig, from the
    platform spec) is the one clearance budget. Each layer's pass-through
    value derives from it, rounded down to that layer's grid, so a body that
    fits the shared minimum free run is not handed to a stricter consumer:
    MGG's box contains half-size r / sqrt 2 plus run eligibility, EGO's
    inflation floor(r / 0.1) * 0.1 (deploy/drone), the adapter's wall touch
    floor(r / 0.2) * 0.2 (adapters/drone_clearance). Dwell points keep 1 m."""
    from adapters import drone_clearance
    from adapters.drone_config import (
        DWELL_CLEARANCE_M,
        DroneConfig,
        adapter_pass_clearance_m,
        ego_obstacles_inflation_m,
    )

    _module, (_ground, mgg_drone) = load_drone_fleet_launch(
        monkeypatch, tmp_path, "mgg_one_budget"
    )
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec

    drone_spec = importlib.util.spec_from_file_location(
        "drone_launch_one_budget",
        Path(__file__).parents[2] / "deploy/drone/drone.launch.py",
    )
    drone_launch = importlib.util.module_from_spec(drone_spec)
    drone_spec.loader.exec_module(drone_launch)
    spec = robot_spec("drone")
    r = DroneConfig.from_session(
        {}, spec.flight, spec.footprint_radius, spec.base_height
    ).footprint_radius_m
    assert r == pytest.approx(math.hypot(spec.length, spec.width) / 2)
    ego = drone_launch.ego_parameters("robot_1", 0, 3.0, 3.0, footprint_radius=r)
    from adapters.drone_config import mgg_aerial_box_side_m

    assert mgg_drone["RobotParams.size"][:2] == pytest.approx(
        [mgg_aerial_box_side_m(r, 0.2)] * 2
    )
    assert mgg_drone["RobotParams.size_extension"] == [0.0] * 3
    assert ego["grid_map/obstacles_inflation"] == ego_obstacles_inflation_m(r)
    assert ego["grid_map/obstacles_inflation"] == pytest.approx(
        math.floor(r / ego["grid_map/resolution"]) * ego["grid_map/resolution"]
    )
    assert drone_clearance.WALL_TOUCH_M == adapter_pass_clearance_m(r)
    assert drone_clearance.WALL_TOUCH_M == pytest.approx(math.floor(r / 0.2) * 0.2)
    assert drone_clearance.ObstacleCells().cell_m == 0.2
    assert DWELL_CLEARANCE_M == 1.0


def test_minimum_free_run_rejects_policy_below_ego_capability(monkeypatch):
    from adapters import drone_config as config

    assert config.MIN_AERIAL_FREE_RUN_M == pytest.approx(
        2 * config.EGO_OBSTACLES_INFLATION_M + 2 * config.EGO_GRID_RESOLUTION_M
    )
    assert config.mgg_aerial_box_side_m(
        config.FOOTPRINT_RADIUS_M, 0.2
    ) == pytest.approx(0.708)
    config.DroneConfig()
    monkeypatch.setattr(config, "MIN_AERIAL_FREE_RUN_M", 0.6)
    with pytest.raises(ValueError, match="EGO"):
        config.DroneConfig()
    with pytest.raises(ValueError, match="EGO"):
        config.mgg_aerial_box_side_m(config.FOOTPRINT_RADIUS_M, 0.2)


def test_aerial_sweep_uses_mgg_voxel_not_adapter_cell(
    launch_module, monkeypatch, tmp_path
):
    from adapters import drone_config

    monkeypatch.setattr(drone_config, "ADAPTER_CELL_M", 0.3)
    # A run floor above the body, so the floor sets the width.
    monkeypatch.setattr(drone_config, "MIN_AERIAL_FREE_RUN_M", 2.0)
    module, (_, drone) = load_drone_fleet_launch(
        monkeypatch, tmp_path, "mgg_voxel_source"
    )
    assert drone["RobotParams.size"][0] == pytest.approx(
        drone_config.MIN_AERIAL_FREE_RUN_M - module.MOLA_MAP_RESOLUTION_M + 1e-6
    )


def load_scenario_fleet_launch(monkeypatch, config, name):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    spec = importlib.util.spec_from_file_location(
        name, repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    return fleet_module.generate_launch_description()


def _executables(nodes, executable):
    return [node for node in nodes if getattr(node, "executable", "") == executable]


def test_only_ground_robots_run_a_local_planner(launch_module, monkeypatch):
    """Only the four ground robots run a local planner beside their planner;
    the drone's planner runs its own viewpoint selector."""
    repo = Path(__file__).parents[2]
    nodes = load_scenario_fleet_launch(
        monkeypatch, repo / "configs/5robot_subt_drone_v2.yaml", "mgg_v2_switch"
    )
    assert len(_executables(nodes, "mggplanner_node")) == 5
    local = _executables(nodes, "mgg_local_planner_node")
    assert len(local) == 4
    assert [node.namespace for node in local] == [
        f"robot_{i}/mgg/local_planner" for i in range(4)
    ]
    assert all(node.package == "mgg_ros" for node in local)
    # A local planner that exits shuts the fleet down, as a planner does.
    exits = [
        node.args[0].target_action
        for node in nodes
        if node.args and hasattr(node.args[0], "target_action")
    ]
    assert all(any(e is node for e in exits) for node in local)


def test_aerial_planner_runs_no_local_planner(launch_module):
    """An aerial planner runs the viewpoint selector itself, not a local
    planner."""
    nodes = launch_module.robot_nodes(
        "robot_4",
        "robot_4/odom",
        "/robot_4/odom",
        "/robot_4/tf",
        "/robot_4/tf_static",
        "params.yaml",
        True,
        planner_overrides={"RobotParams.type": "kAerialRobot"},
    )
    assert _executables(nodes, "mgg_local_planner_node") == []


def test_sim_planner_depth_is_opt_in_and_preserves_explicit_topics(
    launch_module, monkeypatch, tmp_path
):
    monkeypatch.setenv("SWARMDECK_MAPS_ROOT", str(tmp_path))
    monkeypatch.setenv("SWARMDECK_SIM_PLANNER_DEPTH", "1")
    monkeypatch.setenv("SWARMDECK_SIM_PLANNER_CLOUD", "1")
    for sim_time, topic, expected in (
        (True, None, "/robot_0/camera/planner_depth"),
        (True, "/explicit", "/explicit"),
        (False, None, "/robot_0/camera/depth_image"),
    ):
        nodes = launch_module.robot_nodes(
            "robot_0",
            "robot_0/odom",
            "/robot_0/odom",
            "/robot_0/tf",
            "/robot_0/tf_static",
            "params.yaml",
            sim_time,
            depth_topic=topic,
        )
        (local,) = _executables(nodes, "mgg_local_planner_node")
        assert dict(local.remappings)["depth_image"] == expected
        assert dict(local.remappings)["pointcloud"] == (
            "/robot_0/scan/planner_points" if sim_time else "/robot_0/scan/points"
        )


def test_v2_local_remaps(launch_module, monkeypatch, tmp_path):
    nodes = launch_module.robot_nodes(
        "robot_0",
        "robot_0/odom",
        "/robot_0/odom",
        "/robot_0/tf",
        "/robot_0/tf_static",
        "params.yaml",
        True,
    )
    planner = _executables(nodes, "mggplanner_node")[0]
    (local,) = _executables(nodes, "mgg_local_planner_node")
    remaps = local.remappings
    assert ("pointcloud", "/robot_0/scan/points") in remaps
    assert ("global_guidance", "/robot_0/mgg/global_guidance") in remaps
    assert ("no_go_zones", "/robot_0/mgg/no_go_zones") in remaps
    assert ("odometry", "/robot_0/odom") in remaps
    assert ("/tf", "/robot_0/tf") in remaps
    assert ("/tf_static", "/robot_0/tf_static") in remaps
    # The local planner reads the planner's own robot, planning and sensor
    # parameters, so both plan for the same body.
    assert local.parameters[:-1] == planner.parameters
    assert local.parameters[-1] == {
        "depth.enabled": True,
        "depth.frame_convention": "body",
        "scan_min_period_s": 0.25,
    }
    assert ("depth_image", "/robot_0/camera/depth_image") in remaps
    assert ("camera_info", "/robot_0/camera/camera_info") in remaps

    repo = Path(__file__).parents[2]
    import yaml

    config = yaml.safe_load(
        (repo / "adapters/adapter_ros2/config/bunker.yaml").read_text()
    )
    robot_config = tmp_path / "bunker_v2.yaml"
    robot_config.write_text(yaml.safe_dump(config))
    spec = importlib.util.spec_from_file_location(
        "mgg_hardware_v2", repo / "deploy/mgg/hardware.launch.py"
    )
    hardware = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hardware)
    monkeypatch.setenv("SWARMDECK_ROBOT_CONFIG", str(robot_config))
    monkeypatch.setenv("SWARMDECK_ROBOT_ID", "botman_0")
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["botman_0"]')
    description = hardware.generate_launch_description()
    (hw_local,) = _executables(description, "mgg_local_planner_node")
    hw_remaps = dict(hw_local.remappings)
    assert hw_remaps["pointcloud"] == "/botman_0/mgg/filtered_points"
    # Bunker hardware uses 64-beam Ouster OS0-64 and disables unsynced OAK depth
    # in the local planner by default.
    assert hw_local.parameters[-1]["depth.enabled"] is False
    assert hw_local.namespace == "botman_0/mgg/local_planner"

    # When use_depth_in_local_planner is enabled with camera_depth, depth is wired.
    depth_on_config = dict(config)
    depth_on_config["exploration"] = {
        **config["exploration"],
        "planner": {
            **config["exploration"]["planner"],
            "use_depth_in_local_planner": True,
        },
    }
    depth_on_path = tmp_path / "bunker_depth_on.yaml"
    depth_on_path.write_text(yaml.safe_dump(depth_on_config))
    monkeypatch.setenv("SWARMDECK_ROBOT_CONFIG", str(depth_on_path))
    depth_on_desc = hardware.generate_launch_description()
    (depth_on_local,) = _executables(depth_on_desc, "mgg_local_planner_node")
    depth_on_remaps = dict(depth_on_local.remappings)
    assert depth_on_local.parameters[-1]["depth.enabled"] is True
    assert depth_on_local.parameters[-1]["depth.frame_convention"] == "optical"
    assert depth_on_remaps["depth_image"] == "/oak/stereo/image_raw"
    assert depth_on_remaps["camera_info"] == "/oak/stereo/camera_info"

    # Without camera_depth configured, hardware local planner keeps depth disabled.
    no_depth_config = dict(depth_on_config)
    no_depth_config["topics"] = {
        k: v for k, v in config["topics"].items() if k != "camera_depth"
    }
    no_depth_path = tmp_path / "bunker_no_depth.yaml"
    no_depth_path.write_text(yaml.safe_dump(no_depth_config))
    monkeypatch.setenv("SWARMDECK_ROBOT_CONFIG", str(no_depth_path))
    no_depth_desc = hardware.generate_launch_description()
    (no_depth_local,) = _executables(no_depth_desc, "mgg_local_planner_node")
    assert no_depth_local.parameters[-1]["depth.enabled"] is False


def test_v2_acceptance_config():
    """The trial scenario is the drone scenario with an unlimited, uncapped
    mesh, and nothing else changed."""
    import yaml

    repo = Path(__file__).parents[2]
    cfg = yaml.safe_load((repo / "configs/5robot_subt_drone_v2.yaml").read_text())
    base = yaml.safe_load((repo / "configs/5robot_subt_drone.yaml").read_text())
    assert cfg["simulation"]["mesh"] == {
        **base["simulation"]["mesh"],
        "range": "unlimited",
        "cap_bandwidth": False,
    }
    rest = {k: v for k, v in cfg.items() if k != "name"}
    expected = {k: v for k, v in base.items() if k != "name"}
    for scenario in (rest, expected):
        scenario["simulation"] = {
            k: v for k, v in scenario["simulation"].items() if k != "mesh"
        }
    assert rest == expected


# The plan's base MGG SHA and phase 1a's temporary lane pin: phase 1b's
# temporary pin (C7a) must be neither, since both lack the drone wire.
PLAN_BASE_MGG_REV = "9494a98c4e47bd341bb9859ab2d604c415aba1b8"
P1A_LANE_MGG_REV = "e4903d3c23f97634c585b91ee961b2a7a5b32c1b"


def _scenario_planners(monkeypatch, name, module_name):
    repo = Path(__file__).parents[2]
    nodes = load_scenario_fleet_launch(
        monkeypatch, repo / "configs" / name, module_name
    )
    return _executables(nodes, "mggplanner_node")


def test_selector_merged_activation(launch_module, monkeypatch):
    """The merged launch gives the drone's planner its viewpoint selector."""
    planners = _scenario_planners(monkeypatch, "5robot_subt_drone.yaml", "mgg_selector")
    drone = planners[4].parameters[-1]
    assert drone["RobotParams.type"] == "kAerialRobot"
    selector = [k for k in drone if k.startswith("viewpoint_selector.")]
    scans = [
        r for r in planners[4].remappings if r[0] in ("scan_points", "scan_origin")
    ]
    assert selector and len(scans) == 2


def test_selector_parameters(launch_module, monkeypatch):
    from adapters.drone_config import DWELL_CLEARANCE_M, SCOUT_BAND_MARGIN_M
    from adapters.ego_route import lookahead_distance_m

    (planner,) = [
        p
        for p in _scenario_planners(
            monkeypatch, "5robot_subt_drone_v2.yaml", "mgg_selector_params"
        )
        if p.namespace == "robot_4/mgg"
    ]
    drone = planner.parameters[-1]
    remaps = planner.remappings
    cruise = drone["PlanningParams.v_max"]
    assert cruise == 3.0
    assert drone["viewpoint_selector.dwell_clearance_m"] == 1.0 == DWELL_CLEARANCE_M
    assert SCOUT_BAND_MARGIN_M == 0.15
    assert drone["viewpoint_selector.band_low_m"] == pytest.approx(0.8 + 0.125 + 0.15)
    assert drone["viewpoint_selector.band_high_m"] == pytest.approx(2.5 + 0.125 - 0.15)
    assert drone["viewpoint_selector.handover_distance_m"] == (
        lookahead_distance_m(cruise) + 0.5
    )
    assert drone["viewpoint_selector.v_max_mps"] == cruise
    assert drone["viewpoint_selector.yaw_rate_max_rps"] == (
        drone["PlanningParams.yaw_rate_max"]
    )
    assert drone["viewpoint_selector.window_size_m"] == [20.0, 20.0, 8.0]
    assert drone["viewpoint_selector.resolution"] == 0.2
    assert drone["viewpoint_selector.follow_vertical"] is True
    assert ("scan_points", "/robot_4/scan/points_odom") in remaps
    assert ("scan_origin", "/robot_4/scan/origin_odom") in remaps
    assert ("odometry", "/robot_4/odom") in remaps


def test_selector_image_pins_match():
    repo = Path(__file__).parents[2]
    mgg_revs = []
    for name in ("mgg", "sim", "robot-ros2"):
        text = (repo / f"deploy/docker/Dockerfile.{name}").read_text()
        mgg_revs += re.findall(r"^ARG MGG_REV=([0-9a-f]{40})$", text, re.M)
    assert len(mgg_revs) == 3
    assert len(set(mgg_revs)) == 1 and mgg_revs[0] != PLAN_BASE_MGG_REV
    assert mgg_revs[0] != P1A_LANE_MGG_REV


def test_selector_mgg_image_packages_ego_route():
    """C7a: the MGG image and its compose service carry adapters/ego_route.py,
    which fleet.launch.py reads the drone's lookahead from."""
    repo = Path(__file__).parents[2]
    dockerfile = (repo / "deploy/docker/Dockerfile.mgg").read_text()
    assert "COPY adapters/ego_route.py /app/adapters/ego_route.py" in dockerfile
    compose = (repo / "deploy/compose/docker-compose.yml").read_text()
    mgg = compose.split("\n  mgg:\n", 1)[1].split("\n  drone:\n", 1)[0]
    assert "../../adapters/ego_route.py:/app/adapters/ego_route.py:ro" in mgg


@pytest.mark.parametrize(
    "platform,expected",
    [
        ("bunker", 0),
        ("agilex_bunker", 0),
        ("botman", 0),
        ("aslan", 0),
        ("scout_mini", 1),
        ("spot", 2),
        ("boston_dynamics_spot", 2),
        ("drone", 3),
    ],
)
def test_coverage_type_uses_actual_platform_not_ground_category(
    launch_module, platform, expected
):
    assert launch_module.coverage_type_for_platform(platform) == expected


def test_unknown_coverage_platform_is_not_silently_bunker(launch_module):
    for platform in (None, "", "ground", "generic", "unknown"):
        with pytest.raises(ValueError, match="Unsupported coverage robot platform"):
            launch_module.coverage_type_for_platform(platform)
    assert "RobotParams.coverage_type" not in _planner_overrides(launch_module)


def test_mixed_fleet_wires_distinct_coverage_types(
    launch_module, monkeypatch, tmp_path
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "coverage_fleet.yaml"
    config.write_text("""fleet:
  robot_count: 4
  robot_type: bunker
  robot_types:
    robot_1: scout_mini
    robot_2: spot
    robot_3: drone
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    spec = importlib.util.spec_from_file_location(
        "coverage_fleet", repo / "deploy/mgg/fleet.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    nodes = module.generate_launch_description()
    planners = _executables(nodes, "mggplanner_node")
    assert [p.parameters[-1]["RobotParams.coverage_type"] for p in planners] == [
        0,
        1,
        2,
        3,
    ]
    locals_ = _executables(nodes, "mgg_local_planner_node")
    assert [p.parameters[-2]["RobotParams.coverage_type"] for p in locals_] == [0, 1, 2]


@pytest.mark.parametrize(
    "config_name,expected", [("bunker", 0), ("aslan_bunker", 0), ("spot", 2)]
)
def test_hardware_launch_wires_coverage_type_from_real_config(
    launch_module, monkeypatch, config_name, expected
):
    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "coverage_hardware", repo / "deploy/mgg/hardware.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setenv(
        "SWARMDECK_ROBOT_CONFIG",
        str(repo / f"adapters/adapter_ros2/config/{config_name}.yaml"),
    )
    monkeypatch.setenv("SWARMDECK_ROBOT_ID", "platform_0")
    nodes = module.generate_launch_description()
    assert (
        _executables(nodes, "mggplanner_node")[0].parameters[-1][
            "RobotParams.coverage_type"
        ]
        == expected
    )


@pytest.mark.parametrize("planner, local", [("ego", 1), ("mgg", 2)])
def test_a_drone_planned_by_mgg_runs_the_local_planner(
    launch_module, monkeypatch, tmp_path, planner, local
):
    """fleet.drone.planner: mgg flies Navigate on MGG's local paths: the
    drone gets a local planner beside the ground robot's, without depth."""
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text(f"""fleet:
  robot_count: 2
  robot_type: bunker
  robot_types:
    robot_1: drone
  lidar:
    profile: vlp16
  drone:
    planner: {planner}
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    spec = importlib.util.spec_from_file_location(
        f"mgg_local_{planner}", repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    locals_ = [
        node
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mgg_local_planner_node"
    ]
    assert len(locals_) == local
    if planner == "mgg":
        drone = locals_[1].parameters
        assert drone[2]["RobotParams.type"] == "kAerialRobot"
        assert drone[3]["depth.enabled"] is False


def test_hardware_launch_wires_clean_cloud_and_provenance(launch_module, monkeypatch):
    repo = Path(__file__).parents[2]
    spec = importlib.util.spec_from_file_location(
        "clean_cloud_hardware", repo / "deploy/mgg/hardware.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setenv(
        "SWARMDECK_ROBOT_CONFIG",
        str(repo / "adapters/adapter_ros2/config/aslan_bunker.yaml"),
    )
    monkeypatch.setenv("SWARMDECK_ROBOT_ID", "aslan_0")
    nodes = module.generate_launch_description()
    filter_procs = [
        node
        for node in nodes
        if getattr(node, "name", "") == "aslan_0_cloud_filter_sync"
    ]
    assert len(filter_procs) == 1
    cmd = filter_procs[0].cmd
    assert "--clean-output" in cmd
    assert "/aslan_0/mgg/clean_points" in cmd
    assert "--provenance-output" in cmd
    assert "/aslan_0/mgg/clean_points/capture_provenance" in cmd


def test_cloud_filter_sync_provenance_matches_capture_provider_contract():
    import hashlib
    import sys
    import types
    import numpy as np
    from autonomy.capture_providers import RawCaptureMetadata

    repo = Path(__file__).parents[2]
    # Stub ROS2 imports so cloud_filter_sync helpers can be tested without rclpy.
    saved = {}
    for mod in (
        "rclpy",
        "rclpy.duration",
        "rclpy.node",
        "rclpy.qos",
        "rclpy.time",
        "nav_msgs",
        "nav_msgs.msg",
        "sensor_msgs",
        "sensor_msgs.msg",
        "std_msgs",
        "std_msgs.msg",
        "tf2_ros",
    ):
        if mod in sys.modules:
            saved[mod] = sys.modules[mod]
        stub = types.ModuleType(mod)
        if mod == "sensor_msgs.msg":

            class _PF:
                FLOAT32 = 7

                def __init__(self, **kw):
                    self.__dict__.update(kw)

            stub.PointField = _PF
            stub.PointCloud2 = object
        elif mod == "std_msgs.msg":
            stub.Header = object
            stub.String = object
        elif mod == "nav_msgs.msg":
            stub.Odometry = object
        elif mod == "rclpy.node":
            stub.Node = object
        elif mod == "rclpy.duration":
            stub.Duration = object
        elif mod == "rclpy.qos":
            stub.QoSProfile = object
            stub.ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1)
            stub.qos_profile_sensor_data = object()
        elif mod == "rclpy.time":
            stub.Time = object
        elif mod == "tf2_ros":
            stub.Buffer = object
            stub.TransformException = Exception
            stub.TransformListener = object
        sys.modules[mod] = stub
    try:
        spec = importlib.util.spec_from_file_location(
            "cloud_filter_sync_test", repo / "deploy/mgg/cloud_filter_sync.py"
        )
        cfs = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cfs)
    finally:
        for mod in list(sys.modules):
            if mod in saved:
                sys.modules[mod] = saved[mod]

    pts = np.array([[1.25, -0.5, 0.1], [3.0, 2.0, -0.63]], dtype="<f4")
    pid1 = cfs._producer_id_for_topic("/aslan_0/mgg/clean_points")
    pid2 = cfs._producer_id_for_topic("/aslan_0/mgg/clean_points")
    assert pid1 == pid2 and len(pid1) == 32
    payload = cfs._build_capture_provenance(
        pts, stamp_ns=1797458000123456789, frame_id="os_lidar", producer_id=pid1
    )
    meta = RawCaptureMetadata.from_json(payload)
    expected_sha = hashlib.sha256(
        np.ascontiguousarray(pts, dtype="<f4").tobytes()
    ).hexdigest()
    assert meta.provider == "ouster_filtered"
    assert meta.frame_id == "os_lidar"
    assert meta.point_count == 2
    assert meta.points_sha256 == expected_sha


def test_jazzy_humble_interop_dds_profile_isolates_ros_discovery_info():
    import xml.etree.ElementTree as ET

    repo = Path(__file__).parents[2]
    ns = {"f": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    for filename in (
        "fastdds_jazzy_humble_interop.xml",
        "fastdds_local_jazzy_humble_interop.xml",
        "fastdds_peer_eno1_interop.xml",
    ):
        xml_path = repo / "deploy/dds" / filename
        assert xml_path.is_file(), filename
        root = ET.fromstring(xml_path.read_text())
        writers = root.findall(
            ".//f:data_writer[@profile_name='ros_discovery_info']", ns
        )
        readers = root.findall(
            ".//f:data_reader[@profile_name='ros_discovery_info']", ns
        )
        assert len(writers) == 1 and len(readers) == 1
        assert (
            writers[0].findtext(".//f:partition/f:names/f:name", namespaces=ns)
            == "jazzy_discovery"
        )
        assert (
            readers[0].findtext(".//f:partition/f:names/f:name", namespaces=ns)
            == "jazzy_discovery"
        )

    aslan_compose = (repo / "deploy/compose/docker-compose.robot-aslan.yml").read_text()
    botman_compose = (
        repo / "deploy/compose/docker-compose.robot-botman.yml"
    ).read_text()
    peer_compose = (repo / "deploy/compose/docker-compose.robot-peer.yml").read_text()
    assert "fastdds_local_jazzy_humble_interop.xml" in aslan_compose
    assert "fastdds_peer_eno1_interop.xml" in aslan_compose
    assert "fastdds_local_jazzy_humble_interop.xml" in botman_compose
    assert "fastdds_peer_eno1_interop.xml" in botman_compose
    assert "fastdds_jazzy_humble_interop.xml" in peer_compose
    assert "${SWARMDECK_COLOR_TOPIC:-/oak/rgb/image_raw/compressed}" in aslan_compose
    assert "${SWARMDECK_COLOR_TOPIC:-/oak/rgb/image_raw/compressed}" in botman_compose


def test_robot_poses_receives_peer_dds_profile_when_cross_domain(
    launch_module, monkeypatch
):
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "339e3a8e-222f-433f-b948-fc9b2428d158")
    monkeypatch.setenv("SWARMDECK_PEER_DOMAIN_ID", "60")
    monkeypatch.setenv(
        "SWARMDECK_PEER_DDS_PROFILE",
        "/app/swarmdeck/deploy/dds/fastdds_peer_eno1_interop.xml",
    )
    nodes = launch_module.robot_nodes(
        "aslan_0",
        "map",
        "/aslan_0/mgg/odom",
        "/tf",
        "/tf_static",
        "/tmp/hardware.yaml",
        False,
        robot_index=1,
        peers=["botman_0"],
        robot_poses="cslam",
    )
    poses = [n for n in nodes if getattr(n, "name", "") == "aslan_0_robot_poses"]
    assert len(poses) == 1
    assert poses[0].additional_env == {
        "FASTRTPS_DEFAULT_PROFILES_FILE": (
            "/app/swarmdeck/deploy/dds/fastdds_peer_eno1_interop.xml"
        )
    }
    for n in nodes:
        if getattr(n, "name", "") != "aslan_0_robot_poses":
            assert not getattr(n, "additional_env", None)


def test_sim_fleet_communication_range_and_multi_drone_sharing(
    launch_module, monkeypatch, tmp_path
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    monkeypatch.setenv("SWARMDECK_CONFIG", str(repo / "configs/6robot_subt_urban.yaml"))
    spec = importlib.util.spec_from_file_location(
        "mgg_subt_urban_launch", repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    planners = [
        node
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    assert len(planners) == 6
    assert all(p.parameters[-1]["communication_range"] == 400.0 for p in planners)

    # Without simulation.mesh.range_m, sim matches hardware.yaml unlimited sharing (0.0),
    # and multi-drone fleets receive each other's aerial_peer_robot_ids for 3D graph sharing.
    cfg = tmp_path / "two_drones.yaml"
    cfg.write_text("""fleet:
  robot_count: 3
  robot_type: bunker
  robot_types:
    robot_1: drone
    robot_2: drone
  lidar:
    profile: os1_32
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(cfg))
    planners2 = [
        node
        for node in fleet_module.generate_launch_description()
        if getattr(node, "executable", "") == "mggplanner_node"
    ]
    assert all(p.parameters[-1]["communication_range"] == 0.0 for p in planners2)
    assert planners2[0].parameters[-1]["aerial_peer_robot_ids"] == [2, 3]
    assert planners2[1].parameters[-1]["aerial_peer_robot_ids"] == [3]
    assert planners2[2].parameters[-1]["aerial_peer_robot_ids"] == [2]
