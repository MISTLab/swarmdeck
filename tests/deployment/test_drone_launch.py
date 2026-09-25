"""The drone launch without a ROS installation."""

import importlib.util
import json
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
    remaps = dict(drone_launch.ego_remappings("robot_4"))
    assert remaps["odom_world"] == "/robot_4/odom"
    assert remaps["grid_map/odom"] == "/robot_4/odom"
    assert remaps["grid_map/cloud"] == "/robot_4/scan/points_odom"
    # Drones share trajectories with each other on one topic.
    assert remaps["planning/broadcast_bspline_from_planner"] == "/ego/broadcast_bspline"
    assert remaps["planning/broadcast_bspline_to_planner"] == "/ego/broadcast_bspline"


def test_traj_server_feeds_the_setpoint_bridge(drone_launch):
    planner, server = drone_launch.ego_nodes("robot_4", 0, 3.0, 3.0)
    assert planner.executable == "ego_planner_node"
    assert server.executable == "traj_server"
    assert planner.namespace == server.namespace == "/robot_4/ego"
    assert ("/position_cmd", "/robot_4/flight/position_cmd") in server.remappings
    assert ("planning/bspline", "planning/bspline") in server.remappings


def test_planner_speed_and_frame_come_from_the_caller(drone_launch):
    params = drone_launch.ego_parameters("robot_4", 1, 5.0, 3.5)
    assert params["manager/max_vel"] == params["optimization/max_vel"] == 5.0
    assert params["bspline/limit_vel"] == 5.0
    assert params["manager/max_acc"] == 3.5
    assert params["manager/drone_id"] == 1
    assert params["grid_map/frame_id"] == "robot_4/odom"
    assert params["fsm/flight_type"] == 1  # goals from a topic


def test_robots_come_from_the_environment(drone_launch, monkeypatch):
    monkeypatch.setenv("SWARMDECK_DRONE_ROBOTS", json.dumps(["robot_4"]))
    monkeypatch.setenv("SWARMDECK_DRONE_MAX_VEL", "3.0")
    nodes = drone_launch.generate_launch_description()
    assert [n.namespace for n in nodes] == ["/robot_4/ego", "/robot_4/ego"]
