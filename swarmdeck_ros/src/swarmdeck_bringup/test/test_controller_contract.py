"""Static contract for the simulated FollowPath controller's collision critic.

DWB's BaseObstacle scores only the cost under the robot centre, so a Bunker
nose or a Spot flank can sit inside a lethal cell while every trajectory is
still accepted (diag-nav, mechanism A). Every simulated platform must use
ObstacleFootprint, which rejects a trajectory whose footprint border touches
lethal space.
"""

import ast
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[4]
SIM_PARAMS = REPO / "swarmdeck_ros/src/swarmdeck_nav/config/nav2_params.yaml"
SESSION = REPO / "swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py"
sys.path.insert(0, str(REPO / "swarmdeck_ros/src/swarmdeck_sim/scenario"))

from spawn_fleet import ROBOT_PROFILES  # noqa: E402


def _follow_path(path: Path) -> dict:
    document = yaml.safe_load(path.read_text().replace("<robot_namespace>", "r0"))
    return document["controller_server"]["ros__parameters"]["FollowPath"]


def _sim_nav_launch_arguments() -> dict:
    """The literal launch_arguments keys session.launch.py passes to nav.launch.py."""
    for node in ast.walk(ast.parse(SESSION.read_text())):
        if isinstance(node, ast.Dict) and any(
            isinstance(key, ast.Constant) and key.value == "footprint"
            for key in node.keys
        ):
            return {key.value: value for key, value in zip(node.keys, node.values)}
    raise AssertionError("session.launch.py passes no footprint to nav.launch.py")


def test_simulation_launches_nav_with_the_sim_params_and_a_footprint():
    arguments = _sim_nav_launch_arguments()
    # No params_file override: every simulated robot gets nav2_params.yaml.
    assert "params_file" not in arguments
    assert ast.unparse(arguments["footprint"]) == "robot.footprint"


@pytest.mark.parametrize("platform", sorted(ROBOT_PROFILES))
def test_simulated_platform_controller_checks_the_whole_footprint(platform):
    corners = yaml.safe_load(ROBOT_PROFILES[platform].footprint)
    assert len(corners) == 4, platform
    follow_path = _follow_path(SIM_PARAMS)
    critics = follow_path["critics"]
    assert "ObstacleFootprint" in critics, platform
    assert "BaseObstacle" not in critics, platform
    # Same weight BaseObstacle had, so only the collision test changes.
    assert follow_path["ObstacleFootprint.scale"] == 0.02
    assert "BaseObstacle.scale" not in follow_path
