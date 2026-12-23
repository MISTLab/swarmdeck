"""The inter-robot transforms MGG's roadmap merge receives, without ROS."""

import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest

PATH = Path(__file__).parents[2] / "deploy/mgg/robot_poses.py"
SPEC = importlib.util.spec_from_file_location("robot_poses_under_test", PATH)
robot_poses = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(robot_poses)


def planar(x, y, yaw, z=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1.0]])


def authority(robot, component, transform, **extra):
    return {
        "robot_id": robot,
        "component_id": component,
        "planning_frame": f"{robot}/odom",
        "T_component_planning": transform.tolist(),
        **extra,
    }


def test_cslam_places_peers_of_the_same_component_only():
    poses = robot_poses.CslamPoses()
    poses.update("robot_0", authority("robot_0", "c1", planar(1.0, 0.0, 0.0)))
    poses.update("robot_1", authority("robot_1", "c1", planar(3.0, 2.0, math.pi / 2)))
    poses.update("robot_2", authority("robot_2", "c2", planar(0.0, 0.0, 0.0)))
    frame, placed = poses.transforms("robot_0")
    assert frame == "robot_0/odom"
    assert list(placed) == ["robot_1"]
    peer_frame, transform = placed["robot_1"]
    assert peer_frame == "robot_1/odom"
    # robot_1's origin sits 2 m east and 2 m north of robot_0's, turned 90 deg.
    np.testing.assert_allclose(transform, planar(2.0, 2.0, math.pi / 2), atol=1e-12)
    # Until C-SLAM links robot_2, it is placed for nobody.
    assert poses.transforms("robot_2")[1] == {}


@pytest.mark.parametrize(
    "bad",
    [
        None,
        {"state": "resetting", "robot_id": "robot_1"},
        authority("robot_9", "c1", np.eye(4)),
        authority("robot_1", "c1", np.eye(4) * 2.0),
        authority("robot_1", "", np.eye(4)),
    ],
)
def test_cslam_forgets_a_peer_without_a_valid_authority(bad):
    poses = robot_poses.CslamPoses()
    poses.update("robot_0", authority("robot_0", "c1", np.eye(4)))
    poses.update("robot_1", authority("robot_1", "c1", np.eye(4)))
    assert "robot_1" in poses.transforms("robot_0")[1]
    poses.update("robot_1", bad)
    assert poses.transforms("robot_0")[1] == {}


def test_ground_truth_places_odometry_frames_in_the_world():
    poses = robot_poses.GroundTruthPoses()
    # robot_0 spawned at (0, 0); robot_1 at (5, 1) facing north, and its
    # odometry has since drifted: it believes it is at (2, 0) when it is at
    # (5, 3.1) in the world.
    poses.add_truth("robot_0", 100, planar(1.0, 0.0, 0.0))
    assert poses.add_odometry("robot_0", 100, "robot_0/odom", planar(1.0, 0.0, 0.0))
    poses.add_truth("robot_1", 200, planar(5.0, 3.1, math.pi / 2))
    # Paired with the ground truth of its own tick, or the nearest in 50 ms.
    assert not poses.add_odometry(
        "robot_1", 200 + 60_000_000, "robot_1/odom", planar(2.0, 0.0, 0.0)
    )
    assert poses.add_odometry(
        "robot_1", 200 + 40_000_000, "/robot_1/odom", planar(2.0, 0.0, 0.0)
    )
    frame, placed = poses.transforms("robot_0")
    assert frame == "robot_0/odom"
    peer_frame, transform = placed["robot_1"]
    assert peer_frame == "robot_1/odom"
    np.testing.assert_allclose(transform, planar(5.0, 1.1, math.pi / 2), atol=1e-12)


def test_ground_truth_history_is_bounded():
    poses = robot_poses.GroundTruthPoses()
    for stamp in range(robot_poses.MAX_TRUTH_SAMPLES + 10):
        poses.add_truth("robot_0", stamp * 10**9, np.eye(4))
    assert len(poses.truth["robot_0"]) == robot_poses.MAX_TRUTH_SAMPLES
    assert 0 not in poses.truth["robot_0"]


@pytest.mark.parametrize("yaw", [0.0, 0.7, math.pi / 2, math.pi, -2.5])
def test_quaternion_round_trip(yaw):
    rotation = planar(0.0, 0.0, yaw)[:3, :3]
    q = robot_poses.quaternion(rotation)
    np.testing.assert_allclose(
        robot_poses.pose_matrix((0, 0, 0), q)[:3, :3], rotation, atol=1e-12
    )


def test_missing_and_found_transforms_are_logged_once():
    lines = []
    announcements = robot_poses.Announcements("robot_0", "cslam", lines.append)
    for _ in range(3):
        announcements.update(["robot_1", "robot_2"], {"robot_2": None})
    assert len(lines) == 2
    assert "no transform to robot_1" in lines[0]
    assert "C-SLAM map component" in lines[0]
    assert "sharing roadmaps with robot_2" in lines[1]
    announcements.update(["robot_1", "robot_2"], {"robot_1": None, "robot_2": None})
    assert len(lines) == 3


def test_source_defaults_to_cslam(monkeypatch):
    monkeypatch.delenv("SWARMDECK_ROBOT_POSES", raising=False)
    assert robot_poses.selected_source() == "cslam"
    monkeypatch.setenv("SWARMDECK_ROBOT_POSES", "ground_truth")
    assert robot_poses.selected_source() == "ground_truth"
    with pytest.raises(ValueError):
        robot_poses.selected_source("odometry")


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def test_cslam_placements_expire_when_authorities_stop():
    clock = FakeClock()
    poses = robot_poses.CslamPoses(clock)
    poses.update("robot_0", authority("robot_0", "c1", np.eye(4)))
    poses.update("robot_1", authority("robot_1", "c1", np.eye(4)))
    assert "robot_1" in poses.transforms("robot_0")[1]
    # robot_1's authority stops: its placement is withdrawn, not republished.
    clock.now += robot_poses.SOURCE_TTL_S / 2
    poses.update("robot_0", authority("robot_0", "c1", np.eye(4)))
    clock.now += robot_poses.SOURCE_TTL_S / 2 + 0.1
    assert poses.transforms("robot_0") == ("robot_0/odom", {})
    # Our own authority stopping withdraws every transform.
    poses.update("robot_1", authority("robot_1", "c1", np.eye(4)))
    clock.now += robot_poses.SOURCE_TTL_S + 0.1
    assert poses.transforms("robot_0") == (None, {})


def test_ground_truth_placements_expire_when_pairs_stop():
    clock = FakeClock()
    poses = robot_poses.GroundTruthPoses(clock)
    for robot in ("robot_0", "robot_1"):
        poses.add_truth(robot, 100, np.eye(4))
        assert poses.add_odometry(robot, 100, f"{robot}/odom", np.eye(4))
    assert "robot_1" in poses.transforms("robot_0")[1]
    clock.now += robot_poses.SOURCE_TTL_S + 0.1
    poses.add_truth("robot_0", 200, np.eye(4))
    assert poses.add_odometry("robot_0", 200, "robot_0/odom", np.eye(4))
    # robot_1's simulator feed stopped: no transform to it any more.
    assert poses.transforms("robot_0") == ("robot_0/odom", {})


def test_cslam_falls_back_to_shared_deployment_frame_and_prefers_same_component():
    clock = FakeClock()
    poses = robot_poses.CslamPoses(clock)
    poses.update("robot_0", authority("robot_0", "c0", planar(0.0, 0.0, 0.0)))
    poses.update("robot_1", authority("robot_1", "c1", planar(0.0, 0.0, 0.0)))
    # Separate C-SLAM components with no deployment placements -> nothing shared.
    assert poses.transforms("robot_0") == ("robot_0/odom", {})

    # Both robots report placements in the same deployment frame.
    poses.update_deployment("robot_0", "dep:1", "c0", planar(10.0, 20.0, 0.0, z=7.5))
    poses.update_deployment(
        "robot_1", "dep:1", "c1", planar(14.0, 22.0, math.pi / 2, z=7.5)
    )
    frame, placed = poses.transforms("robot_0")
    assert frame == "robot_0/odom"
    assert list(placed) == ["robot_1"]
    np.testing.assert_allclose(
        placed["robot_1"][1], planar(4.0, 2.0, math.pi / 2, z=0.0), atol=1e-12
    )

    # Stale deployment component_id (after a component change) is ignored until updated.
    poses.update("robot_1", authority("robot_1", "c1_new", planar(0.0, 0.0, 0.0)))
    assert poses.transforms("robot_0")[1] == {}

    # When C-SLAM merges both into the same component, C-SLAM transform wins.
    poses.update("robot_1", authority("robot_1", "c0", planar(3.5, 1.5, 0.0)))
    _, placed = poses.transforms("robot_0")
    np.testing.assert_allclose(placed["robot_1"][1], planar(3.5, 1.5, 0.0), atol=1e-12)

    # Authority expiry withdraws the peer even though deployment placement was cached.
    clock.now += robot_poses.SOURCE_TTL_S + 0.1
    poses.update("robot_0", authority("robot_0", "c0", planar(0.0, 0.0, 0.0)))
    assert poses.transforms("robot_0")[1] == {}


def test_should_relay_peer_pose_filters_self_and_malformed():
    own = json.dumps({"robot_id": "aslan_0", "x": 1.0, "y": 2.0})
    other = json.dumps({"robot_id": "botman_0", "x": 3.0, "y": 4.0})
    assert robot_poses.should_relay_peer_pose(own, "aslan_0", outbound=True) is True
    assert robot_poses.should_relay_peer_pose(other, "aslan_0", outbound=True) is False
    assert robot_poses.should_relay_peer_pose(other, "aslan_0", outbound=False) is True
    assert robot_poses.should_relay_peer_pose(own, "aslan_0", outbound=False) is False
    assert (
        robot_poses.should_relay_peer_pose("not json", "aslan_0", outbound=True)
        is False
    )
    assert robot_poses.should_relay_peer_pose("{}", "aslan_0", outbound=False) is False
