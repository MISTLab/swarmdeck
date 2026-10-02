"""Depth observations retain only measured rays and follow lidar graph anchors."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / "swarmdeck_ros/src/swarmdeck_peer"))
from swarmdeck_peer.depth_capture import DepthConfig, project_depth, depth_enabled
from autonomy.contracts import SubmapId, KeyframeId


def test_depth_range_invalid_and_capture_stamp():
    calls = []

    def lookup(stamp):
        calls.append(stamp)
        return np.eye(4), stamp

    result = project_depth(np.array([[0, np.nan, np.inf, -1, .1, 2, 4]]),
                           np.eye(3), 123000000, lookup,
                           DepthConfig(stride=1))
    assert calls == [123000000]
    assert len(result.points) == 0  # off-axis 2 m axial return exceeds radial cap
    result = project_depth(np.array([[2.0]]), np.eye(3), 123000000, lookup,
                           DepthConfig(stride=1))
    np.testing.assert_allclose(result.points, [[0, 0, 2]])
    np.testing.assert_allclose(result.origin, [0, 0, 0])


def test_depth_rejects_stale_pose():
    with pytest.raises(ValueError, match="stale"):
        project_depth(np.ones((1, 1)), np.eye(3), 200000000,
                      lambda stamp: (np.eye(4), stamp - 100000001), DepthConfig())


def test_drone_forced_off_and_unknown_platform_fail_closed():
    assert not depth_enabled(True, "drone")
    assert not depth_enabled(True, "unknown")
    assert depth_enabled(True, "bunker")
    assert not depth_enabled(False, "botman")


def test_source_identity_backward_compatible():
    key = KeyframeId("robot_0", "00000000-0000-0000-0000-000000000001", 0)
    legacy = SubmapId.from_keyframe(key)
    depth = SubmapId(key.robot_id, key.session_id, 0, "depth")
    assert legacy.stable_id.endswith("/submap/0")
    assert depth.stable_id == legacy.stable_id + "/depth"
    assert SubmapId.from_dict(dict(robot_id=key.robot_id, session_id=key.session_id, seq=0)) == legacy
