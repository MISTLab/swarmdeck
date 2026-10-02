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

    result = project_depth(
        np.array([[0, np.nan, np.inf, -1, 0.1, 2, 4]]),
        np.eye(3),
        123000000,
        lookup,
        DepthConfig(stride=1),
    )
    assert calls == [123000000]
    assert len(result.points) == 0  # off-axis 2 m axial return exceeds radial cap
    result = project_depth(
        np.array([[2.0]]), np.eye(3), 123000000, lookup, DepthConfig(stride=1)
    )
    np.testing.assert_allclose(result.points, [[0, 0, 2]])
    np.testing.assert_allclose(result.origin, [0, 0, 0])


def test_depth_rejects_stale_pose():
    with pytest.raises(ValueError, match="stale"):
        project_depth(
            np.ones((1, 1)),
            np.eye(3),
            200000000,
            lambda stamp: (np.eye(4), stamp - 100000001),
            DepthConfig(),
        )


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
    assert (
        SubmapId.from_dict(
            dict(robot_id=key.robot_id, session_id=key.session_id, seq=0)
        )
        == legacy
    )


def test_depth_origin_floor_patch_source_and_retraction(tmp_path):
    from autonomy.tests.test_mapping import mapper, capture, calibration, solution, pose
    from swarmdeck_peer.depth_capture import DepthObservation, store_observation
    from autonomy.mapping import OccupancyState
    from autonomy.contracts import (
        GraphSolution,
        ComponentRevision,
        component_id_for_anchor,
    )
    from autonomy.replication import _stable_id, ReplicaStore

    m = mapper(tmp_path)
    lidar = capture()
    m.add_capture(lidar, calibration(), [[3, 0, 0]])
    component = component_id_for_anchor(lidar.keyframe_id)
    assert m.occupancy_query(component, (0.5, 0, 0)).state == OccupancyState.UNKNOWN
    mount = np.eye(4)
    mount[:3, 3] = [0, 0, 0.5]
    obs = DepthObservation(
        np.array([[x, y, 0] for x in (0.4, 0.5, 0.6) for y in (-0.1, 0, 0.1)]),
        mount[:3, 3],
        200,
        mount,
    )
    assert store_observation(m, lidar.keyframe_id, pose(0), obs, "camera")
    assert m.occupancy_query(component, (0.5, 0, 0)).state == OccupancyState.OCCUPIED
    assert m.terrain_query(component, (0.5, 0, 0.1)).known
    m.apply_solution(solution(lidar.keyframe_id, 1, 1))
    submaps = m.snapshot_dict()["manifests"][0]["submaps"]
    assert {s["submap_id"]["source"] for s in submaps} == {"", "depth"}
    assert len({_stable_id(s) for s in submaps}) == 2
    assert len({ReplicaStore._submap_key(s) for s in submaps}) == 2
    assert all(s["T_component_submap"][0][3] == 1 for s in submaps)
    assert (
        m.store.get_capture(lidar.keyframe_id)["capture"]["sensor_frame"] == "r1/lidar"
    )
    assert (
        m.store.get_capture(lidar.keyframe_id, source="depth")["capture"][
            "sensor_frame"
        ]
        == "camera"
    )
    # Retraction affects every observation anchored to this keyframe. A second
    # keyframe keeps the graph anchor valid during the retraction.
    other = capture(1)
    m.add_capture(other, calibration(), [[4, 0, 0]])
    revision = ComponentRevision(component_id_for_anchor(lidar.keyframe_id), 0, 2)
    m.apply_solution(
        GraphSolution(
            revision,
            other.keyframe_id,
            (other.keyframe_id,),
            {other.keyframe_id: pose(0)},
            retracted_keyframes=(lidar.keyframe_id,),
        )
    )
    assert all(s.submap_id.seq == 1 for s in m.store.active_submaps())
    tombstones = m.snapshot_dict()["manifests"][0]["tombstones"]
    assert any("/depth:keyframe_retracted" in value for value in tombstones)
    m.store.close()


def test_worker_drops_busy_rate_limits_and_survives_errors():
    from threading import Event
    from swarmdeck_peer.depth_capture import DepthWorker

    entered, release = Event(), Event()

    def process(item):
        entered.set()
        assert release.wait(2)
        raise ValueError("bad frame")

    worker = DepthWorker(process, hz=2)
    try:
        assert worker.submit(1)
        assert entered.wait(1)
        assert not worker.submit(2)
        assert worker.counters["dropped_busy"] == 1
    finally:
        release.set()
        worker.close()
    assert worker.counters["rejected"] == 1
    assert not worker.thread.is_alive()


def test_invalid_pixels_produce_no_store_or_rays(tmp_path):
    from autonomy.tests.test_mapping import mapper, capture, pose
    from swarmdeck_peer.depth_capture import store_observation

    m = mapper(tmp_path)
    obs = project_depth(
        np.array([[0, -1, np.nan, np.inf]]),
        np.eye(3),
        100,
        lambda stamp: (np.eye(4), stamp),
        DepthConfig(stride=1),
    )
    assert not store_observation(m, capture().keyframe_id, pose(0), obs, "camera")
    assert not m.store.active_submaps()
    m.store.close()
