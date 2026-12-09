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
    assert {s["submap_id"].get("source", "") for s in submaps} == {"", "depth"}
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


def test_range_boundary_and_voxel_filter_keep_real_returns():
    config = DepthConfig(stride=1)
    for value, count in ((0.15, 0), (0.1501, 1), (3.5, 1), (3.50001, 0)):
        obs = project_depth(
            np.array([[value]]),
            np.eye(3),
            100,
            lambda stamp: (np.eye(4), stamp),
            config,
        )
        assert len(obs.points) == count
    mount = np.eye(4)
    mount[0, 3] = 1.0
    k = np.diag([1000.0, 1000.0, 1.0])
    obs = project_depth(np.ones((2, 2)), k, 100, lambda stamp: (mount, stamp), config)
    assert len(obs.points) == 1
    np.testing.assert_array_equal(obs.points[0], [1, 0, 1])
    np.testing.assert_array_equal(obs.origin, [1, 0, 0])


def test_legacy_wire_bytes_and_depth_reader_roundtrip(tmp_path):
    from autonomy.tests.test_mapping import mapper, capture, calibration, pose
    from swarmdeck_peer.depth_capture import DepthObservation, store_observation
    from swarmdeck_server.api.replica_components import _manifest, _tombstone
    from swarmdeck_server.api.replica_views import _submap_id
    from autonomy.contracts import _jsonable
    from dataclasses import asdict

    m = mapper(tmp_path)
    cap = capture()
    m.add_capture(cap, calibration(), [[3, 0, 0]])
    before = m.snapshot_dict()["manifests"][0]
    assert "source" not in before["submaps"][0]["submap_id"]
    assert _jsonable(asdict(_manifest(before))) == before
    obs = DepthObservation(np.array([[0.5, 0, 0]]), np.zeros(3), 200, np.eye(4))
    store_observation(m, cap.keyframe_id, pose(0), obs, "camera")
    after = m.snapshot_dict()["manifests"][0]
    assert _jsonable(asdict(_manifest(after))) == after
    ids = {_submap_id(s["submap_id"]) for s in after["submaps"]}
    assert len(ids) == 2
    depth_id = next(v for v in ids if v.endswith("/depth"))
    assert _tombstone(depth_id + ":keyframe_retracted") == (depth_id, "r1")
    # SQLite/WAL reopening must not conflate the two source identities.
    m.store.close()
    reopened = mapper(tmp_path)
    assert {s.submap_id.stable_id for s in reopened.store.active_submaps()} == ids
    reopened.store.close()


def test_mission_gc_retains_and_removes_both_sources(tmp_path):
    from autonomy.tests.test_mapping import mapper, capture, calibration, pose
    from swarmdeck_peer.depth_capture import DepthObservation, store_observation
    from autonomy.mission_gc import garbage_collect_missions

    mission = "00000000-0000-0000-0000-000000000001"
    current = "00000000-0000-0000-0000-000000000002"
    m = mapper(tmp_path / mission / "r1" / "geometry")
    cap = capture()
    m.add_capture(cap, calibration(), [[3, 0, 0]])
    store_observation(
        m,
        cap.keyframe_id,
        pose(0),
        DepthObservation(np.array([[0.5, 0, 0]]), np.zeros(3), 200, np.eye(4)),
        "camera",
    )
    chunks = tuple(m.store.chunks_dir.iterdir())
    assert len(chunks) == 2
    m.store.close()
    garbage_collect_missions(tmp_path, mission, keep_recent=0, log=lambda _: None)
    assert all(p.exists() for p in chunks)
    garbage_collect_missions(tmp_path, current, keep_recent=0, log=lambda _: None)
    assert not (tmp_path / mission).exists()


def test_worker_rate_limit_and_recovery(monkeypatch):
    from threading import Event
    import time
    from swarmdeck_peer import depth_capture

    clock = [1.0]
    monkeypatch.setattr(depth_capture.time, "monotonic", lambda: clock[0])
    calls = []
    finished = Event()

    def process(value):
        calls.append(value)
        finished.set()

    worker = depth_capture.DepthWorker(process, hz=2)
    try:
        assert worker.submit(1)
        assert finished.wait(1)
        for _ in range(1000):
            with worker.lock:
                if not worker.busy:
                    break
            time.sleep(0.001)
        assert not worker.submit(2)
        assert worker.counters["dropped_rate"] == 1
        clock[0] += 0.5
        finished.clear()
        assert worker.submit(3)
        assert finished.wait(1)
    finally:
        worker.close()
    assert calls == [1, 3]


def test_capability_gate_blocks_old_native_server_peers_and_stale_runs():
    from swarmdeck_peer.depth_capture import (
        consumers_support_depth,
        fleet_supports_depth,
    )

    status = dict(version=1, error="", run_id="current", depth_observation_contract=1)
    assert consumers_support_depth(status, "current", 1)
    for old in (
        {},
        {k: v for k, v in status.items() if k != "depth_observation_contract"},
        {**status, "run_id": "old"},
        {**status, "error": "native failed"},
    ):
        assert not consumers_support_depth(old, "current", 1)
    assert not consumers_support_depth(status, "current", 0)
    capability = dict(
        depth_observation_contract=1, peers={"r1": {"run_id": "current", "contract": 1}}
    )
    assert fleet_supports_depth(capability, {"r1": "current"})
    assert not fleet_supports_depth(capability, {"r1": "current", "r2": "unknown"})
    assert not fleet_supports_depth(capability, {"r1": "new-run"})
    assert not fleet_supports_depth(
        {**capability, "peers": {"r1": {"run_id": "current", "contract": 0}}},
        {"r1": "current"},
    )


def test_server_and_peer_capabilities_are_reported_without_enabling_depth(monkeypatch):
    import asyncio
    from types import SimpleNamespace
    from swarmdeck_server.api import autonomy_routes

    peers = {"r1": {"run_id": "current", "contract": 1}}
    monkeypatch.setattr(
        autonomy_routes,
        "store",
        lambda: SimpleNamespace(observation_contracts=lambda mission: peers),
    )
    assert asyncio.run(autonomy_routes.capabilities("mission")) == {
        "depth_observation_contract": 1,
        "peers": peers,
    }
    root = Path(__file__).parents[2]
    assert (
        "SWARMDECK_DEPTH_ENABLED=true" in (root / "configs/depth_sim.env").read_text()
    )
    assert (
        "SWARMDECK_DEPTH_ENABLED=false"
        in (root / "configs/depth_botman.env").read_text()
    )


def test_replica_capability_advertisement_is_scoped_to_current_run(tmp_path):
    import hashlib
    from autonomy.tests.test_replication import envelope
    from autonomy.replication import ReplicaStore

    mission = "00000000-0000-0000-0000-000000000001"
    store = ReplicaStore(tmp_path)
    data = b"points"
    store.put_chunk(hashlib.sha256(data).hexdigest(), data)
    old = envelope(mission)
    store.publish(old)
    assert store.observation_contracts(mission)["robot_0"]["contract"] is None
    new = {**envelope(mission, revision=2), "depth_observation_contract": 1}
    store.publish(new)
    decoded = store.stats["stored_bodies_decoded"]
    assert store.observation_contracts(mission) == {
        "robot_0": {"run_id": new["run_id"], "contract": 1}
    }
    assert store.stats["stored_bodies_decoded"] == decoded
    # Replacing the run with an older implementation removes its capability.
    replaced = envelope(mission, map_epoch=1)
    store.publish(replaced)
    assert store.observation_contracts(mission)["robot_0"] == {
        "run_id": replaced["run_id"],
        "contract": None,
    }
    store.close()


def test_depth_rate_and_pose_age_caps_are_not_overridable():
    with pytest.raises(ValueError, match="2 Hz"):
        DepthConfig(hz=2.01)
    with pytest.raises(ValueError, match="pose age"):
        DepthConfig(max_pose_age_s=0.1001)


def test_offline_benchmark_labels_synthetic_and_measures_bounded_submit(tmp_path):
    from tools.depth_capture_bench import benchmark, synthetic

    fixture = tmp_path / "synthetic.npz"
    synthetic(fixture)
    result = benchmark(fixture, tmp_path, 2, None, 1)
    assert "synthetic" in result["label"].lower()
    assert result["busy_worker_callback"]["dropped_busy"] == 1000
    assert result["retained_depth_points"][0] > 0


def test_depth_capture_preserves_rectified_calibration_provenance(tmp_path):
    from autonomy.tests.test_mapping import mapper, capture, calibration, pose
    from swarmdeck_peer.depth_capture import store_observation

    m = mapper(tmp_path)
    cap = capture()
    m.add_capture(cap, calibration(), [[3, 0, 0]])
    k = np.diag([200.0, 200.0, 1.0])
    observation = project_depth(
        np.ones((2, 2)), k, 200, lambda stamp: (np.eye(4), stamp), DepthConfig(stride=1)
    )
    store_observation(m, cap.keyframe_id, pose(0), observation, "camera")
    stored = m.store.get_capture(cap.keyframe_id, source="depth")
    stored_calibration = stored["calibration"]
    assert stored_calibration["intrinsics"] == list(k.ravel())
    assert stored_calibration["sensor_frame"] == "camera"
    assert stored_calibration["distortion_model"] == "none"
    assert stored["capture"]["depth_timestamp_ns"] == 200
    m.store.close()


def test_depth_profiles_pass_rectified_info_through_both_compose_overlays():
    root = Path(__file__).parents[2]
    profile = (root / "configs/depth_botman.env").read_text()
    assert "SWARMDECK_DEPTH_INFO_TOPIC=/oak/stereo/camera_info" in profile
    assert "SWARMDECK_COLOR_INFO_TOPIC=/oak/rgb/camera_info" in profile
    for name in ("docker-compose.yml", "docker-compose.robot-peer.yml"):
        assert (
            'SWARMDECK_DEPTH_INFO_TOPIC: "${SWARMDECK_DEPTH_INFO_TOPIC:-}"'
            in (root / "deploy/compose" / name).read_text()
        )


def test_depth_chunk_fsync_does_not_hold_capture_metadata_lock(tmp_path, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    from autonomy.tests.test_mapping import mapper, capture, pose
    from autonomy import mapping
    from swarmdeck_peer.depth_capture import DepthObservation, prepare_observation

    m = mapper(tmp_path)
    original = mapping.os.fsync
    acquired = []

    def fsync(fd):
        def probe():
            held = m.store._lock.acquire(timeout=0.2)
            if held:
                m.store._lock.release()
            return held

        with ThreadPoolExecutor(1) as pool:
            acquired.append(pool.submit(probe).result())
        original(fd)

    monkeypatch.setattr(mapping.os, "fsync", fsync)
    commit = prepare_observation(
        m,
        capture().keyframe_id,
        pose(0),
        DepthObservation(np.array([[0.0, 0.0, 1.0]]), np.zeros(3), 100, np.eye(4)),
        "camera",
    )
    assert acquired and all(acquired)
    assert not m.store.active_submaps()
    commit()
    assert len(m.store.active_submaps()) == 1
    # A duplicate immutable chunk must not acquire a new fsync cost.
    acquired.clear()
    commit = prepare_observation(
        m,
        capture().keyframe_id,
        pose(0),
        DepthObservation(np.array([[0.0, 0.0, 1.0]]), np.zeros(3), 100, np.eye(4)),
        "camera",
    )
    assert acquired == []
    commit()
    m.store.close()


def test_depth_worker_separates_capability_errors_and_keeps_rolling_stats():
    from threading import Event
    from swarmdeck_peer.depth_capture import DepthWorker, DepthRejected

    entered = Event()

    def reject(item):
        entered.set()
        raise DepthRejected("capability", "not negotiated")

    worker = DepthWorker(reject)
    assert worker.submit(None)
    assert entered.wait(1)
    worker.close()
    status = worker.status()
    assert status["rejected_capability"] == 1
    assert status.get("rejected_frame", 0) == 0
    assert status["rolling"]["count"] == 1
    assert status["rolling"]["wall_ms_p95"] >= 0
