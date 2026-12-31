#!/usr/bin/env python3
"""Offline ROS/TF depth publication replay; starts only its own loopback HTTP server.

Use the NPZ contract from depth_capture_bench.py. ROS Jazzy Python packages are
required, but no ROS node, simulator or robot is started. --baseline-dir loads
saved r0 mapping/depth modules to measure the old path with the same inputs.
"""

import argparse
from collections import defaultdict
from http.server import BaseHTTPRequestHandler, HTTPServer
import importlib.util
import json
from pathlib import Path
import sys
from threading import RLock, Thread
import time
from types import SimpleNamespace as NS

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "swarmdeck_ros/src/swarmdeck_peer")]


def load_baseline(directory):
    for name, filename in (
        ("autonomy.mapping", "mapping.py"),
        ("swarmdeck_peer.depth_capture", "depth_capture.py"),
        ("swarmdeck_peer.depth_capture_ros", "depth_capture_ros.py"),
    ):
        spec = importlib.util.spec_from_file_location(name, directory / filename)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)


class MeasuredLock:
    """Measure outer critical-section holds, not acquisition waits."""

    def __init__(self):
        self.lock = RLock()
        self.depth = 0
        self.samples = []

    def __enter__(self):
        self.lock.acquire()
        if not self.depth:
            self.start = time.perf_counter()
        self.depth += 1
        return self

    def __exit__(self, *args):
        self.depth -= 1
        if not self.depth:
            self.samples.append((time.perf_counter() - self.start) * 1000)
        self.lock.release()


def timed(samples, name, action):
    start, cpu = time.perf_counter(), time.thread_time()
    result = action()
    samples[name].append((time.perf_counter() - start) * 1000)
    samples[name + "_cpu"].append((time.thread_time() - cpu) * 1000)
    return result


def transform(matrix, parent, child, stamp):
    from geometry_msgs.msg import TransformStamped

    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    t, q = msg.transform.translation, msg.transform.rotation
    t.x, t.y, t.z = (float(x) for x in matrix[:3, 3])
    r = matrix[:3, :3]
    # Symmetric quaternion extraction also handles rotations at 180 degrees.
    k = np.array(
        [
            [
                r[0, 0] - r[1, 1] - r[2, 2],
                r[1, 0] + r[0, 1],
                r[2, 0] + r[0, 2],
                r[2, 1] - r[1, 2],
            ],
            [
                r[1, 0] + r[0, 1],
                r[1, 1] - r[0, 0] - r[2, 2],
                r[2, 1] + r[1, 2],
                r[0, 2] - r[2, 0],
            ],
            [
                r[2, 0] + r[0, 2],
                r[2, 1] + r[1, 2],
                r[2, 2] - r[0, 0] - r[1, 1],
                r[1, 0] - r[0, 1],
            ],
            [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)],
        ]
    )
    _, vectors = np.linalg.eigh(k)
    q.x, q.y, q.z, q.w = vectors[:, -1].tolist()
    return msg


def check_tf_gap():
    """Exercise the live guard against real tf2's interpolation across a gap."""
    from rclpy.time import Time
    from tf2_ros import Buffer
    from tf2_msgs.msg import TFMessage
    from swarmdeck_peer.depth_capture import DepthConfig
    from swarmdeck_peer.depth_capture_ros import BridgeDepthCapture

    buffer = Buffer()
    capture = BridgeDepthCapture.__new__(BridgeDepthCapture)
    capture.bridge = NS(base="base", odom_frame="odom")
    capture.state_lock, capture.odom_stamps = RLock(), []
    capture.config = DepthConfig()
    for stamp in (1_000_000_000, 2_000_000_000):
        msg = transform(np.eye(4), "odom", "base", stamp)
        buffer.set_transform(msg, "gap-test")
        capture._tf_samples(TFMessage(transforms=[msg]))
    result = buffer.lookup_transform("odom", "base", Time(nanoseconds=1_500_000_000))
    assert capture._stamp(result) == 1_500_000_000
    try:
        capture._check_odometry(1_500_000_000)
    except ValueError as exc:
        assert "odometry gap" in str(exc)
    else:
        raise AssertionError(
            "live depth accepted tf2 interpolation across a 1-second gap"
        )
    return "passed: actual tf2 returned requested stamp across 1s gap; raw-sample guard rejected"


def benchmark(args):
    if args.baseline_dir:
        load_baseline(args.baseline_dir)
    from rclpy.duration import Duration
    from tf2_ros import Buffer
    from autonomy.mapping import CorrectionAwareMapper, SubmapStore
    from autonomy.cslam import CslamMapper
    from autonomy.capture_providers import (
        CaptureProvenance,
        CaptureGeometry,
        CAPTURE_PROVIDER_SPECS,
    )
    from autonomy.map_epochs import claim_map_epoch, write_peer_epochs
    from swarmdeck_peer import depth_capture_ros
    from swarmdeck_peer.mola_worker import MolaWorker
    from tools.depth_capture_bench import load_frame, read_grid, stats, MISSION

    # Only these two bridge helpers are needed by the thin ROS adapter. Avoid
    # importing/starting the frontend node and its optimizer message packages.
    sys.modules["swarmdeck_peer.cslam_bridge"] = NS(
        transform_pose=lambda t: NS(position=t.translation, orientation=t.rotation),
        planning_product_root=lambda root: root / "planning",
    )
    depth_capture_ros.DepthWorker = lambda process, hz: NS(
        submit=lambda item: None, close=lambda: None, counters={}, status=lambda: {}
    )
    paths = (
        sorted(args.fixture.glob("*.npz")) if args.fixture.is_dir() else [args.fixture]
    )
    frames = [load_frame(path) for path in paths]
    root = args.output
    root.mkdir(parents=True, exist_ok=False)
    gap_result = None if args.baseline_dir else check_tf_gap()
    modes = {}
    for enabled in (False, True):
        name = "on" if enabled else "off"
        maps = root / name
        epoch = claim_map_epoch(maps, MISSION, "robot_0")
        peer = maps / MISSION / "robot_0"
        write_peer_epochs(peer, MISSION, {"robot_0": epoch})
        mapper = CorrectionAwareMapper(SubmapStore(peer / "geometry"))
        lock = MeasuredLock()
        mapper.store._lock = lock
        core = CslamMapper(
            mapper,
            "robot_0",
            0,
            MISSION,
            {0: "robot_0"},
            map_epoch=epoch,
            capture_provider_name="simulation",
        )
        capability = {
            "depth_observation_contract": 1,
            "peers": {"robot_0": {"run_id": core.run_id, "contract": 1}},
        }

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                self.send_response(200)
                self.end_headers()
                self.wfile.write(json.dumps(capability).encode())

            def log_message(self, *args):
                pass

        server = HTTPServer(("127.0.0.1", 0), Handler)
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        bridge = NS(
            robot="robot_0",
            root=peer,
            core=core,
            base="base",
            odom_frame="odom",
            color_frame_convention="optical",
            peer_mask=None,
            tf=Buffer(cache_time=Duration(seconds=60)),
            depth_images={},
            _shared_lock=RLock(),
            separate_depth_info=False,
            sensor_node=NS(create_subscription=lambda *args: None),
            create_guard_condition=lambda callback: NS(trigger=lambda: None),
        )
        parameters = dict(
            peer_platforms='{"robot_0":"bunker"}',
            depth_platform="unknown",
            depth_enabled=enabled,
            depth_topic="depth",
            depth_info_topic="info",
            color_info_topic="",
            server_url=f"http://127.0.0.1:{server.server_port}",
            depth_stride=8,
            depth_min_m=0.15,
            depth_range_m=3.5,
            depth_max_pose_age_s=0.1,
            depth_hz=2.0,
        )
        adapter = depth_capture_ros.BridgeDepthCapture(bridge, parameters)
        worker = (
            MolaWorker(
                maps, mission_id=MISSION, importer=args.importer, planner_only=True
            )
            if args.importer
            else None
        )
        samples = defaultdict(list)
        ray_steps, revision_count, snapshots = [], 0, []
        original_apply = core._apply

        def apply():
            nonlocal revision_count
            revision_count += 1
            return timed(samples, "apply", original_apply)

        core._apply = apply

        def published_grids():
            product = peer / "planning/mola"
            if not (product / "index.json").exists():
                return []
            index = json.loads((product / "index.json").read_text())
            return [product / item["planner"]["path"] for item in index["artifacts"]]

        def publish(kind):
            def serialize():
                envelope = core.envelope()
                snapshot = {
                    **envelope["snapshot"],
                    "mission_id": MISSION,
                    "robot_id": "robot_0",
                    "robot_map_epoch": epoch,
                    "run_id": core.run_id,
                    "robot_map_epochs": {"robot_0": epoch},
                    "participant_robot_ids": ["robot_0"],
                }
                payload = timed(samples, "snapshot_json", lambda: json.dumps(snapshot))
                (peer / "snapshot.json").write_text(payload)
                snapshots.append(len(payload))

            timed(samples, "snapshot", serialize)
            if worker:
                errors = timed(samples, "native_build", worker.run_once)
                if any(errors.values()):
                    raise RuntimeError(str(errors))
                elapsed = samples["native_build"][-1]
                samples["native_" + kind].append(elapsed)
                if ray_steps:
                    samples["native_incremental"].append(elapsed)
                grids = published_grids()
                metadata, _, _ = read_grid(grids[0])
                ray_steps.append(metadata["ray_steps"])

        try:
            for seq in range(args.keyframes or len(frames)):
                frame = frames[seq % len(frames)]
                # Controlled synchronization stress: the cached image precedes
                # its lidar anchor by 50 ms. Old native ordering re-carves here.
                stamp = int(frame["stamp_ns"]) + (seq // len(frames)) * 100_000_000_000
                anchor_stamp = stamp + 50_000_000
                pose = (
                    np.linalg.inv(frames[0]["T_odom_keyframe"])
                    @ frame["T_odom_keyframe"]
                )
                spec = CAPTURE_PROVIDER_SPECS["simulation"]
                provenance = CaptureProvenance(
                    core.key(seq),
                    CaptureGeometry.RAW_RAY_CAPTURE,
                    anchor_stamp,
                    anchor_stamp,
                    anchor_stamp,
                    spec.clock,
                    core.run_id,
                    True,
                    source_contract=spec.raw_source_contract,
                )
                mount = np.eye(4)
                mount[:3, 3] = frame["lidar_origin"]
                timed(
                    samples,
                    "lidar_capture",
                    lambda: (
                        core.capture if args.baseline_dir else adapter.capture_keyframe
                    )(
                        seq,
                        anchor_stamp,
                        pose,
                        frame["lidar_points"],
                        T_base_sensor=mount,
                        provenance=provenance,
                    ),
                )
                publish("lidar")
                if not enabled:
                    continue
                # In a no-native run supply the same real status file read by
                # production. With native, run_once has already produced it.
                if not worker:
                    status = peer / "planning/mola/worker.json"
                    status.parent.mkdir(parents=True, exist_ok=True)
                    status.write_text(
                        json.dumps(
                            dict(
                                version=1,
                                error="",
                                run_id=core.run_id,
                                depth_observation_contract=1,
                            )
                        )
                    )
                h, w = frame["depth_m"].shape
                message = NS(
                    header=NS(
                        stamp=NS(sec=stamp // 10**9, nanosec=stamp % 10**9),
                        frame_id="camera",
                    ),
                    height=h,
                    width=w,
                    step=w * 4,
                    encoding="32FC1",
                    is_bigendian=False,
                    data=np.asarray(frame["depth_m"], dtype="<f4").tobytes(),
                )
                info = NS(
                    header=NS(frame_id="camera"),
                    height=h,
                    width=w,
                    d=[],
                    k=frame["K"].ravel(),
                )
                bridge.tf.set_transform(
                    transform(pose, "odom", "base", stamp), "replay"
                )
                bridge.tf.set_transform_static(
                    transform(frame["T_keyframe_optical"], "base", "camera", stamp),
                    "replay",
                )
                bridge.depth_images = {stamp: message}
                bridge.color_info = info
                if args.baseline_dir:
                    adapter.anchor = (core.key(seq), pose)
                else:
                    adapter.record_odometry_stamp(stamp)
                    adapter.set_anchor(core.key(seq), pose, anchor_stamp)
                item = (message, info, adapter.anchor)
                refresh = seq % 5 == 0
                if refresh:
                    adapter.checked_server_at = -float("inf")
                lock.samples.clear()
                timed(
                    samples,
                    "depth_full_refresh" if refresh else "depth_full_cached",
                    lambda: adapter._process(item),
                )
                samples["worker_lock_max"].append(max(lock.samples, default=0))
                samples["worker_lock_sum"].append(sum(lock.samples))
                lock.samples.clear()
                if args.baseline_dir or args.stationary_flush:
                    timed(samples, "depth_executor_commit", adapter._publish_revision)
                    samples["executor_lock_max"].append(max(lock.samples, default=0))
                    publish("depth")
            if enabled and not args.baseline_dir and not args.stationary_flush:
                timed(samples, "depth_executor_commit", adapter._publish_revision)
                publish("depth")
            grid_files = published_grids()
            floor_known, floor_total, source_tags = None, None, []
            if grid_files:
                metadata, occupied, surfaces = read_grid(grid_files[0])
                resolution = metadata["resolution_m"]
                eligible = {
                    (x, y)
                    for x in range(-10, 10)
                    for y in range(-10, 10)
                    if 0.3
                    <= np.hypot((x + 0.5) * resolution, (y + 0.5) * resolution)
                    <= 1.8
                }
                floor = {
                    (int(s["x"]), int(s["y"]))
                    for s in surfaces
                    if abs(s["z"] - float(frames[0]["floor_z"])) <= 0.05
                }
                floor_known, floor_total = len(floor & eligible), len(eligible)
                published = json.loads((peer / "planning/mola/source.json").read_text())
                source_tags = [
                    s["submap_id"].get("source", "lidar")
                    for m in published["manifests"]
                    for s in m["submaps"]
                ]
                assert source_tags.count("depth") == (
                    args.keyframes or len(frames) if enabled else 0
                )
            modes[name] = {
                "floor_known_cells": floor_known,
                "floor_total_cells": floor_total,
                "published_sources": {
                    tag: source_tags.count(tag) for tag in set(source_tags)
                },
                "timings": {key: stats(value) for key, value in samples.items()},
                "revision_count": revision_count,
                "snapshot_count": len(snapshots),
                "snapshot_bytes_final": snapshots[-1],
                "native_ray_steps": ray_steps,
                "sdpg_bytes": sum(path.stat().st_size for path in grid_files),
                "depth_count": sum(
                    bool(s.submap_id.source) for s in mapper.store.active_submaps()
                ),
            }
        finally:
            adapter.close()
            if worker:
                worker.close()
            mapper.store.close()
            server.shutdown()
            thread.join()
            server.server_close()
    result = {
        "tf_gap_check": gap_result,
        "baseline": bool(args.baseline_dir),
        "frames": len(frames),
        "keyframes": args.keyframes or len(frames),
        "modes": modes,
        "schedule": (
            "snapshot tick before next keyframe"
            if args.stationary_flush
            else "next keyframe before snapshot tick (coalescing opportunity)"
        ),
        "limits": "Offline real tf2 buffer and local HTTP refresh; no DDS, ROS executor scheduling, peer-mask or hardware contention. Controlled image is 50 ms before anchor.",
    }
    (root / "measurements.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--baseline-dir", type=Path)
    parser.add_argument("--importer", type=Path)
    parser.add_argument("--keyframes", type=int)
    parser.add_argument("--stationary-flush", action="store_true")
    benchmark(parser.parse_args())
