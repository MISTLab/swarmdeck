#!/usr/bin/env python3
"""Offline depth CPU and native planner-product benchmark; no ROS or networking.

NPZ contract (allow_pickle=False): depth_m HxW float metres; K 3x3 rectified;
T_keyframe_optical 4x4 capture-time TF; stamp_ns and pose_stamp_ns int64 scalars;
lidar_points Nx3 keyframe coordinates. Optional label scalar unicode string.
Use --make-synthetic to create an explicitly synthetic hangar-like floor fixture.
"""

import argparse
import json
from pathlib import Path
import platform
import struct
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "swarmdeck_ros/src/swarmdeck_peer")]
from swarmdeck_peer.depth_capture import (
    DepthConfig,
    DepthWorker,
    project_depth,
    store_observation,
)
from autonomy.contracts import (
    IDENTITY_SE3,
    Calibration,
    CalibratedCapture,
    ComponentRevision,
    DeskewStatus,
    GraphSolution,
    KeyframeId,
    RayReturnSemantics,
    component_id_for_anchor,
)
from autonomy.map_epochs import claim_map_epoch, robot_run_id, write_peer_epochs
from autonomy.mapping import CorrectionAwareMapper, SubmapStore

MISSION = "12345678-1234-5678-9234-567812345678"


def synthetic(path):
    h, w = 480, 640
    k = np.array([[320.0, 0, 319.5], [0, 320.0, 239.5], [0, 0, 1.0]])
    a = np.deg2rad(30)
    mount = np.array(
        [
            [0, -np.sin(a), np.cos(a), 0],
            [-1, 0, 0, 0],
            [0, -np.cos(a), -np.sin(a), 0.65],
            [0, 0, 0, 1],
        ]
    )
    v = np.arange(h)[:, None]
    denominator = np.sin(a) + np.cos(a) * (v - k[1, 2]) / k[1, 1]
    with np.errstate(divide="ignore", invalid="ignore"):
        depth = (
            np.broadcast_to(
                np.where(denominator > 0, 0.65 / denominator, np.nan), (h, w)
            )
            .astype(np.float32)
            .copy()
        )
    # Missing stereo returns remain holes, never infinite clearing rays.
    depth[::17, ::19] = 0
    angles = np.linspace(-np.pi, np.pi, 360, endpoint=False)
    lidar = np.array(
        [[r * np.cos(t), r * np.sin(t), 0] for r in (2.0, 2.5, 3.0) for t in angles]
    )
    np.savez_compressed(
        path,
        depth_m=depth,
        K=k,
        T_keyframe_optical=mount,
        stamp_ns=np.int64(1_000_000_000),
        pose_stamp_ns=np.int64(1_000_000_000),
        lidar_points=lidar,
        label="SYNTHETIC hangar-like flat floor, not a sim recording",
    )


def stats(samples):
    return {
        "median_ms": float(np.median(samples)),
        "p95_ms": float(np.percentile(samples, 95)),
        "mean_ms": float(np.mean(samples)),
    }


def read_grid(path):
    raw = path.read_bytes()
    length = struct.unpack_from("<I", raw, 8)[0]
    metadata = json.loads(raw[12 : 12 + length])
    offset = 12 + length
    occupied = np.frombuffer(
        raw, dtype="<i8", count=metadata["occupied_count"] * 3, offset=offset
    ).reshape(-1, 3)
    offset += 24 * (metadata["occupied_count"] + metadata["free_count"])
    surfaces = np.frombuffer(
        raw,
        dtype=[("x", "<i8"), ("y", "<i8"), ("z", "<f8")],
        count=metadata["surface_count"],
        offset=offset,
    )
    return metadata, occupied, surfaces


def load_frame(path):
    with np.load(path, allow_pickle=False) as data:
        frame = {key: data[key] for key in data.files}
    frame.setdefault("lidar_origin", np.array([0, 0, 0.65]))
    frame.setdefault("floor_z", 0.0)
    frame.setdefault("T_odom_keyframe", np.eye(4))
    frame.setdefault("label", "recorded NPZ (operator supplied)")
    return frame


def project_frame(frame, config):
    return project_depth(
        frame["depth_m"],
        frame["K"],
        int(frame["stamp_ns"]),
        lambda stamp: (frame["T_keyframe_optical"], int(frame["pose_stamp_ns"])),
        config,
    )


def submit_backpressure():
    from threading import Event

    release, started = Event(), Event()

    def busy(_):
        started.set()
        release.wait(5)

    worker = DepthWorker(busy, hz=2)
    samples = []
    try:
        assert worker.submit(None) and started.wait(1)
        for _ in range(1000):
            begin = time.perf_counter()
            assert not worker.submit(None)
            samples.append((time.perf_counter() - begin) * 1000)
    finally:
        release.set()
        worker.close()
    return dict(
        submit_wall=stats(samples), dropped_busy=worker.counters["dropped_busy"]
    )


def benchmark(fixture, output, repeat, importer, keyframes):
    frames = [
        load_frame(path)
        for path in (sorted(fixture.glob("*.npz")) if fixture.is_dir() else [fixture])
    ]
    if not frames:
        raise ValueError("no replay frames")
    if fixture.is_dir():
        keyframes = len(frames)
    floor_z = float(frames[0]["floor_z"])
    config = DepthConfig()
    observations = [project_frame(f, config) for f in frames]
    for _ in range(10):
        project_frame(frames[0], config)
    cpu, wall, per_frame = [], [], [[] for _ in frames]
    for i in range(repeat):
        c, t = time.thread_time(), time.perf_counter()
        project_frame(frames[i % len(frames)], config)
        cpu.append((time.thread_time() - c) * 1000)
        wall.append((time.perf_counter() - t) * 1000)
        per_frame[i % len(frames)].append(cpu[-1])
    diagnostics = []
    for frame, obs, timings in zip(frames, observations, per_frame):
        from dataclasses import replace

        raw = project_frame(frame, replace(config, resolution_m=1e-6))
        diagnostics.append(
            dict(
                stamp_ns=int(frame["stamp_ns"]),
                sampled_pixels=int(
                    frame["depth_m"][:: config.stride, :: config.stride].size
                ),
                valid_in_range_returns=len(raw.points),
                retained_points=len(obs.points),
                floor_returns=int(
                    np.count_nonzero(
                        np.abs(raw.points[:, 2] - float(frame["floor_z"])) <= 0.05
                    )
                ),
                cpu=stats(timings) if timings else None,
            )
        )
    yaw = np.unwrap(
        [
            np.arctan2(f["T_odom_keyframe"][1, 0], f["T_odom_keyframe"][0, 0])
            for f in frames
        ]
    )
    result = dict(
        label=str(frames[0]["label"]),
        machine=platform.machine(),
        processor=platform.processor(),
        frame_shape=list(frames[0]["depth_m"].shape),
        floor_z=floor_z,
        stride=config.stride,
        resolution_m=config.resolution_m,
        retained_depth_points=[len(obs.points) for obs in observations],
        lidar_points=[len(f["lidar_points"]) for f in frames],
        repeat=repeat,
        keyframes=keyframes,
        depth_cpu=stats(cpu),
        depth_wall=stats(wall),
        frame_diagnostics=diagnostics,
        busy_worker_callback=submit_backpressure(),
        yaw_span_deg=float(np.ptp(yaw) * 180 / np.pi),
        elapsed_capture_s=(int(frames[-1]["stamp_ns"]) - int(frames[0]["stamp_ns"]))
        / 1e9,
    )
    if importer:
        from swarmdeck_peer.mola_worker import MolaWorker

        for enabled in (False, True):
            mode = "on" if enabled else "off"
            maps = output / mode
            peer = maps / MISSION / "robot_0"
            epoch = claim_map_epoch(maps, MISSION, "robot_0")
            write_peer_epochs(peer, MISSION, {"robot_0": epoch})
            mapper = CorrectionAwareMapper(SubmapStore(peer / "geometry"))
            poses, store_ms, store_cpu_ms = {}, [], []
            for seq in range(keyframes):
                key = KeyframeId(
                    "robot_0", robot_run_id(MISSION, "robot_0", epoch), seq
                )
                frame = frames[seq % len(frames)]
                observation = observations[seq % len(frames)]
                stamp = int(frame["stamp_ns"])
                lidar, lidar_origin = frame["lidar_points"], frame["lidar_origin"]
                local_pose = (
                    np.linalg.inv(frames[0]["T_odom_keyframe"])
                    @ frame["T_odom_keyframe"]
                )
                poses[key] = local_pose
                lidar_mount = np.eye(4)
                lidar_mount[:3, 3] = lidar_origin
                calibration = Calibration(
                    f"lidar-{seq}",
                    "lidar",
                    "x-forward/y-left/z-up",
                    (),
                    "none",
                    (),
                    lidar_mount,
                )
                capture = CalibratedCapture(
                    key,
                    stamp,
                    stamp,
                    "lidar",
                    f"lidar-{seq}",
                    local_pose,
                    None,
                    DeskewStatus.NOT_REQUIRED,
                    ray_return_semantics=RayReturnSemantics.FIRST_RETURN,
                )
                mapper.add_capture(capture, calibration, lidar - lidar_origin)
                if enabled:
                    t, c = time.perf_counter(), time.thread_time()
                    store_observation(mapper, key, local_pose, observation, "camera")
                    store_ms.append((time.perf_counter() - t) * 1000)
                    store_cpu_ms.append((time.thread_time() - c) * 1000)
            anchor = next(iter(poses))
            graph_ms = []
            for revision in range(1, 6):
                t = time.perf_counter()
                mapper.apply_solution(
                    GraphSolution(
                        ComponentRevision(component_id_for_anchor(anchor), 0, revision),
                        anchor,
                        tuple(poses),
                        poses,
                    )
                )
                graph_ms.append((time.perf_counter() - t) * 1000)
            source = {
                **mapper.snapshot_dict(),
                "mission_id": MISSION,
                "robot_id": "robot_0",
                "robot_map_epoch": epoch,
                "run_id": anchor.session_id,
                "robot_map_epochs": {"robot_0": epoch},
                "participant_robot_ids": ["robot_0"],
            }
            (peer / "snapshot.json").write_text(json.dumps(source))
            build_ms = []
            # Fresh process for each measured build: startup/import/carving/publish
            # included, never a misleading duplicate/no-op runtime call.
            for _ in range(5):
                # Remove publication metadata, not source geometry, to force a
                # genuine cold product build instead of disk-artifact reuse.
                import shutil

                shutil.rmtree(peer / "planning", ignore_errors=True)
                worker = MolaWorker(
                    maps, mission_id=MISSION, importer=importer, planner_only=True
                )
                t = time.perf_counter()
                try:
                    errors = worker.run_once()
                    if any(errors.values()):
                        raise RuntimeError(str(errors))
                    build_ms.append((time.perf_counter() - t) * 1000)
                finally:
                    worker.close()
            product = peer / "planning/mola"
            grids = list((product / "components").glob("*.sdpg"))
            if not grids:
                raise RuntimeError("native worker did not publish a planning grid")
            grid = max(grids, key=lambda p: p.stat().st_mtime_ns)
            metadata, occupied, surfaces = read_grid(grid)
            # Coverage is occupied floor *surface* cells, not free air overhead.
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
                if abs(s["z"] - floor_z) <= 0.05
            }
            published = json.loads((product / "source.json").read_text())
            tags = [
                s["submap_id"].get("source", "lidar")
                for m in published["manifests"]
                for s in m["submaps"]
            ]
            assert tags.count("depth") == (
                sum(
                    bool(len(observations[i % len(frames)].points))
                    for i in range(keyframes)
                )
                if enabled
                else 0
            )
            result[mode] = dict(
                build_wall=stats(build_ms),
                sdpg_bytes=grid.stat().st_size,
                geometry_chunk_bytes=sum(
                    p.stat().st_size for p in mapper.store.chunks_dir.iterdir()
                ),
                snapshot_json_bytes=(peer / "snapshot.json").stat().st_size,
                occupied=len(occupied),
                free=metadata["free_count"],
                surfaces=len(surfaces),
                floor_known_cells=len(floor & eligible),
                floor_total_cells=len(eligible),
                floor_coverage=len(floor & eligible) / len(eligible),
                source_counts={s: tags.count(s) for s in set(tags)},
                product=str(product),
                depth_persist_wall=stats(store_ms) if enabled else None,
                depth_persist_cpu=stats(store_cpu_ms) if enabled else None,
                graph_apply_wall=stats(graph_ms),
            )
            mapper.store.close()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", type=Path)
    parser.add_argument("--make-synthetic", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=200)
    parser.add_argument("--keyframes", type=int, default=1)
    parser.add_argument("--importer", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.make_synthetic:
        synthetic(args.fixture)
    result = benchmark(
        args.fixture, args.output, args.repeat, args.importer, args.keyframes
    )
    (args.output / "measurements.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
