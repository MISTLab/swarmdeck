"""Bounded ground-camera observations. No ROS dependency; replayable on the Orin.

One observation per lidar keyframe, never blended into its lidar endpoints.
The source-qualified submap shares the graph anchor but has its own camera origin.
"""

from collections import deque
from dataclasses import dataclass
import hashlib
import math
from threading import Event, Lock, Thread
import time

import numpy as np

from autonomy.contracts import (
    Calibration,
    CalibratedCapture,
    DeskewStatus,
    RayReturnSemantics,
    validate_se3,
)


@dataclass(frozen=True)
class DepthConfig:
    stride: int = 8
    min_m: float = 0.15
    range_m: float = 3.5
    resolution_m: float = 0.1
    max_pose_age_s: float = 0.1
    hz: float = 2.0

    def __post_init__(self):
        if type(self.stride) is not int or not 1 <= self.stride <= 64:
            raise ValueError("depth stride must be an integer in [1, 64]")
        values = (
            self.min_m,
            self.range_m,
            self.resolution_m,
            self.max_pose_age_s,
            self.hz,
        )
        if not all(math.isfinite(x) and x > 0 for x in values):
            raise ValueError("depth parameters must be finite and positive")
        if self.hz > 2.0:
            raise ValueError("depth processing is capped at 2 Hz")
        if self.min_m >= self.range_m or self.max_pose_age_s > 0.1:
            raise ValueError("invalid depth range or pose age (maximum 0.1 s)")


def depth_enabled(requested, platform):
    # Unknown platforms fail closed; changing a drone's enable flag cannot add depth.
    return bool(requested) and platform in {
        "bunker",
        "scout_mini",
        "spot",
        "botman",
        "aslan",
    }


def fleet_supports_depth(capabilities, expected_runs):
    """All replication consumers must advertise this contract in their current run."""
    if (
        not isinstance(capabilities, dict)
        or capabilities.get("depth_observation_contract") != 1
    ):
        return False
    peers = capabilities.get("peers")
    return isinstance(peers, dict) and all(
        peers.get(robot) == {"run_id": run, "contract": 1}
        for robot, run in expected_runs.items()
    )


def consumers_support_depth(status, run_id, server_contract):
    """Only an actual native build of this run plus a capable server can opt in.

    Missing fields from old workers/servers fail closed; an enable flag alone
    cannot inject unknown source identities into an older consumer.
    """
    return (
        isinstance(status, dict)
        and status.get("version") == 1
        and status.get("depth_observation_contract") == 1
        and status.get("run_id") == run_id
        and status.get("error") == ""
        and server_contract == 1
    )


@dataclass(frozen=True)
class DepthObservation:
    points: np.ndarray  # keyframe/base coordinates
    origin: np.ndarray
    stamp_ns: int
    camera_pose: np.ndarray
    intrinsics: tuple[float, ...] = ()


def project_depth(depth_m, intrinsics, stamp_ns, lookup_pose, config):
    """Lookup exactly the image stamp, then retain actual (not centroid) returns.

    Range is Euclidean distance from the camera, not optical-axis Z. Invalid,
    too near and too far pixels produce neither endpoints nor clearing rays.
    lookup_pose returns (T_keyframe_optical, transform_stamp_ns).
    """
    depth = np.asarray(depth_m)
    k = np.asarray(intrinsics, dtype=float)
    if depth.ndim != 2 or depth.size > 1920 * 1080 or stamp_ns <= 0:
        raise ValueError("invalid depth image or stamp")
    if (
        k.shape != (3, 3)
        or not np.isfinite(k).all()
        or k[0, 0] <= 0
        or k[1, 1] <= 0
        or k[0, 1] != 0
        or k[1, 0] != 0
    ):
        raise ValueError("invalid rectified camera intrinsics")
    pose, pose_stamp = lookup_pose(stamp_ns)
    pose = np.asarray(validate_se3(pose))
    if abs(pose_stamp - stamp_ns) > int(config.max_pose_age_s * 1e9):
        raise ValueError("stale depth pose")
    v, u = np.mgrid[
        0 : depth.shape[0] : config.stride, 0 : depth.shape[1] : config.stride
    ]
    z = depth[:: config.stride, :: config.stride]
    valid = np.isfinite(z) & (z > config.min_m) & (z <= config.range_m)
    z, u, v = z[valid], u[valid], v[valid]
    points = np.column_stack(
        ((u - k[0, 2]) * z / k[0, 0], (v - k[1, 2]) * z / k[1, 1], z)
    )
    points = points[np.linalg.norm(points, axis=1) <= config.range_m]
    points = points @ pose[:3, :3].T + pose[:3, 3]
    # A centroid could invent an unmeasured ray through an occluder. Keep one
    # original endpoint per map voxel; never manufacture a no-return ray.
    if len(points):
        _, indices = np.unique(
            np.floor(points / config.resolution_m).astype(np.int64),
            axis=0,
            return_index=True,
        )
        points = points[np.sort(indices)]
    return DepthObservation(
        points, pose[:3, 3].copy(), stamp_ns, pose, tuple(k.ravel())
    )


def store_observation(mapper, keyframe, local_pose, observation, sensor_frame):
    commit = prepare_observation(
        mapper, keyframe, local_pose, observation, sensor_frame
    )
    if commit is None:
        return False
    commit()
    return True


def prepare_observation(
    mapper, keyframe, local_pose, observation, sensor_frame, *, capture_stamp_ns=None
):
    """Write immutable capture/chunks; commit makes geometry visible on its owner.

    The anchor's acquisition stamp orders native incremental evidence, while
    depth_timestamp_ns preserves the actual image/TF stamp (within 100 ms).
    """
    if not len(observation.points):
        return None
    capture_stamp_ns = (
        observation.stamp_ns if capture_stamp_ns is None else capture_stamp_ns
    )
    mount = observation.camera_pose
    version = (
        "depth:"
        + hashlib.sha256(
            mount.astype("<f8").tobytes()
            + np.asarray(observation.intrinsics, dtype="<f8").tobytes()
            + sensor_frame.encode("utf-8")
        ).hexdigest()[:24]
    )
    calibration = Calibration(
        version,
        sensor_frame,
        "x-right/y-down/z-forward",
        observation.intrinsics,
        "none",
        (),
        mount,
    )
    capture = CalibratedCapture(
        keyframe,
        capture_stamp_ns,
        capture_stamp_ns,
        sensor_frame,
        version,
        local_pose,
        None,
        DeskewStatus.NOT_REQUIRED,
        depth_timestamp_ns=observation.stamp_ns,
        ray_return_semantics=RayReturnSemantics.FIRST_RETURN,
    )
    points_camera = (observation.points - observation.origin) @ mount[:3, :3]
    return mapper.prepare_capture(capture, calibration, points_camera, source="depth")


class DepthRejected(ValueError):
    def __init__(self, reason, message):
        super().__init__(message)
        self.reason = reason


class DepthWorker:
    """Single in-flight task, no backlog, nonblocking submit, explicit drops.

    The callback owns decode/TF/projection/persistence. No image copies or heavy
    work happen on the submitting (lidar sensor executor) thread.
    """

    def __init__(self, process, hz=2.0):
        self.process = process
        self.period = 1.0 / hz
        self.lock = Lock()
        self.wake = Event()
        self.closed = False
        self.busy = False
        self.item = None
        self.last_at = -math.inf
        self.counters = dict(
            submitted=0,
            processed=0,
            dropped_busy=0,
            dropped_rate=0,
            rejected=0,
            cpu_ms=0.0,
            wall_ms=0.0,
            last_error="",
        )
        self.samples = deque(maxlen=128)
        self.thread = Thread(target=self._run, name="depth-capture", daemon=True)
        self.thread.start()

    def submit(self, item):
        with self.lock:
            if self.closed or self.busy:
                self.counters["dropped_busy"] += 1
                return False
            now = time.monotonic()
            if now - self.last_at < self.period:
                self.counters["dropped_rate"] += 1
                return False
            self.busy, self.item, self.last_at = True, item, now
            self.counters["submitted"] += 1
            self.wake.set()
            return True

    def _run(self):
        while True:
            self.wake.wait()
            with self.lock:
                self.wake.clear()
                if self.closed:
                    return
                item = self.item
                self.item = None
            cpu, wall = time.thread_time(), time.perf_counter()
            try:
                self.process(item)
                self.counters["processed"] += 1
            except Exception as exc:
                self.counters["rejected"] += 1
                reason = "rejected_" + (
                    exc.reason if isinstance(exc, DepthRejected) else "frame"
                )
                self.counters[reason] = self.counters.get(reason, 0) + 1
                self.counters["last_error"] = f"{type(exc).__name__}: {exc}"[:300]
            finally:
                with self.lock:
                    self.counters["cpu_ms"] = (time.thread_time() - cpu) * 1000
                    self.counters["wall_ms"] = (time.perf_counter() - wall) * 1000
                    self.samples.append(
                        (self.counters["cpu_ms"], self.counters["wall_ms"])
                    )
                    self.busy = False

    def status(self):
        with self.lock:
            result = dict(self.counters)
            samples = np.asarray(self.samples)
        if len(samples):
            result["rolling"] = {
                "count": len(samples),
                "window": 128,
                "cpu_ms_mean": float(samples[:, 0].mean()),
                "cpu_ms_p95": float(np.percentile(samples[:, 0], 95)),
                "wall_ms_mean": float(samples[:, 1].mean()),
                "wall_ms_p95": float(np.percentile(samples[:, 1], 95)),
            }
        return result

    def close(self):
        with self.lock:
            self.closed = True
            self.wake.set()
        self.thread.join()
