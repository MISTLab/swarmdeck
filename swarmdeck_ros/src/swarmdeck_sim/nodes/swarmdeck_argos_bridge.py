#!/usr/bin/env python3
"""ROS 2 side of the ARGoS bridge.

Binds the Unix socket that `argos/loop_functions/swarmdeck_bridge_loop_functions.cpp`
dials, turns each observation into ROS messages, and sends back the commands
collected from `cmd_vel` and the reset services. The wire format is documented
at the top of that file; this module and it must be changed together, which is
what the magic is for (`SDB4`/`SDCM2` — the mesh trailer was added after
`SDB3`; see the loop function).

    ros2 run swarmdeck_sim swarmdeck_argos_bridge.py --socket /run/swarmdeck/argos.sock

Three things here are load-bearing and easy to get wrong.

**Frame names.** They are the static sensor frames used by the ARGoS
experiment: `<ns>/base_link/lidar`, `<ns>/base_link/imu`, and
`<ns>/base_link/camera`. Inventing `<ns>/lidar_link` instead does not fail:
the messages publish, the peer mapper subscribes, and every scan is
silently dropped by the TF message filter, which reports only that its queue is
full.

**This node owns `odom -> base_link`.** On the Gazebo backend an EKF fused
wheel odometry with the gyro and published it. Here the pose arrives already
fused, from Ultra-Fusion, so there is no filter and this is the only publisher.
Adding a second one gives a TF tree that flickers between two estimates, which
is worse than either.

**A stale cmd_vel expires.** The ARGoS controller latches whatever velocity it
was last given, and this bridge sends the newest `cmd_vel` it has on every
exchange, so without a deadman a robot whose publisher stops keeps driving on
its last command indefinitely. That is not hypothetical: exploration yields
`cmd_vel` to Nav2 per robot and deliberately says nothing while it does, and a
finished goal or a crashed node leaves the same silence. Measured before the
timeout existed: one `cmd_vel` of 0.25 m/s, no further publication, and the
robot was still doing 0.25 m/s forty seconds later with its mode reading
`idle`. The hardware adapters carry the same protection as `drive_timeout_s`.

**Odometry is not ground truth.** `/<ns>/odom` carries the estimator's drifting
pose and `/<ns>/ground_truth` carries the simulator's, on separate topics, and
nothing but evaluation tooling should read the second. An earlier version of
this file assigned the ground-truth pose into the odometry message, which made
`swarmdeck-slam`'s whole job trivial and its results meaningless.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import socket
import struct
import sys
import threading
import time
import uuid
from pathlib import Path
from typing import NamedTuple, Optional

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from adapters.exploration_telemetry import emit_event

try:
    import rclpy
    from geometry_msgs.msg import (
        Point,
        PointStamped,
        PoseStamped,
        Quaternion,
        TransformStamped,
        Twist,
        Vector3,
    )
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import (
        QoSDurabilityPolicy,
        QoSHistoryPolicy,
        QoSProfile,
        QoSReliabilityPolicy,
    )
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import (
        CameraInfo,
        Image,
        Imu,
        LaserScan,
        PointCloud2,
        PointField,
    )
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
    from tf2_msgs.msg import TFMessage
except ImportError:
    rclpy = None
    Node = object
    PointField = None

try:
    from robot_localization.srv import SetPose
except ImportError:  # pragma: no cover - only when robot_localization is absent
    SetPose = None

try:
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec
except ImportError:  # Direct source-tree execution and ament's installed layout.
    _HERE = Path(__file__).resolve()
    _SCENARIO = _HERE.parents[1] / "scenario"
    if not _SCENARIO.is_dir():
        # `ros2 run` installs the executable under lib/<package>, alongside a
        # share/<package>/scenario copy of the canonical fleet module.
        _SCENARIO = _HERE.parents[2] / "share/swarmdeck_sim/scenario"
    if str(_SCENARIO) not in sys.path:
        sys.path.insert(0, str(_SCENARIO))
    from spawn_fleet import robot_spec

# How long a cmd_vel stays valid, in SIMULATION seconds.
#
# Simulation time rather than wall clock because it is the robot's own clock,
# and because the publishers do not share a wall-clock rate: Nav2 runs on
# `use_sim_time` at roughly 20 Hz of SIM time whatever the real-time factor is,
# while explore.py runs on `time.monotonic()` and so publishes MORE often in sim
# time as the simulation slows. Nav2 is therefore the binding constraint at
# ~0.05 s, and this leaves it ten missed control cycles before intervening.
CMD_VEL_TIMEOUT_SIM_S = 0.5

OBSERVATION_MAGIC = b"SDB4"
COMMAND_MAGIC = b"SDCM2"
MAX_MESH_JSON_BYTES = 1024 * 1024

# range f32, x f32, y f32, z f32, ring u16, hit u8. Written field by field on
# the C++ side, so there is no padding and '<' formats line up exactly.
LIDAR_READING = struct.Struct("<ffffHB")
LIDAR_DTYPE = np.dtype(
    [
        ("range", "<f4"),
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("ring", "<u2"),
        ("hit", "u1"),
    ]
)

if PointField is not None:
    LIDAR_POINT_FIELDS = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
else:
    LIDAR_POINT_FIELDS = []


def _stamp_of(tick: int, ticks_per_second: int):
    """The simulation time of one tick, as a ROS stamp."""
    seconds, remainder = divmod(tick, ticks_per_second or 1)
    stamp = Clock().clock
    stamp.sec = seconds
    stamp.nanosec = remainder * 1_000_000_000 // (ticks_per_second or 1)
    return stamp


def _base_pose_from_origin(
    origin_pose: tuple[float, ...], base_height: float
) -> tuple[float, ...]:
    pose = list(origin_pose)
    qw, qx, qy, qz = (float(value) for value in pose[3:7])
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("odometry quaternion is not finite")
    qw, qx, qy, qz = (value / norm for value in (qw, qx, qy, qz))
    pose[3:7] = [qw, qx, qy, qz]
    r02 = 2.0 * (qx * qz + qy * qw)
    r12 = 2.0 * (qy * qz - qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    pose[0] += r02 * base_height
    pose[1] += r12 * base_height
    pose[2] += r22 * base_height
    # CCI odometry's linear velocity is body-frame. Move it to the base
    # origin as well, so odom.twist remains a coherent base_link measurement.
    pose[7] += pose[11] * base_height
    pose[8] -= pose[10] * base_height
    return tuple(pose)


def yaw_of_wxyz(qw: float, qx: float, qy: float, qz: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def odom_target_to_world(
    target: tuple[float, float, float, float],
    est_pose: tuple[float, ...],
    gt_pose: tuple[float, ...],
    base_height: float,
) -> tuple[float, float, float, float]:
    """A base_link target in the drone's drifting odometry frame, in the world.

    EGO-Planner and the adapter plan in `<robot>/odom`, which drifts from the
    world. The target is kept where the drone sees it: its offset from the
    odometry pose is applied to the true pose, rotated by the yaw drift. The
    result is the origin anchor (base_height under base_link) the ARGoS flight
    system steers.
    """
    est_yaw = yaw_of_wxyz(*est_pose[3:7])
    gt_yaw = yaw_of_wxyz(*gt_pose[3:7])
    drift = gt_yaw - est_yaw
    dx, dy = target[0] - est_pose[0], target[1] - est_pose[1]
    cos_d, sin_d = math.cos(drift), math.sin(drift)
    x = gt_pose[0] + cos_d * dx - sin_d * dy
    y = gt_pose[1] + sin_d * dx + cos_d * dy
    z = gt_pose[2] + (target[2] - est_pose[2]) - base_height
    return x, y, z, target[3] + drift


def odom_frame_hits(
    raw: bytes, nav_pose, lidar_x: float, lidar_z: float, min_range: float
) -> tuple[np.ndarray, np.ndarray]:
    """The scan's returns and the lidar origin in the odometry frame.

    EGO-Planner's rolling map takes an odom-frame cloud with its sensor origin
    (for ray casting free space). Returns nearer than `min_range` are the
    drone's own body and are dropped.
    """
    arr = np.frombuffer(raw, dtype=LIDAR_DTYPE)
    keep = (arr["hit"] != 0) & (arr["range"] >= min_range)
    local = np.column_stack(
        [arr["x"][keep] + lidar_x, arr["y"][keep], arr["z"][keep] + lidar_z]
    ).astype(np.float64)
    qw, qx, qy, qz = (float(v) for v in nav_pose[3:7])
    rotation = np.array(
        [
            [
                1 - 2 * (qy * qy + qz * qz),
                2 * (qx * qy - qz * qw),
                2 * (qx * qz + qy * qw),
            ],
            [
                2 * (qx * qy + qz * qw),
                1 - 2 * (qx * qx + qz * qz),
                2 * (qy * qz - qx * qw),
            ],
            [
                2 * (qx * qz - qy * qw),
                2 * (qy * qz + qx * qw),
                1 - 2 * (qx * qx + qy * qy),
            ],
        ]
    )
    translation = np.array(nav_pose[:3], dtype=np.float64)
    points = (local @ rotation.T + translation).astype(np.float32)
    origin = rotation @ np.array([lidar_x, 0.0, lidar_z]) + translation
    return points, origin


SCAN_BEAMS = 360
SCAN_ANGLE_MIN = -3.14159
SCAN_ANGLE_MAX = 3.14159
SCAN_ANGLE_INC = 0.0174533
INV_ANGLE_INC = 1.0 / SCAN_ANGLE_INC
SCAN_RANGE_MIN = 0.45
SCAN_TIME = 0.1

PROX_MAX_HEIGHT = 1.80
PROX_HEIGHT_EPSILON = 1e-6
PROX_GROUND_FILTER_CAP = 0.15
# A drop a ground platform drives down whatever it can climb: descent is
# gravity and contact, and no platform's climb limit bounds it from below.
CLIFF_MIN_DROP = 0.15
# Cliff input for Nav2 (diag-nav: robot_2 drove off a 5 m ledge, because the
# navigation proximity projection discarded every return below the support
# plane). A return deeper than max(cliff_min_drop, r * tan(max_slope)) below
# it marks an obstacle where its ray crosses that plane; the slope term keeps
# a down-ramp up to max_slope drivable. Only rays steeper than max_slope can
# ever qualify, and os1_32's steepest ring is 22.5 deg, so this must stay
# below that: 18 deg clears the 16-18 deg SubT ramps. The session config sets
# it fleet-wide as fleet.cliff_max_slope_deg. MGG plans descents up to its own
# max_inclination (30 deg), so Nav2 can now block a route down 18-30 deg.
CLIFF_MAX_SLOPE_DEG = 18.0
# Rise input for Nav2, the cliff rule's mirror (diag-live1 Q5: a Scout drove
# one side up a 0.25 m bank to 26 deg of roll, a Bunker a corner up a wall's
# base cove). The body-plane band above hid the first 0.15 m of both, and it
# rolled with the robot as a track climbed, so the rest of the bank kept
# looking flat. A return under the band, within RISE_REACH of the footprint,
# whose gravity-aligned height above the nearest footprint edge's contact
# exceeds max(RISE_MIN_HEIGHT, d * tan(max_slope)), with d its horizontal
# distance from that edge, is an obstacle too. Measured from the edge rather
# than from base_link, a robot standing on or across a 16 deg ramp sees the
# ramp rise at 16 deg, under the line, however it is tilted. The rule only
# adds obstacles: seen from level ground, the band still marks an up-ramp
# where it rises 0.15 m, until the robot pitches onto it.
RISE_MIN_HEIGHT = 0.05
RISE_REACH = 1.0


def _cliff_max_slope_deg(value) -> float:
    """The configured cliff slope, or the default when absent or unusable.

    An unusable value must not fall through to the loader's catch-all, which
    would drop every robot's platform geometry.
    """
    try:
        slope = float(value)
    except (TypeError, ValueError):
        return CLIFF_MAX_SLOPE_DEG
    return slope if 0.0 < slope < 90.0 else CLIFF_MAX_SLOPE_DEG


def proximity_spec(
    platform: str, cliff_max_slope_deg: float = CLIFF_MAX_SLOPE_DEG
) -> dict[str, float]:
    """Canonical mount geometry used to flatten lidar hits for Nav2.

    The ground-return filter is the fleet's established 0.15 m proximity
    slice for every ground platform, whatever it can climb: it is what keeps
    an up-ramp seen from level ground clear until the robot pitches onto it.
    Low risers a platform cannot climb are the rise rule's (RISE_MIN_HEIGHT).
    """
    spec = robot_spec(platform)
    aerial = spec.flight is not None
    return {
        "lidar_x": spec.lidar_x,
        "lidar_z": spec.lidar_z,
        "base_height": spec.base_height,
        "prox_min_height": (0.0 if aerial else PROX_GROUND_FILTER_CAP)
        + PROX_HEIGHT_EPSILON,
        "prox_range_max": spec.prox_range_max,
        "cliff_min_drop": (
            0.0 if aerial else max(spec.max_step_height, CLIFF_MIN_DROP)
        ),
        "cliff_max_slope": math.radians(cliff_max_slope_deg),
        "footprint_half_length": spec.length / 2.0,
        "footprint_half_width": spec.width / 2.0,
        "aerial": aerial,
        "lidar_min_range": spec.lidar_min_range,
    }


def project_laserscan_slice(
    hit_pts: np.ndarray,
    range_max: float = 30.0,
) -> np.ndarray:
    """Derive a 2D planar slice in the sensor frame for SLAM Toolbox.

    Selects the horizontal ring band [-0.05, 0.05] m in sensor frame.
    """
    ranges = np.full(SCAN_BEAMS, np.inf, dtype=np.float32)
    if hit_pts.size == 0:
        return ranges

    hz = hit_pts["z"]
    slice_mask = (hz >= -0.05) & (hz <= 0.05)
    if not np.any(slice_mask):
        return ranges

    sx = hit_pts["x"][slice_mask]
    sy = hit_pts["y"][slice_mask]
    sr = np.hypot(sx, sy)
    valid = (sr >= SCAN_RANGE_MIN) & (sr <= range_max)
    if not np.any(valid):
        return ranges

    sr = sr[valid]
    stheta = np.arctan2(sy[valid], sx[valid])
    sbins = np.clip(
        np.floor((stheta - SCAN_ANGLE_MIN) * INV_ANGLE_INC).astype(np.int32),
        0,
        SCAN_BEAMS - 1,
    )
    np.minimum.at(ranges, sbins, sr)
    return ranges


def project_laserscan_proximity(
    hit_pts: np.ndarray,
    lidar_x: float,
    lidar_z: float,
    base_height: float,
    *,
    prox_min_height: float,
    prox_range_max: float = 8.0,
) -> np.ndarray:
    """Derive a 2.5D obstacle projection in base_link frame for Nav2 costmaps.

    Filters only the platform's conservatively capped ground-return band, then
    projects higher obstacles through 1.80 m.  Traversability above that band
    still requires terrain and clearance evidence from the planner.
    """
    ranges = np.full(SCAN_BEAMS, np.inf, dtype=np.float32)
    if hit_pts.size == 0:
        return ranges

    hx = hit_pts["x"]
    hy = hit_pts["y"]
    hz = hit_pts["z"]

    px = hx + lidar_x
    py = hy
    pz_floor = hz + lidar_z + base_height

    prox_mask = (pz_floor >= prox_min_height) & (
        pz_floor <= PROX_MAX_HEIGHT + PROX_HEIGHT_EPSILON
    )
    if not np.any(prox_mask):
        return ranges

    px = px[prox_mask]
    py = py[prox_mask]
    pr = np.hypot(px, py)
    valid = (pr >= SCAN_RANGE_MIN) & (pr <= prox_range_max)
    if not np.any(valid):
        return ranges

    pr = pr[valid]
    ptheta = np.arctan2(py[valid], px[valid])
    pbins = np.clip(
        np.floor((ptheta - SCAN_ANGLE_MIN) * INV_ANGLE_INC).astype(np.int32),
        0,
        SCAN_BEAMS - 1,
    )
    np.minimum.at(ranges, pbins, pr)
    return ranges


def _unit_quaternion(pose: tuple[float, ...]) -> tuple[float, float, float, float]:
    """The pose's (w, x, y, z) orientation, normalized."""
    qw, qx, qy, qz = (float(value) for value in pose[3:7])
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("odometry quaternion is not finite")
    return tuple(value / norm for value in (qw, qx, qy, qz))


def _flatten_to_navigation(
    hit_pts: np.ndarray,
    lidar_x: float,
    lidar_z: float,
    pose: tuple[float, ...],
) -> tuple[np.ndarray, np.ndarray]:
    """Return hit points in a flattened, robot-centred odom frame.

    Nav2's costmap is 2-D.  Its observation height filter runs after TF has
    transformed a scan into odom, so feeding it the physical base/lidar frame
    makes a ramp's absolute altitude look like a sensor-height failure.  The
    dedicated navigation frames retain the capture-time XY geometry while
    intentionally discarding Z after applying the full odometry rotation.
    """
    px = hit_pts["x"] + lidar_x
    py = hit_pts["y"]
    pz = hit_pts["z"] + lidar_z
    qw, qx, qy, qz = _unit_quaternion(pose)
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r02 = 2.0 * (qx * qz + qy * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qx * qw)
    rel_x = r00 * px + r01 * py + r02 * pz
    rel_y = r10 * px + r11 * py + r12 * pz
    yaw = math.atan2(r10, r00)
    c, s = math.cos(yaw), math.sin(yaw)
    nav_x = c * rel_x + s * rel_y
    nav_y = -s * rel_x + c * rel_y
    return np.asarray(nav_x), np.asarray(nav_y)


def _ranges_from_xy(x: np.ndarray, y: np.ndarray, range_max: float) -> np.ndarray:
    ranges = np.full(SCAN_BEAMS, np.inf, dtype=np.float32)
    if x.size == 0:
        return ranges
    distance = np.hypot(x, y)
    valid = (distance >= SCAN_RANGE_MIN) & (distance <= range_max)
    if not np.any(valid):
        return ranges
    distance = distance[valid]
    theta = np.arctan2(y[valid], x[valid])
    bins = np.clip(
        np.floor((theta - SCAN_ANGLE_MIN) * INV_ANGLE_INC).astype(np.int32),
        0,
        SCAN_BEAMS - 1,
    )
    np.minimum.at(ranges, bins, distance)
    return ranges


def project_laserscan_navigation(
    hit_pts: np.ndarray,
    lidar_x: float,
    lidar_z: float,
    pose: tuple[float, ...],
    *,
    range_max: float = 30.0,
) -> np.ndarray:
    """Flatten the horizontal mapping slice after the full capture-time pose."""
    if hit_pts.size == 0:
        return np.full(SCAN_BEAMS, np.inf, dtype=np.float32)
    slice_mask = (hit_pts["z"] >= -0.05) & (hit_pts["z"] <= 0.05)
    if not np.any(slice_mask):
        return np.full(SCAN_BEAMS, np.inf, dtype=np.float32)
    x, y = _flatten_to_navigation(hit_pts[slice_mask], lidar_x, lidar_z, pose)
    return _ranges_from_xy(x, y, range_max)


def project_laserscan_proximity_navigation(
    hit_pts: np.ndarray,
    lidar_x: float,
    lidar_z: float,
    base_height: float,
    pose: tuple[float, ...],
    *,
    prox_min_height: float,
    prox_range_max: float = 8.0,
    cliff_min_drop: float | None = None,
    cliff_max_slope: float | None = None,
    footprint_half_extents: tuple[float, float] | None = None,
) -> np.ndarray:
    """Flatten the safety projection while retaining its support-relative gate.

    With ``cliff_min_drop`` and ``cliff_max_slope`` (radians) given, a drop-off
    is an obstacle too: see CLIFF_MAX_SLOPE_DEG. With ``cliff_max_slope`` and
    ``footprint_half_extents`` (half length, half width) given, so is a rise
    steeper than the same slope next to the footprint: see RISE_MIN_HEIGHT.
    A scan with neither is projected exactly as without them.
    """
    if hit_pts.size == 0:
        return np.full(SCAN_BEAMS, np.inf, dtype=np.float32)
    pz_floor = hit_pts["z"] + lidar_z + base_height
    mask = (pz_floor >= prox_min_height) & (
        pz_floor <= PROX_MAX_HEIGHT + PROX_HEIGHT_EPSILON
    )
    if cliff_max_slope is not None and footprint_half_extents is not None:
        mask |= _rise_mask(
            hit_pts,
            pz_floor,
            prox_min_height,
            lidar_x,
            pose,
            footprint_half_extents,
            cliff_max_slope,
        )
    points = hit_pts[mask]
    if cliff_min_drop is not None and cliff_max_slope is not None:
        crossings = _cliff_crossings(
            hit_pts,
            pz_floor,
            lidar_x,
            lidar_z + base_height,
            cliff_min_drop,
            cliff_max_slope,
        )
        if crossings.size:
            points = np.concatenate([points, crossings])
    if points.size == 0:
        return np.full(SCAN_BEAMS, np.inf, dtype=np.float32)
    x, y = _flatten_to_navigation(points, lidar_x, lidar_z, pose)
    return _ranges_from_xy(x, y, prox_range_max)


def _rise_mask(
    hit_pts: np.ndarray,
    pz_floor: np.ndarray,
    band_floor: float,
    lidar_x: float,
    pose: tuple[float, ...],
    footprint_half_extents: tuple[float, float],
    max_slope: float,
) -> np.ndarray:
    """Returns under the body band rising more steeply than ``max_slope``.

    Only hits less than ``band_floor`` above the support plane are examined:
    the band marks everything above it. Each is taken relative to the
    nearest point of the footprint rectangle on the support plane, then
    rotated by the capture attitude: its height is the vertical component
    and ``d`` the horizontal rest.
    """
    half_length, half_width = footprint_half_extents
    qw, qx, qy, qz = _unit_quaternion(pose)
    # The world-z row of the rotation; yaw does not enter it.
    r20 = 2.0 * (qx * qz - qy * qw)
    r21 = 2.0 * (qy * qz + qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    # Skip hits too low to qualify, on their support-plane height z alone.
    # With the body tilted t from level, a hit within RISE_REACH of the edge
    # is at most (RISE_REACH + |z| sin t) / cos t from it in the body plane,
    # so its height is at most z cos t + that * sin t. Solved for z: `lowest`.
    rise = np.zeros(hit_pts.shape, dtype=bool)
    lift = (
        RISE_REACH * math.sqrt(max(1.0 - r22 * r22, 0.0)) / r22
        if r22 > 0.0
        else math.inf
    )
    if lift <= RISE_MIN_HEIGHT:
        lowest = (RISE_MIN_HEIGHT - lift) * r22
    elif r22 > math.sqrt(0.5):
        lowest = (RISE_MIN_HEIGHT - lift) * r22 / (2.0 * r22 * r22 - 1.0)
    else:
        lowest = -math.inf
    lowest -= PROX_HEIGHT_EPSILON
    candidates = (pz_floor > lowest) & (pz_floor < band_floor)
    if not candidates.any():
        return rise
    pz = pz_floor[candidates]
    px = hit_pts["x"][candidates] + lidar_x
    py = hit_pts["y"][candidates]
    dx = px - np.clip(px, -half_length, half_length)
    dy = py - np.clip(py, -half_width, half_width)
    height = r20 * dx + r21 * dy + r22 * pz
    # d squared; height > d tan(max_slope) is compared squared, as height > 0.
    run_sq = dx * dx + dy * dy + pz * pz - height * height
    rise[candidates] = (
        (run_sq <= RISE_REACH * RISE_REACH)
        & (height > RISE_MIN_HEIGHT)
        & (height * height > run_sq * math.tan(max_slope) ** 2)
    )
    return rise


def _cliff_crossings(
    hit_pts: np.ndarray,
    pz_floor: np.ndarray,
    lidar_x: float,
    lidar_height: float,
    min_drop: float,
    max_slope: float,
) -> np.ndarray:
    """Where rays that returned from beyond a drop-off crossed the support plane.

    ``pz_floor`` is each hit's height above the support plane and
    ``lidar_height`` the sensor's. Returned in the sensor frame, like the hits:
    the crossing lies on the same ray, scaled so its height above the plane is
    zero.
    """
    reach = np.hypot(hit_pts["x"] + lidar_x, hit_pts["y"])
    depth_limit = np.maximum(min_drop, reach * math.tan(max_slope))
    below = pz_floor < -depth_limit
    if not np.any(below):
        return hit_pts[:0]
    crossings = hit_pts[below].copy()
    scale = lidar_height / (lidar_height - pz_floor[below])
    for axis in ("x", "y", "z"):
        crossings[axis] = crossings[axis] * scale
    return crossings


def recv_exact(sock: socket.socket, count: int) -> bytes:
    if count == 0:
        return b""
    chunks, got = [], 0
    while got < count:
        chunk = sock.recv(min(1 << 20, count - got))
        if not chunk:
            raise EOFError("ARGoS closed the bridge socket")
        chunks.append(chunk)
        got += len(chunk)
    return b"".join(chunks) if len(chunks) > 1 else chunks[0]


def _read_flag(sock: socket.socket) -> bool:
    """Read one presence byte: whether the optional block after it is on the wire."""
    return bool(struct.unpack("<B", recv_exact(sock, 1))[0])


def _publish_odometry(robot: "RobotInterface", odo, odom_stamp) -> None:
    """Publish an estimator pose as odometry and its four transforms."""
    odom = Odometry()
    odom.header.stamp = odom_stamp
    odom.header.frame_id = robot.frame_odom
    odom.child_frame_id = robot.frame_base
    odom.pose.pose.position = Point(x=odo[0], y=odo[1], z=odo[2])
    odom.pose.pose.orientation = Quaternion(w=odo[3], x=odo[4], y=odo[5], z=odo[6])
    odom.twist.twist.linear = Vector3(x=odo[7], y=odo[8], z=odo[9])
    odom.twist.twist.angular = Vector3(x=odo[10], y=odo[11], z=odo[12])
    robot.pub_odom.publish(odom)

    transform = TransformStamped()
    transform.header.stamp = odom_stamp
    transform.header.frame_id = robot.frame_odom
    transform.child_frame_id = robot.frame_base
    transform.transform.translation = Vector3(x=odo[0], y=odo[1], z=odo[2])
    transform.transform.rotation = odom.pose.pose.orientation

    # These frames are intentionally planar navigation products, not aliases
    # for base_link. Apply the complete SE(3) pose to each hit before
    # flattening its endpoint; the TF below carries the matching XY pose and
    # yaw only. base_footprint is the body's level frame, the one Nav2 follows
    # paths in: from the rolled base_link, RPP read MGG's path poses, 0.325 m
    # over the base, as 6 cm sideways on an 11 degree cross slope and turned
    # the body at its full 0.6 rad/s (SubT x = 62 tube, 2026-11-23).
    qw, qx, qy, qz = (float(value) for value in odo[3:7])
    yaw = math.atan2(
        2.0 * (qx * qy + qz * qw),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )
    planar_rotation = Quaternion(
        w=math.cos(yaw / 2.0), x=0.0, y=0.0, z=math.sin(yaw / 2.0)
    )
    nav_scan_tf = TransformStamped()
    nav_scan_tf.header.stamp = odom_stamp
    nav_scan_tf.header.frame_id = robot.frame_odom
    nav_scan_tf.child_frame_id = robot.frame_nav_scan
    nav_scan_tf.transform.translation = Vector3(x=odo[0], y=odo[1], z=0.0)
    nav_scan_tf.transform.rotation = planar_rotation
    nav_prox_tf = TransformStamped()
    nav_prox_tf.header.stamp = odom_stamp
    nav_prox_tf.header.frame_id = robot.frame_odom
    nav_prox_tf.child_frame_id = robot.frame_nav_prox
    nav_prox_tf.transform.translation = Vector3(x=odo[0], y=odo[1], z=0.0)
    nav_prox_tf.transform.rotation = planar_rotation
    footprint_tf = TransformStamped()
    footprint_tf.header.stamp = odom_stamp
    footprint_tf.header.frame_id = robot.frame_odom
    footprint_tf.child_frame_id = robot.frame_footprint
    footprint_tf.transform.translation = Vector3(x=odo[0], y=odo[1], z=0.0)
    footprint_tf.transform.rotation = planar_rotation
    robot.pub_tf.publish(
        TFMessage(transforms=[transform, nav_scan_tf, nav_prox_tf, footprint_tf])
    )


def _laser_scan(stamp, frame_id: str, range_max: float, ranges) -> "LaserScan":
    """One of the four planar scans; they differ only in frame, reach and ranges."""
    scan = LaserScan()
    scan.header.stamp = stamp
    scan.header.frame_id = frame_id
    scan.angle_min = float(SCAN_ANGLE_MIN)
    scan.angle_max = float(SCAN_ANGLE_MAX)
    scan.angle_increment = float(SCAN_ANGLE_INC)
    scan.time_increment = 0.0
    scan.scan_time = float(SCAN_TIME)
    scan.range_min = float(SCAN_RANGE_MIN)
    scan.range_max = float(range_max)
    scan.ranges = ranges
    return scan


class ScanDemand(NamedTuple):
    """Which lidar products have subscribers, sampled once per frame.

    The projection and the publisher must agree: a product built for nobody
    is wasted work, and one published without being built has no data.
    """

    points: bool
    capture: bool
    scan: bool
    prox: bool
    nav_scan: bool
    nav_prox: bool

    @classmethod
    def of(cls, robot: "RobotInterface") -> "ScanDemand":
        planner = getattr(robot, "pub_planner_points", None)
        return cls(
            points=robot.pub_points.get_subscription_count() > 0
            or (planner is not None and planner.get_subscription_count() > 0),
            capture=robot.pub_capture.get_subscription_count() > 0,
            scan=robot.pub_scan.get_subscription_count() > 0,
            prox=robot.pub_prox.get_subscription_count() > 0,
            nav_scan=robot.pub_nav_scan.get_subscription_count() > 0,
            nav_prox=robot.pub_nav_prox.get_subscription_count() > 0,
        )


class ScanProducts(NamedTuple):
    """Everything one raycast projects to; None where nobody asked for it."""

    max_range: float
    hits: Optional[int]
    cloud_data: Optional[bytes]
    points_sha256: Optional[str]
    scan_ranges: Optional[list]
    prox_ranges: Optional[list]
    nav_scan_ranges: Optional[list]
    nav_prox_ranges: Optional[list]
    nav_pose_key: Optional[bytes]


def _capture_pose(
    robot: "RobotInterface",
    scan_tick: int,
    ticks_per_second: int = 100,
    *,
    max_age_s: float | None = None,
):
    """The newest estimator pose at or before the scan's capture tick."""
    nav_pose = robot.odom_pose_history.get(scan_tick)
    if nav_pose is None:
        nav_pose_tick = max(
            (tick for tick in robot.odom_pose_history if tick <= scan_tick),
            default=-1,
        )
        if max_age_s is not None and (
            ticks_per_second <= 0
            or scan_tick - nav_pose_tick > max_age_s * ticks_per_second
        ):
            return None
        nav_pose = robot.odom_pose_history.get(nav_pose_tick)
    return nav_pose


def project_scan(
    robot: "RobotInterface",
    raw: bytes,
    max_range: float,
    scan_tick: int,
    demand: ScanDemand,
    ticks_per_second: int = 100,
) -> ScanProducts:
    """Project one raw raycast into the products ``demand`` asks for.

    A parked robot's raycast repeats byte for byte, so the previous frame's
    products are reused where the rays and, for the flattened navigation
    scans, the capture-time pose are unchanged.
    """
    nav_pose = _capture_pose(robot, scan_tick, ticks_per_second)
    # The projection uses position and quaternion, not velocities. Compare
    # the seven pose components bit-for-bit: a tolerance could hide a change
    # at a scan bin/range boundary.
    nav_pose_key = struct.pack("<7d", *nav_pose[:7]) if nav_pose is not None else None
    previous = robot.last_scan_products
    if (
        raw == robot.last_scan_raw
        and previous is not None
        and previous.max_range == max_range
    ):
        products = previous
    else:
        products = ScanProducts(max_range, *(None,) * 8)
    # The raw rays determine the packed cloud and physical scans; only the
    # flattened projections depend on capture-time pose.
    if products.nav_pose_key != nav_pose_key:
        products = products._replace(
            nav_scan_ranges=None, nav_prox_ranges=None, nav_pose_key=nav_pose_key
        )

    need_hits = demand.points or demand.capture
    need_rays = (
        (need_hits and (products.cloud_data is None or products.hits is None))
        or (demand.capture and products.hits and products.points_sha256 is None)
        or (demand.scan and products.scan_ranges is None)
        or (demand.prox and products.prox_ranges is None)
        or (demand.nav_scan and products.nav_scan_ranges is None)
        or (demand.nav_prox and products.nav_prox_ranges is None)
    )
    if need_rays:
        products = _project_rays(robot, raw, products, demand, nav_pose)
    if need_hits and products.hits is None:
        products = products._replace(hits=0)
    return products


def _project_rays(
    robot: "RobotInterface",
    raw: bytes,
    products: ScanProducts,
    demand: ScanDemand,
    nav_pose,
) -> ScanProducts:
    """Build the demanded products still missing from ``products``."""
    arr = np.frombuffer(raw, dtype=LIDAR_DTYPE)
    # Returns nearer than the platform's minimum range are its own body.
    hit_mask = (arr["hit"] != 0) & (
        arr["range"] >= getattr(robot, "lidar_min_range", 0.0)
    )
    hits = int(np.count_nonzero(hit_mask))
    hit_pts = arr[hit_mask] if hits else np.empty(0, dtype=LIDAR_DTYPE)
    cloud_data, points_sha256 = products.cloud_data, products.points_sha256
    need_hits = demand.points or demand.capture
    if need_hits and cloud_data is None and hits:
        out = np.empty((hits, 4), dtype="<f4")
        out[:, 0] = hit_pts["x"]
        out[:, 1] = hit_pts["y"]
        out[:, 2] = hit_pts["z"]
        out[:, 3] = hit_pts["ring"]
        cloud_data = out.tobytes()
        points_sha256 = (
            hashlib.sha256(
                np.ascontiguousarray(out[:, :3], dtype="<f4").tobytes()
            ).hexdigest()
            if demand.capture
            else None
        )
    elif demand.capture and hits and points_sha256 is None:
        xyz = np.empty((hits, 3), dtype="<f4")
        xyz[:, 0], xyz[:, 1], xyz[:, 2] = hit_pts["x"], hit_pts["y"], hit_pts["z"]
        points_sha256 = hashlib.sha256(xyz.tobytes()).hexdigest()
    products = products._replace(
        hits=hits, cloud_data=cloud_data, points_sha256=points_sha256
    )
    max_range = float(products.max_range)
    if demand.scan and products.scan_ranges is None:
        products = products._replace(
            scan_ranges=project_laserscan_slice(hit_pts, range_max=max_range).tolist()
        )
    if demand.prox and products.prox_ranges is None:
        products = products._replace(
            prox_ranges=project_laserscan_proximity(
                hit_pts,
                robot.lidar_x,
                robot.lidar_z,
                robot.base_height,
                prox_min_height=robot.prox_min_height,
                prox_range_max=robot.prox_range_max,
            ).tolist()
        )
    if nav_pose is None:
        return products
    if demand.nav_scan and products.nav_scan_ranges is None:
        products = products._replace(
            nav_scan_ranges=project_laserscan_navigation(
                hit_pts, robot.lidar_x, robot.lidar_z, nav_pose, range_max=max_range
            ).tolist()
        )
    if demand.nav_prox and products.nav_prox_ranges is None:
        products = products._replace(
            nav_prox_ranges=project_laserscan_proximity_navigation(
                hit_pts,
                robot.lidar_x,
                robot.lidar_z,
                robot.base_height,
                nav_pose,
                prox_min_height=robot.prox_min_height,
                prox_range_max=robot.prox_range_max,
                cliff_min_drop=robot.cliff_min_drop,
                cliff_max_slope=robot.cliff_max_slope,
                footprint_half_extents=robot.footprint_half_extents,
            ).tolist()
        )
    return products


class RobotInterface:
    """Publishers, subscribers and pending commands for one simulated robot."""

    def __init__(self, node: Node, robot_id: str):
        self.node = node
        self.id = robot_id
        self.cmd_vel = (0.0, 0.0)
        # Bumped on arrival and compared at send time, which is how the send
        # path learns a command is NEW without needing the simulation clock in
        # a ROS callback thread that does not have it.
        self.cmd_seq = 0
        self._seen_seq = 0
        self._cmd_at_sim: float | None = None
        self._expired = False
        # The tick of the last lidar frame actually published, so a frame the
        # exchange carries twice is published once. See the lidar block.
        self.last_scan_tick = -1
        self.last_camera_tick = -1
        self.last_odom_tick = -1
        self.camera_diag_last_at = time.monotonic()
        self.camera_diag_frames = 0
        self.camera_diag_depth_payloads = 0
        self.camera_diag_depth_published = 0
        self.last_odom_pose: Optional[tuple[float, ...]] = None
        self.odom_pose_history: dict[int, tuple[float, ...]] = {}
        # A parked robot's raycast repeats byte for byte. The projections of
        # the previous readings are kept so an identical frame only costs a
        # comparison and the messages, which consumers still expect per tick.
        self.last_scan_raw: Optional[bytes] = None
        self.last_scan_products: Optional[ScanProducts] = None
        self.pending_teleport: Optional[tuple] = None

        # RELIABLE for everything this node publishes, sensor streams included.
        #
        # A publisher's reliability has to be at least what a subscriber asks
        # for, and this stack's consumers ask for both kinds: explore.py takes
        # `scan` BEST_EFFORT but `odom` RELIABLE, adapter_sim takes `odom`
        # RELIABLE, and pointcloud_to_laserscan takes `cloud_in` RELIABLE.
        # RELIABLE satisfies all of them; BEST_EFFORT satisfies only the
        # BEST_EFFORT ones, and the rest silently receive NOTHING.
        #
        # This is what ros_gz_bridge offered on the Gazebo backend, which is why
        # the same consumers worked there. Publishing sensor_data QoS here
        # instead cost two failures that both present as "the fleet does not
        # move": no `<ns>/scan` at all (pointcloud_to_laserscan never received a
        # cloud) and an explorer that never saw an odometry message. The only
        # hint is a rclpy warning about an incompatible RELIABILITY policy.
        reliable = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        # TF has to be latched-ish for late joiners the same way tf2_ros does it.
        tf_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        ns = robot_id
        spec = node.robot_specs.get(robot_id, proximity_spec("bunker"))
        self.lidar_x = float(spec["lidar_x"])
        self.lidar_z = float(spec["lidar_z"])
        self.base_height = float(spec["base_height"])
        self.prox_min_height = float(spec["prox_min_height"])
        self.prox_range_max = float(spec["prox_range_max"])
        self.cliff_min_drop = float(spec["cliff_min_drop"])
        self.cliff_max_slope = float(spec["cliff_max_slope"])
        self.footprint_half_extents = (
            float(spec["footprint_half_length"]),
            float(spec["footprint_half_width"]),
        )
        self.aerial = bool(spec.get("aerial", False))
        self.lidar_min_range = float(spec.get("lidar_min_range", 0.0))
        # The drone's latest target, in `<ns>/odom`, as (x, y, z, yaw) of
        # base_link, and whether its motors should run.
        self.flight_trace = os.environ.get("SWARMDECK_FLIGHT_TRACE") == "1"
        self.flight_target: Optional[tuple] = None
        self.flight_armed = False
        self.last_truth_pose: Optional[tuple] = None

        self.pub_points = node.create_publisher(
            PointCloud2, f"/{ns}/scan/points", reliable
        )
        self.planner_points = {}
        self.pub_planner_points = (
            node.create_publisher(PointCloud2, f"/{ns}/scan/planner_points", reliable)
            if os.environ.get("SWARMDECK_SIM_PLANNER_CLOUD") == "1"
            else None
        )
        self.pub_capture = node.create_publisher(
            String, f"/{ns}/scan/capture_provenance", reliable
        )
        # `/scan` stays in the real lidar frame for SLAM and 3-D consumers.
        # Nav2 gets a separate planar copy whose odom transform is flattened
        # below; otherwise its global-frame height filter treats a valid return
        # as out of range after a long climb or descent.
        self.pub_scan = node.create_publisher(LaserScan, f"/{ns}/scan", reliable)
        self.pub_nav_scan = node.create_publisher(
            LaserScan, f"/{ns}/nav_scan", reliable
        )
        self.pub_prox = node.create_publisher(
            LaserScan, f"/{ns}/proximity_scan", reliable
        )
        self.pub_nav_prox = node.create_publisher(
            LaserScan, f"/{ns}/nav_proximity_scan", reliable
        )
        self.pub_imu = node.create_publisher(Imu, f"/{ns}/imu", reliable)
        self.pub_odom = node.create_publisher(Odometry, f"/{ns}/odom", reliable)
        self.pub_truth = node.create_publisher(
            Odometry, f"/{ns}/ground_truth", reliable
        )
        self.pub_image = node.create_publisher(Image, f"/{ns}/camera/image", reliable)
        self.pub_depth = node.create_publisher(
            Image, f"/{ns}/camera/depth_image", reliable
        )
        self.planner_depth = {}
        self.pub_planner_depth = (
            node.create_publisher(Image, f"/{ns}/camera/planner_depth", reliable)
            if os.environ.get("SWARMDECK_SIM_PLANNER_DEPTH") == "1"
            else None
        )
        self.pub_info = node.create_publisher(
            CameraInfo, f"/{ns}/camera/camera_info", reliable
        )
        # Namespaced, and remapped to `tf` by every consumer in this stack, so
        # the four robots' trees stay separate.
        self.pub_tf = node.create_publisher(TFMessage, f"/{ns}/tf", tf_qos)
        if self.aerial:
            self.pub_collision = node.create_publisher(
                Bool, f"/{ns}/flight/collision", reliable
            )
            self.pub_armed = node.create_publisher(
                Bool, f"/{ns}/flight/armed", reliable
            )
            self.pub_points_odom = node.create_publisher(
                PointCloud2, f"/{ns}/scan/points_odom", reliable
            )
            self.pub_origin_odom = node.create_publisher(
                PointStamped, f"/{ns}/scan/origin_odom", reliable
            )
            node.create_subscription(
                PoseStamped,
                f"/{ns}/flight/target_pose",
                self._on_flight_target,
                reliable,
            )
            node.create_subscription(
                Bool, f"/{ns}/flight/arm", self._on_flight_arm, reliable
            )

        node.create_subscription(Twist, f"/{ns}/cmd_vel", self._on_cmd_vel, reliable)

        if SetPose is not None:
            self.srv_set_pose = node.create_service(
                SetPose, f"/{ns}/set_pose", self._on_set_pose
            )

        self.frame_base = f"{ns}/base_link"
        self.frame_footprint = f"{ns}/base_footprint"
        self.frame_odom = f"{ns}/odom"
        self.frame_lidar = f"{ns}/base_link/lidar"
        self.frame_nav_scan = f"{ns}/nav_scan"
        self.frame_nav_prox = f"{ns}/nav_proximity_scan"
        self.frame_imu = f"{ns}/base_link/imu"
        self.frame_camera = f"{ns}/base_link/camera"
        self._warned_invalid = False

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.cmd_vel = (float(msg.linear.x), float(msg.angular.z))
        self.cmd_seq += 1

    def velocity_at(self, sim_now: float) -> tuple[float, float]:
        """The velocity to command, zeroed once the last one has gone stale."""
        if self.cmd_seq != self._seen_seq:
            self._seen_seq = self.cmd_seq
            self._cmd_at_sim = sim_now
            if self._expired:
                self._expired = False
        if self._cmd_at_sim is None:
            return (0.0, 0.0)
        if sim_now - self._cmd_at_sim <= CMD_VEL_TIMEOUT_SIM_S:
            return self.cmd_vel
        if not self._expired and self.cmd_vel != (0.0, 0.0):
            self._expired = True
            # Once per lapse, not once per tick: a robot parked with no
            # publisher would otherwise fill the log forever.
            self.node.get_logger().info(
                f"[{self.id}] no cmd_vel for {CMD_VEL_TIMEOUT_SIM_S}s of "
                f"simulation time; commanding zero"
            )
        return (0.0, 0.0)

    def _on_flight_target(self, msg) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        self.flight_target = (p.x, p.y, p.z, yaw_of_wxyz(q.w, q.x, q.y, q.z))
        if self.flight_trace:
            age_ns = time.time_ns() - (
                msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            )
            # One write: callback and socket threads can trace concurrently.
            sys.stdout.write(
                f"FLIGHT_TRACE callback {self.id} {time.monotonic_ns()} "
                f"{age_ns} {p.x}\n"
            )

    def _on_flight_arm(self, msg) -> None:
        self.flight_armed = bool(msg.data)
        if self.flight_armed and self.flight_target is None and self.last_odom_pose:
            # Armed with nowhere to go: hold where it is.
            pose = self.last_odom_pose
            self.flight_target = (*pose[:3], yaw_of_wxyz(*pose[3:7]))

    def flight_command_world(self):
        """(x, y, z, yaw, armed) for the loop function, or None to keep the last."""
        if (
            self.flight_target is None
            or self.last_odom_pose is None
            or self.last_truth_pose is None
        ):
            return None
        return (
            *odom_target_to_world(
                self.flight_target,
                self.last_odom_pose,
                self.last_truth_pose,
                self.base_height,
            ),
            self.flight_armed,
        )

    def _on_set_pose(self, request, response):
        """Teleport the robot. Simulation-only, and the reset path's only mover.

        On the Gazebo backend this was a `gz service` call on
        `/world/<name>/set_pose`; there is no such service here, so the request
        rides back to the loop function on the command channel.
        """
        p = request.pose.pose.pose.position
        o = request.pose.pose.pose.orientation
        self.pending_teleport = (p.x, p.y, p.z, o.w, o.x, o.y, o.z)
        self.node.get_logger().info(
            f"[{self.id}] teleport queued to ({p.x:.2f}, {p.y:.2f})"
        )
        return response


class ArgosBridge(Node):
    @staticmethod
    def _load_robot_specs(config_path: str | None) -> dict[str, dict]:
        specs: dict[str, dict] = {}
        if config_path and os.path.exists(config_path):
            try:
                import yaml

                with open(config_path, "r", encoding="utf-8") as f:
                    cfg = yaml.safe_load(f) or {}
                fleet = cfg.get("fleet") or {}
                default_type = fleet.get("robot_type", "bunker")
                overrides = fleet.get("robot_types") or {}
                count = int(fleet.get("robot_count", 4))
                prefix = fleet.get("robot_prefix", "robot_")
                slope = _cliff_max_slope_deg(fleet.get("cliff_max_slope_deg"))
                for i in range(count):
                    rid = f"{prefix}{i}"
                    ptype = overrides.get(rid, default_type)
                    specs[rid] = proximity_spec(ptype, slope)
            except Exception:
                pass
        return specs

    def __init__(self, socket_path: str, config_path: str | None = None):
        super().__init__("swarmdeck_argos_bridge")
        self.socket_path = socket_path
        self.robot_specs = self._load_robot_specs(config_path)
        self.robots: dict[str, RobotInterface] = {}
        self.running = True
        self.world_reset_pending = False
        self.capture_producer_id = uuid.uuid4().hex
        self.sensor_epoch = 0

        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_mesh = self.create_publisher(
            String,
            "/swarmdeck/mesh_connectivity",
            QoSProfile(
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.VOLATILE,
            ),
        )
        self.create_service(Trigger, "/swarmdeck_sim/reset_world", self._on_reset_world)

        parent = os.path.dirname(socket_path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        if os.path.exists(socket_path):
            os.unlink(socket_path)
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.server.bind(socket_path)
        self.server.listen(1)
        self.get_logger().info(f"listening for ARGoS on {socket_path}")

        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    # -- services ----------------------------------------------------------

    def _on_reset_world(self, request, response):
        self.world_reset_pending = True
        response.success = True
        response.message = "world reset queued"
        self.get_logger().info("world reset queued")
        return response

    # -- socket ------------------------------------------------------------

    def _serve(self) -> None:
        while self.running:
            try:
                client, _ = self.server.accept()
            except OSError:
                if not self.running:
                    return
                time.sleep(0.5)
                continue
            self.get_logger().info("ARGoS connected")
            try:
                self._handle(client)
            except EOFError:
                self.get_logger().info("ARGoS disconnected")
            except Exception as exc:  # noqa: BLE001 - report and re-listen
                self.get_logger().error(f"bridge error: {exc}")
            finally:
                try:
                    client.close()
                except OSError:
                    pass

    def _robot(self, robot_id: str) -> RobotInterface:
        if robot_id not in self.robots:
            self.robots[robot_id] = RobotInterface(self, robot_id)
            self.get_logger().info(f"registered topics for '{robot_id}'")
        return self.robots[robot_id]

    def _handle(self, sock: socket.socket) -> None:
        previous_tick = None
        while self.running:
            magic, tick, ticks_per_second, count = struct.unpack(
                "<4sIII", recv_exact(sock, 16)
            )
            if magic != OBSERVATION_MAGIC:
                raise RuntimeError(
                    f"observation magic {magic!r} is not {OBSERVATION_MAGIC!r}: "
                    f"the ARGoS loop function and this bridge are different "
                    f"protocol versions"
                )

            if ticks_per_second == 0:
                raise ValueError("observation ticks_per_second must be positive")

            # A reconnect or clock rewind starts a new sensor epoch.
            if previous_tick is None or tick < previous_tick:
                self.sensor_epoch += 1
                for robot in self.robots.values():
                    robot.last_scan_tick = -1
                    robot.last_camera_tick = -1
                    robot.planner_depth = {}
                    robot.planner_points = {}
                    robot.last_odom_tick = -1
                    robot.last_odom_pose = None
                    robot.odom_pose_history.clear()
            previous_tick = tick
            seconds = tick / float(ticks_per_second or 1)
            stamp = _stamp_of(tick, ticks_per_second)
            clock_msg = Clock()
            clock_msg.clock = stamp
            self.pub_clock.publish(clock_msg)

            ids = []
            for _ in range(count):
                ids.append(
                    self._read_robot(sock, stamp, ticks_per_second, seconds, tick)
                )
            mesh = self._read_mesh(sock, tick, ticks_per_second)
            nodes = {r["source"] for r in mesh["routes"]}
            if (
                len(set(ids)) != len(ids)
                or "base_station" in ids
                or nodes != set(ids) | {"base_station"}
            ):
                raise ValueError("mesh nodes do not match observation robots")
            msg = String()
            msg.data = json.dumps(mesh, separators=(",", ":"), allow_nan=False)
            self.pub_mesh.publish(msg)
            self._send_commands(sock, tick, ids, seconds)

    def _read_mesh(self, sock, tick: int, ticks_per_second: int) -> dict:
        """Read one bounded SDB4 trailer; invalid snapshots never reach ROS.

        Epoch and time come from the socket fence, never from JSON supplied by
        the simulator. There is deliberately no last-good route cache.
        """
        mesh_tick, length = struct.unpack("<II", recv_exact(sock, 8))
        if not 0 < length <= MAX_MESH_JSON_BYTES:
            raise ValueError("mesh JSON length must be 1..1048576 bytes")
        if ticks_per_second <= 0 or not 0 <= tick - mesh_tick <= ticks_per_second:
            raise ValueError("mesh tick is future or stale")

        def finite_float(value):
            number = float(value)
            if not math.isfinite(number):
                raise ValueError("mesh JSON contains a nonfinite number")
            return number

        mesh = json.loads(
            recv_exact(sock, length).decode("utf-8"),
            parse_float=finite_float,
            parse_constant=finite_float,
        )
        if (
            not isinstance(mesh, dict)
            or type(mesh.get("version")) is not int
            or mesh["version"] != 1
        ):
            raise ValueError("unsupported mesh version")
        range_m = mesh.get("range_m")
        if type(range_m) not in (int, float) or not 0 < range_m < float("inf"):
            raise ValueError("mesh range_m must be finite and positive")
        if (
            type(mesh.get("unlimited")) is not bool
            or type(mesh.get("cap_bandwidth")) is not bool
            or (not mesh["cap_bandwidth"] and not mesh["unlimited"])
            or mesh.get("base_station") != "base_station"
        ):
            raise ValueError("invalid mesh configuration")
        routes = mesh.get("routes")
        if not isinstance(routes, list) or not routes:
            raise ValueError("mesh routes must contain every ordered pair")
        pairs = set()
        nodes = set()
        for route in routes:
            if not isinstance(route, dict) or not {
                "source",
                "destination",
                "reachable",
                "hops",
                "rate_mbps",
            }.issubset(route):
                raise ValueError("invalid mesh route")
            source, destination = route.get("source"), route.get("destination")
            if (
                not isinstance(source, str)
                or not source
                or not isinstance(destination, str)
                or not destination
            ):
                raise ValueError("invalid mesh node ID")
            pair = (source, destination)
            if pair in pairs:
                raise ValueError("duplicate mesh route")
            pairs.add(pair)
            nodes.update(pair)
            reachable, hops, rate = (
                route.get("reachable"),
                route.get("hops"),
                route.get("rate_mbps"),
            )
            if (
                type(reachable) is not bool
                or type(rate) not in (int, float)
                or not 0 <= rate <= 300
            ):
                raise ValueError("invalid mesh reachability or rate")
            if reachable:
                if type(hops) is not int or hops < 0 or rate <= 0:
                    raise ValueError("invalid reachable mesh route")
                if (source == destination and (hops != 0 or rate != 300)) or (
                    source != destination and hops == 0
                ):
                    raise ValueError("invalid mesh hop count")
            elif source == destination or hops is not None or rate != 0:
                raise ValueError("invalid disconnected mesh route")
        if "base_station" not in nodes or len(pairs) != len(nodes) ** 2:
            raise ValueError("mesh routes must contain every ordered pair")
        if any(r["reachable"] and r["hops"] >= len(nodes) for r in routes):
            raise ValueError("mesh hop count exceeds node count")
        return {
            "version": 1,
            "epoch": self.sensor_epoch,
            "tick": mesh_tick,
            "sim_s": mesh_tick / float(ticks_per_second),
            "range_m": range_m,
            "unlimited": mesh["unlimited"],
            "cap_bandwidth": mesh["cap_bandwidth"],
            "base_station": "base_station",
            "routes": routes,
        }

    def _warn_scan_tick(self, scan_tick: int, tick: int) -> None:
        """Say once that the lidar tick is unusable and the exchange one is in use."""
        if getattr(self, "_warned_scan_tick", False):
            return
        self._warned_scan_tick = True
        self.get_logger().warn(
            f"lidar scan_tick {scan_tick} is not a plausible age against exchange "
            f"tick {tick}; stamping scans at the exchange instead. Scans taken "
            f"mid-turn will be posed at the wrong yaw. Check that the ARGoS loop "
            f"function and this bridge are the same protocol version."
        )

    def _read_robot(self, sock, stamp, ticks_per_second, seconds=0.0, tick=0) -> str:
        """Decode one robot's observation block and publish what it carries.

        The blocks are read in wire order, and each reader drains its whole
        payload whether or not anything is published, so the next field (and
        the next robot) stays aligned on the socket.
        """
        robot_id = recv_exact(sock, struct.unpack("<B", recv_exact(sock, 1))[0]).decode(
            "utf-8"
        )
        robot = self._robot(robot_id)
        self._flush_planner_inputs(robot, tick, ticks_per_second)
        self._read_ground_truth(sock, robot, stamp)
        if _read_flag(sock):
            self._read_odometry(sock, robot, robot_id, tick, ticks_per_second)
        if _read_flag(sock):
            # Wheel encoders (2 velocities, 2 distances). Nothing reads them:
            # the estimator takes encoders through its own ARGoS channel. The
            # loop function still sends them, so drain them for framing until
            # the wire format drops the block.
            recv_exact(sock, 4 * 8)
        if _read_flag(sock):
            self._read_imu(sock, robot, stamp)
        if _read_flag(sock):
            self._read_lidar(sock, robot, stamp, ticks_per_second, tick)
        if _read_flag(sock):
            self._read_camera(sock, robot, ticks_per_second, tick)
        if _read_flag(sock):
            self._read_flight(sock, robot, seconds)
        return robot_id

    def _read_ground_truth(self, sock, robot: RobotInterface, stamp) -> None:
        gt = struct.unpack("<13d", recv_exact(sock, 13 * 8))
        gt_pose = _base_pose_from_origin(tuple(gt), robot.base_height)
        robot.last_truth_pose = gt_pose
        truth = Odometry()
        truth.header.stamp = stamp
        truth.header.frame_id = "world"
        truth.child_frame_id = robot.frame_base
        truth.pose.pose.position = Point(x=gt_pose[0], y=gt_pose[1], z=gt_pose[2])
        truth.pose.pose.orientation = Quaternion(
            w=gt_pose[3], x=gt_pose[4], y=gt_pose[5], z=gt_pose[6]
        )
        truth.twist.twist.linear = Vector3(x=gt_pose[7], y=gt_pose[8], z=gt_pose[9])
        truth.twist.twist.angular = Vector3(x=gt_pose[10], y=gt_pose[11], z=gt_pose[12])
        robot.pub_truth.publish(truth)

    def _read_odometry(
        self, sock, robot: RobotInterface, robot_id: str, tick, ticks_per_second
    ) -> None:
        valid = struct.unpack("<B", recv_exact(sock, 1))[0]
        odo = struct.unpack("<13d", recv_exact(sock, 13 * 8))
        (odom_tick,) = struct.unpack("<I", recv_exact(sock, 4))
        # Repeating an old estimate at a new time fabricates motion history.
        if valid and robot.last_odom_tick < odom_tick <= tick:
            odo = _base_pose_from_origin(odo, robot.base_height)
            robot.last_odom_tick = odom_tick
            robot.last_odom_pose = tuple(odo)
            robot.odom_pose_history[odom_tick] = robot.last_odom_pose
            for old_tick in tuple(robot.odom_pose_history):
                if old_tick < odom_tick - 200:
                    del robot.odom_pose_history[old_tick]
            _publish_odometry(robot, odo, _stamp_of(odom_tick, ticks_per_second))
        elif not valid and not robot._warned_invalid:
            robot._warned_invalid = True
            # Not an error: an external estimator needs motion and a few
            # seconds of sensor data before it has a pose at all. Publishing
            # a placeholder would put the robot at the origin of its own map.
            self.get_logger().info(
                f"[{robot_id}] estimator has no pose yet; withholding "
                f"/{robot_id}/odom and odom->base_link until it converges"
            )

    def _read_imu(self, sock, robot: RobotInterface, stamp) -> None:
        imu_data = struct.unpack("<6d", recv_exact(sock, 6 * 8))
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = robot.frame_imu
        imu.angular_velocity = Vector3(x=imu_data[0], y=imu_data[1], z=imu_data[2])
        imu.linear_acceleration = Vector3(x=imu_data[3], y=imu_data[4], z=imu_data[5])
        # No orientation estimate: this is a 6-DOF IMU, and -1 in the first
        # covariance element is how sensor_msgs/Imu says so. Filling it from
        # ground truth would hand a localizer the answer.
        imu.orientation_covariance[0] = -1.0
        robot.pub_imu.publish(imu)

    def _read_flight(self, sock, robot: RobotInterface, seconds: float) -> None:
        colliding, armed = struct.unpack("<BB", recv_exact(sock, 2))
        if colliding and not getattr(robot, "_event_colliding", False):
            emit_event(
                "safety",
                robot.id,
                {"type": "collision", "cause": "unknown"},
                seconds,
            )
        robot._event_colliding = bool(colliding)
        robot.pub_collision.publish(Bool(data=bool(colliding)))
        robot.pub_armed.publish(Bool(data=bool(armed)))

    def _read_lidar(
        self, sock, robot: RobotInterface, stamp, ticks_per_second: int, tick: int
    ) -> None:
        scan_tick, _rings, _azimuths, max_range, readings = struct.unpack(
            "<IIIfI", recv_exact(sock, 20)
        )
        # Rendering and socket exchange run on separate schedules. Use
        # capture time for every projection so TF lookup does not rotate
        # old geometry using the robot's current heading.
        scan_age_ticks = tick - scan_tick
        scan_tick_valid = 0 <= scan_age_ticks <= ticks_per_second
        if scan_tick_valid:
            scan_stamp = _stamp_of(scan_tick, ticks_per_second)
        else:
            scan_stamp = stamp
            self._warn_scan_tick(scan_tick, tick)
        # The payload is always drained, duplicate or not: it is framed on
        # the socket and the next field starts after it either way.
        raw = recv_exact(sock, readings * LIDAR_READING.size)
        # ARGoS's unrendered SScan starts with MaxRange=0. Publishing it
        # can make SLAM Toolbox cache an unusable laser model for this frame.
        # TF2 treats zero as "latest", losing the capture pose during
        # startup settling. Drain tick-zero scans without publishing; the
        # exchange tick must also support a nonzero fallback timestamp.
        usable_scan = (
            tick > 0
            and scan_tick > 0
            and math.isfinite(max_range)
            and max_range > SCAN_RANGE_MIN
        )
        duplicate = robot.last_scan_tick == scan_tick
        if usable_scan:
            robot.last_scan_tick = scan_tick
        # A duplicate frame is not a new observation. Publishing it would
        # hand every consumer two readings where the sensor produced one,
        # with identical stamps, which is the zero interval that defeats
        # the turn-rate gate downstream.
        if duplicate or not usable_scan:
            return
        demand = ScanDemand.of(robot)
        products = project_scan(
            robot, raw, max_range, scan_tick, demand, ticks_per_second
        )
        robot.last_scan_raw = raw
        robot.last_scan_products = products
        self._publish_scan(robot, products, demand, scan_stamp, scan_tick_valid)
        if getattr(robot, "aerial", False) and scan_tick_valid:
            self._publish_odom_cloud(
                robot, raw, scan_tick, scan_stamp, ticks_per_second
            )

    def _publish_odom_cloud(
        self, robot: RobotInterface, raw, scan_tick, stamp, ticks_per_second=100
    ) -> None:
        """The scan in the odometry frame, with its origin, for EGO-Planner."""
        if robot.pub_points_odom.get_subscription_count() == 0:
            return
        # The age limit belongs only to the aerial odom cloud. Ground
        # navigation/proximity (including cliffs) retains its preceding pose.
        nav_pose = _capture_pose(robot, scan_tick, ticks_per_second, max_age_s=0.1)
        if nav_pose is None:
            robot.odom_cloud_skipped = getattr(robot, "odom_cloud_skipped", 0) + 1
            self.get_logger().warning(
                f"{robot.frame_odom}: odom_cloud_skipped={robot.odom_cloud_skipped}; no capture pose within 0.1 s",
                throttle_duration_sec=5.0,
            )
            return
        points, origin = odom_frame_hits(
            raw, nav_pose, robot.lidar_x, robot.lidar_z, robot.lidar_min_range
        )
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = robot.frame_odom
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = LIDAR_POINT_FIELDS[:3]
        cloud.is_bigendian = False
        cloud.point_step, cloud.row_step = 12, 12 * len(points)
        cloud.is_dense = True
        cloud.data = points.tobytes()
        robot.pub_points_odom.publish(cloud)
        marker = PointStamped()
        marker.header.stamp = stamp
        marker.header.frame_id = robot.frame_odom
        marker.point = Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2]))
        robot.pub_origin_odom.publish(marker)

    def _publish_scan(
        self,
        robot: RobotInterface,
        products: "ScanProducts",
        demand: "ScanDemand",
        scan_stamp,
        scan_tick_valid: bool,
    ) -> None:
        hits = products.hits
        # 1. PointCloud2 (Fast-LIVO2 and 3D consumers)
        if demand.points and hits:
            cloud = PointCloud2()
            cloud.header.stamp = scan_stamp
            cloud.header.frame_id = robot.frame_lidar
            cloud.height = 1
            cloud.width = hits
            # `intensity` carries the laser channel index. A real unit puts
            # return strength there, which this sensor does not model; the
            # ring is what a 3D SLAM front-end actually wants from the
            # fourth field, and it costs nothing to carry.
            cloud.fields = LIDAR_POINT_FIELDS
            cloud.is_bigendian = False
            cloud.point_step = 16
            cloud.row_step = 16 * hits
            cloud.is_dense = True
            cloud.data = products.cloud_data
            robot.pub_points.publish(cloud)
            planner = getattr(robot, "pub_planner_points", None)
            if (
                scan_tick_valid
                and planner is not None
                and planner.get_subscription_count()
            ):
                self._queue_planner_input(
                    robot.planner_points, robot.last_scan_tick, cloud
                )
        if demand.capture and hits and scan_tick_valid:
            robot.pub_capture.publish(
                String(data=self._capture_provenance(robot, products, scan_stamp))
            )

        # 2. Planar LaserScan (horizontal ring slice in sensor frame)
        if demand.scan:
            robot.pub_scan.publish(
                _laser_scan(
                    scan_stamp,
                    robot.frame_lidar,
                    products.max_range,
                    products.scan_ranges,
                )
            )

        # 3. Nav2 mapping slice in the flattened capture-time frame.
        # Do not relabel the lidar message: SLAM needs its physical
        # sensor frame and full roll/pitch TF.
        if demand.nav_scan and products.nav_scan_ranges is not None:
            robot.pub_nav_scan.publish(
                _laser_scan(
                    scan_stamp,
                    robot.frame_nav_scan,
                    products.max_range,
                    products.nav_scan_ranges,
                )
            )

        # 4. Proximity 2.5D LaserScan (explorer's support-relative
        # bumper band in base_link).
        if demand.prox:
            robot.pub_prox.publish(
                _laser_scan(
                    scan_stamp,
                    robot.frame_base,
                    robot.prox_range_max,
                    products.prox_ranges,
                )
            )

        # 5. Nav2 proximity band in the same flattened frame. The
        # support-relative bridge gate remains intact, so ramps and
        # cliffs are not made traversable by flattening.
        if demand.nav_prox and products.nav_prox_ranges is not None:
            robot.pub_nav_prox.publish(
                _laser_scan(
                    scan_stamp,
                    robot.frame_nav_prox,
                    robot.prox_range_max,
                    products.nav_prox_ranges,
                )
            )

    def _capture_provenance(
        self, robot: RobotInterface, products: "ScanProducts", scan_stamp
    ) -> str:
        return json.dumps(
            {
                "schema": "swarmdeck.raw-capture.v1",
                "provider": "simulation",
                "source_contract": (
                    "argos.photorealistic_lidar.hit_endpoints.single_tick.v1"
                ),
                "geometry": "raw_ray_capture",
                "stamp_ns": scan_stamp.sec * 1_000_000_000 + scan_stamp.nanosec,
                "frame_id": robot.frame_lidar,
                "clock": "ros_sim_time",
                "first_return": True,
                "instantaneous": True,
                "single_sensor_origin": True,
                "producer_id": self.capture_producer_id,
                "sensor_epoch": self.sensor_epoch,
                "point_count": products.hits,
                "points_sha256": products.points_sha256,
            },
            sort_keys=True,
            separators=(",", ":"),
        )

    def _read_camera(
        self, sock, robot: RobotInterface, ticks_per_second: int, tick: int
    ) -> None:
        cam_tick, width, height, fov_deg = struct.unpack("<IIIf", recv_exact(sock, 16))
        rgb = recv_exact(sock, width * height * 3)
        has_depth = _read_flag(sock)
        depth_data = recv_exact(sock, width * height * 4) if has_depth else None
        # Drain the complete frame before skipping it, keeping the next
        # robot aligned on the socket. Never relabel stale RGB-D as current.
        # As for LiDAR, tick zero cannot name a capture-time TF in ROS.
        # The complete RGB-D payload has already been drained, so skipping
        # it is safe for packet framing and the next positive tick remains
        # eligible.
        if (
            cam_tick == 0
            or not robot.last_camera_tick < cam_tick <= tick
            or not width
            or not height
        ):
            return
        robot.last_camera_tick = cam_tick
        camera_stamp = _stamp_of(cam_tick, ticks_per_second)
        depth_subscribers = robot.pub_depth.get_subscription_count()
        robot.camera_diag_frames = getattr(robot, "camera_diag_frames", 0) + 1
        robot.camera_diag_depth_payloads = getattr(
            robot, "camera_diag_depth_payloads", 0
        ) + int(has_depth)
        published_depth = bool(has_depth and depth_subscribers > 0)
        robot.camera_diag_depth_published = getattr(
            robot, "camera_diag_depth_published", 0
        ) + int(published_depth)
        now = time.monotonic()
        if now - getattr(robot, "camera_diag_last_at", now) >= 30.0:
            self.get_logger().info(
                f"[{robot.id}] ARGoS RGB-D bridge, 30s sample: "
                f"frames={robot.camera_diag_frames} "
                f"depth_payloads={robot.camera_diag_depth_payloads} "
                f"depth_subscribers={depth_subscribers} "
                f"depth_published={robot.camera_diag_depth_published}"
            )
            robot.camera_diag_last_at = now
            robot.camera_diag_frames = 0
            robot.camera_diag_depth_payloads = 0
            robot.camera_diag_depth_published = 0

        if robot.pub_image.get_subscription_count() > 0:
            image = Image()
            image.header.stamp = camera_stamp
            image.header.frame_id = robot.frame_camera
            image.height, image.width = height, width
            image.encoding = "rgb8"
            image.is_bigendian = False
            image.step = width * 3
            image.data = rgb
            robot.pub_image.publish(image)

        # The sensor reports a VERTICAL field of view, so the focal length
        # comes from the height. Deriving it from the width instead scales
        # every deprojected detection by the aspect ratio, which looks like
        # a calibration error nobody made.
        if robot.pub_info.get_subscription_count() > 0:
            fov = math.radians(fov_deg if fov_deg > 0 else 60.0)
            fy = height / (2.0 * math.tan(fov / 2.0))
            fx = fy
            cx, cy = width / 2.0, height / 2.0
            info = CameraInfo()
            info.header.stamp = camera_stamp
            info.header.frame_id = robot.frame_camera
            info.height, info.width = height, width
            info.distortion_model = "plumb_bob"
            info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
            info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            robot.pub_info.publish(info)

        planner = getattr(robot, "pub_planner_depth", None)
        need_planner = planner is not None and planner.get_subscription_count() > 0
        if published_depth or (has_depth and need_planner):
            depth = Image()
            depth.header.stamp = camera_stamp
            depth.header.frame_id = robot.frame_camera
            depth.height, depth.width = height, width
            depth.encoding = "32FC1"
            depth.is_bigendian = False
            depth.step = width * 4
            depth.data = depth_data
            if published_depth:
                robot.pub_depth.publish(depth)
            if need_planner:
                self._queue_planner_input(robot.planner_depth, cam_tick, depth)

    @staticmethod
    def _queue_planner_input(queue, stamp, message):
        queue[stamp] = message
        if len(queue) > 4:
            del queue[min(queue)]

    @staticmethod
    def _flush_planner_inputs(robot, tick, ticks_per_second):
        """Use a prior exchange's odometry watermark without blocking the bridge.

        Fast-LIVO2 may trail a sensor capture. MGG looks up the transform at
        receipt. Its private copy waits for an estimated pose at or beyond the
        capture time. Preserve RGB-D timing on the original topics, never
        substitute a later timestamp and leave final TF validation to MGG.
        """
        for topic in ("planner_points", "planner_depth"):
            queue = getattr(robot, topic, None)
            if not queue:
                continue
            newest = None
            for stamp in sorted(queue):
                if stamp > tick or (tick - stamp) * 2 > ticks_per_second:
                    del queue[stamp]
                elif stamp <= robot.last_odom_tick:
                    newest = queue.pop(stamp)
            publisher = getattr(robot, "pub_" + topic)
            if newest is not None and publisher.get_subscription_count():
                publisher.publish(newest)

    def _send_commands(
        self, sock: socket.socket, tick: int, ids, sim_now: float
    ) -> None:
        out = bytearray(COMMAND_MAGIC)
        out += struct.pack("<II", tick, len(ids))
        for robot_id in ids:
            robot = self.robots[robot_id]
            name = robot_id.encode("utf-8")
            out += struct.pack("<B", len(name)) + name
            out += struct.pack("<ff", *robot.velocity_at(sim_now))
            teleport = robot.pending_teleport
            if teleport is None:
                out += struct.pack("<B", 0)
            else:
                out += struct.pack("<B", 1)
                out += struct.pack("<3d", *teleport[:3])
                out += struct.pack("<4d", *teleport[3:])
                robot.pending_teleport = None
            flight = (
                robot.flight_command_world()
                if getattr(robot, "aerial", False)
                else None
            )
            if flight is None:
                out += struct.pack("<B", 0)
            else:
                out += struct.pack("<B", 1)
                if getattr(robot, "flight_trace", False):
                    sys.stdout.write(
                        f"FLIGHT_TRACE packet {robot.id} {time.monotonic_ns()} "
                        f"{tick} {flight[0]} {robot.flight_target[0]}\n"
                    )
                out += struct.pack("<4d", *flight[:4])
                out += struct.pack("<B", 1 if flight[4] else 0)
        out += struct.pack("<B", 1 if self.world_reset_pending else 0)
        self.world_reset_pending = False
        sock.sendall(out)

    def shutdown(self) -> None:
        self.running = False
        try:
            self.server.close()
        except OSError:
            pass
        if os.path.exists(self.socket_path):
            try:
                os.unlink(self.socket_path)
            except OSError:
                pass


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--socket", default="/run/swarmdeck/argos.sock")
    parser.add_argument("--config", default=None, help="Path to session YAML config")
    args, ros_args = parser.parse_known_args(argv if argv is not None else sys.argv[1:])

    rclpy.init(args=ros_args)
    node = ArgosBridge(socket_path=args.socket, config_path=args.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
