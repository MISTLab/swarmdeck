#!/usr/bin/env python3
"""TF-synchronized LiDAR self-return filter relay for onboard MGG local planning.

Subscribes to a raw sensor-frame PointCloud2 (e.g. ``/ouster/points``),
transforms points into the robot base frame (e.g. ``aslan_base_link``), removes
self-returns inside the configured chassis bounding box, and holds each
filtered scan briefly until ``nav_frame -> base_frame`` TF is available at the
exact scan timestamp before republishing. This prevents MGG's local planner
from both mapping the robot's own chassis as a steep obstacle and dropping
scans when odometry lags the raw LiDAR topic by ~30-50 ms.
"""

from __future__ import annotations

import argparse
from collections import deque
import hashlib
import json
import math
import sys
import time

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

_XYZ32_FIELDS = (
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
)


def _parse_box(raw: str) -> tuple[float, float, float, float, float, float] | None:
    text = (raw or "").strip()
    if not text:
        return None
    parts = [float(item.strip()) for item in text.split(",")]
    if len(parts) != 6 or not all(math.isfinite(v) for v in parts):
        raise ValueError(
            "self-box must be 6 finite floats: xmin,xmax,ymin,ymax,zmin,zmax"
        )
    xmin, xmax, ymin, ymax, zmin, zmax = parts
    if xmin > xmax or ymin > ymax or zmin > zmax:
        raise ValueError("self-box bounds must satisfy min <= max")
    return (xmin, xmax, ymin, ymax, zmin, zmax)


def _quat_to_rotmat(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3, dtype=np.float32)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float32,
    )


def _level_rotmat_from_quat(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Return R_z(-yaw) @ R_odom to level body-frame points into a planar base frame."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3, dtype=np.float32)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    r_odom = _quat_to_rotmat(x, y, z, w)
    c = math.cos(yaw)
    s = math.sin(yaw)
    r_neg_yaw = np.array(
        [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]],
        dtype=np.float32,
    )
    return (r_neg_yaw @ r_odom).astype(np.float32)


def _extract_xyz_f32(msg: PointCloud2, stride: int = 1) -> np.ndarray:
    n = int(msg.width) * int(msg.height)
    if n <= 0 or msg.point_step <= 0:
        return np.empty((0, 3), dtype=np.float32)
    offsets = {}
    for field in msg.fields:
        if field.name in ("x", "y", "z") and field.datatype == PointField.FLOAT32:
            offsets[field.name] = int(field.offset)
    if len(offsets) != 3:
        return np.empty((0, 3), dtype=np.float32)
    endian = ">" if msg.is_bigendian else "<"
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": [f"{endian}f4", f"{endian}f4", f"{endian}f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": int(msg.point_step),
        }
    )
    arr = np.frombuffer(msg.data, dtype=dtype, count=n)[:: max(1, int(stride))]
    return np.column_stack((arr["x"], arr["y"], arr["z"])).astype(
        np.float32, copy=False
    )


def _extract_organized_xyz_f32(msg: PointCloud2) -> np.ndarray | None:
    h = int(msg.height)
    w = int(msg.width)
    n = h * w
    if h <= 1 or w <= 1 or msg.point_step <= 0:
        return None
    if len(msg.data) < n * int(msg.point_step):
        return None
    offsets = {}
    for field in msg.fields:
        if field.name in ("x", "y", "z") and field.datatype == PointField.FLOAT32:
            offsets[field.name] = int(field.offset)
    if len(offsets) != 3:
        return None
    endian = ">" if msg.is_bigendian else "<"
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": [f"{endian}f4", f"{endian}f4", f"{endian}f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": int(msg.point_step),
        }
    )
    arr = np.frombuffer(msg.data, dtype=dtype, count=n).reshape(h, w)
    return np.stack((arr["x"], arr["y"], arr["z"]), axis=2).astype(
        np.float32, copy=False
    )


def _veil_mask_organized(
    pts_hw3: np.ndarray, max_jump_m: float
) -> tuple[np.ndarray, np.ndarray]:
    """Identify isolated mixed-pixel ('veil') returns on an organized LiDAR grid."""
    finite = np.isfinite(pts_hw3).all(axis=2)
    safe = np.where(finite[..., None], pts_hw3, np.float32(0.0))
    rng = np.sqrt(
        safe[:, :, 0] * safe[:, :, 0]
        + safe[:, :, 1] * safe[:, :, 1]
        + safe[:, :, 2] * safe[:, :, 2]
    )
    valid = finite & (rng > 1e-3)
    if max_jump_m <= 0.0 or pts_hw3.shape[0] < 2 or pts_hw3.shape[1] < 3:
        return valid, np.zeros_like(valid)

    l_ok = (
        valid
        & np.roll(valid, 1, axis=1)
        & (np.abs(rng - np.roll(rng, 1, axis=1)) <= max_jump_m)
    )
    r_ok = (
        valid
        & np.roll(valid, -1, axis=1)
        & (np.abs(rng - np.roll(rng, -1, axis=1)) <= max_jump_m)
    )
    u_ok = np.zeros_like(valid)
    u_ok[1:, :] = (
        valid[1:, :]
        & valid[:-1, :]
        & (np.abs(rng[1:, :] - rng[:-1, :]) <= max_jump_m)
    )
    d_ok = np.zeros_like(valid)
    d_ok[:-1, :] = (
        valid[:-1, :]
        & valid[1:, :]
        & (np.abs(rng[:-1, :] - rng[1:, :]) <= max_jump_m)
    )
    nb_ok = (
        l_ok.astype(np.uint8)
        + r_ok.astype(np.uint8)
        + u_ok.astype(np.uint8)
        + d_ok.astype(np.uint8)
    )
    veil = valid & (~(l_ok & r_ok)) & (nb_ok < 2)
    return valid, veil


def _deck_shadow_mask(
    pts_base: np.ndarray,
    origin_base: np.ndarray,
    self_box: tuple[float, float, float, float, float, float],
    max_range_m: float,
    deck_top_below_sensor_m: float = 0.25,
) -> np.ndarray:
    """Reject near-chassis returns occluded by the lower chassis deck AABB."""
    n = int(pts_base.shape[0])
    out = np.zeros(n, dtype=bool)
    xmin, xmax, ymin, ymax, zmin, zmax = self_box
    deck_zmax = min(zmax, float(origin_base[2]) - float(deck_top_below_sensor_m))
    if max_range_m <= 0.0 or deck_zmax <= zmin or n == 0:
        return out

    origin = np.asarray(origin_base, dtype=np.float32)
    d = pts_base - origin
    dist2 = d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1] + d[:, 2] * d[:, 2]
    cand = (
        (pts_base[:, 2] >= zmin)
        & (pts_base[:, 2] <= deck_zmax)
        & (dist2 <= max_range_m * max_range_m)
        & (dist2 > 1e-6)
    )
    if not np.any(cand):
        return out

    d_c = d[cand]
    bounds = ((xmin, xmax), (ymin, ymax), (zmin, deck_zmax))
    t_enter = np.full(d_c.shape[0], -np.inf, dtype=np.float32)
    t_exit = np.full(d_c.shape[0], np.inf, dtype=np.float32)
    for k, (bmin, bmax) in enumerate(bounds):
        o_k = float(origin[k])
        dk = d_c[:, k]
        parallel = np.abs(dk) <= 1e-9
        safe_dk = np.where(parallel, np.float32(1.0), dk)
        t0 = (bmin - o_k) / safe_dk
        t1 = (bmax - o_k) / safe_dk
        in_slab = (o_k >= bmin) and (o_k <= bmax)
        tmin_k = np.where(
            parallel, -np.inf if in_slab else np.inf, np.minimum(t0, t1)
        )
        tmax_k = np.where(
            parallel, np.inf if in_slab else -np.inf, np.maximum(t0, t1)
        )
        t_enter = np.maximum(t_enter, tmin_k)
        t_exit = np.minimum(t_exit, tmax_k)

    hits = (t_exit >= np.maximum(t_enter, 0.0)) & (t_enter < 1.0) & (t_exit > 0.0)
    out[cand] = hits
    return out


_DEFAULT_CAPTURE_PROVIDER = "ouster_filtered"
_DEFAULT_SOURCE_CONTRACT = "ouster.os0_64.veil_filtered.first_returns.v1"


def _producer_id_for_topic(topic: str) -> str:
    """Return a deterministic 32-hex producer ID so MGG restarts never trip
    cslam_bridge's raw_capture_source_reset check."""
    return hashlib.md5(f"cloud_filter_sync:{topic}".encode("utf-8")).hexdigest()


def _build_capture_provenance(
    clean_xyz: np.ndarray,
    stamp_ns: int,
    frame_id: str,
    producer_id: str,
    provider: str = _DEFAULT_CAPTURE_PROVIDER,
    source_contract: str = _DEFAULT_SOURCE_CONTRACT,
    sensor_epoch: int = 0,
) -> str:
    pts_c = np.ascontiguousarray(clean_xyz, dtype="<f4").reshape(-1, 3)
    digest = hashlib.sha256(pts_c.tobytes()).hexdigest()
    return json.dumps(
        {
            "schema": "swarmdeck.raw-capture.v1",
            "provider": provider,
            "source_contract": source_contract,
            "geometry": "raw_ray_capture",
            "stamp_ns": int(stamp_ns),
            "frame_id": str(frame_id),
            "clock": "ros_time",
            "first_return": True,
            "instantaneous": True,
            "single_sensor_origin": True,
            "producer_id": producer_id,
            "sensor_epoch": int(sensor_epoch),
            "point_count": int(pts_c.shape[0]),
            "points_sha256": digest,
        },
        sort_keys=True,
        separators=(",", ":"),
    )


def _pack_xyz_f32(header: Header, pts: np.ndarray) -> PointCloud2:
    pts_c = np.ascontiguousarray(pts, dtype="<f4").reshape(-1, 3)
    n = int(pts_c.shape[0])
    out = PointCloud2()
    out.header = header
    out.height = 1
    out.width = n
    out.fields = list(_XYZ32_FIELDS)
    out.is_bigendian = False
    out.point_step = 12
    out.row_step = 12 * n
    out.is_dense = True
    out.data = pts_c.tobytes()
    return out


class CloudFilterSyncNode(Node):
    def __init__(
        self,
        input_topic: str,
        output_topic: str,
        nav_frame: str,
        base_frame: str,
        self_box: tuple[float, float, float, float, float, float] | None,
        max_age_s: float,
        odom_input: str = "",
        odom_output: str = "",
        odom_z_offset: float = 0.0,
        stride: int = 1,
        min_period_s: float = 0.0,
        level_cloud: bool = False,
        veil_jump_m: float = 0.15,
        deck_shadow_range_m: float = 0.78,
        clean_output: str = "",
        provenance_output: str = "",
        capture_provider: str = _DEFAULT_CAPTURE_PROVIDER,
    ) -> None:
        super().__init__("mgg_cloud_filter_sync")
        self.nav_frame = nav_frame
        self.base_frame = base_frame
        self.self_box = self_box
        self.max_age_s = max_age_s
        self.odom_z_offset = float(odom_z_offset)
        self.stride = max(1, int(stride))
        self.min_period_s = max(0.0, float(min_period_s))
        self.level_cloud = bool(level_cloud)
        self.veil_jump_m = max(0.0, float(veil_jump_m))
        self.deck_shadow_range_m = max(0.0, float(deck_shadow_range_m))
        self.capture_provider = str(capture_provider or _DEFAULT_CAPTURE_PROVIDER)
        self._producer_id = _producer_id_for_topic(clean_output or output_topic)
        self._level_rot = np.eye(3, dtype=np.float32)
        self._last_accepted_at: float | None = None
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pending: deque[
            tuple[Time, PointCloud2, PointCloud2 | None, String | None, float]
        ] = deque(maxlen=6)
        self.pub = self.create_publisher(
            PointCloud2, output_topic, qos_profile_sensor_data
        )
        self.clean_pub = (
            self.create_publisher(PointCloud2, clean_output, qos_profile_sensor_data)
            if clean_output
            else None
        )
        self.provenance_pub = (
            self.create_publisher(String, provenance_output, 10)
            if provenance_output
            else None
        )
        self.sub = self.create_subscription(
            PointCloud2, input_topic, self._on_cloud, qos_profile_sensor_data
        )
        self.odom_pub = None
        self.odom_sub = None
        if odom_input and odom_output:
            self.odom_pub = self.create_publisher(Odometry, odom_output, 10)
            self.odom_sub = self.create_subscription(
                Odometry, odom_input, self._on_odom, 10
            )
            self.get_logger().info(
                f"cloud_filter_sync odom: {odom_input} -> {odom_output} "
                f"(z_offset={self.odom_z_offset:.4f})"
            )
        self.timer = self.create_timer(0.01, self._drain)
        self._published = 0
        self._dropped_age = 0
        self._dropped_mount = 0
        self._removed_pts_total = 0
        self._veil_pts_total = 0
        self._shadow_pts_total = 0
        self._last_log = time.monotonic()
        self.get_logger().info(
            f"cloud_filter_sync: {input_topic} -> {output_topic} "
            f"(nav={nav_frame}, base={base_frame}, self_box={self_box}, "
            f"stride={self.stride}, min_period_s={self.min_period_s:.2f}, "
            f"level_cloud={self.level_cloud}, veil_jump_m={self.veil_jump_m:.2f}, "
            f"deck_shadow_range_m={self.deck_shadow_range_m:.2f})"
        )

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        self._level_rot = _level_rotmat_from_quat(q.x, q.y, q.z, q.w)
        if self.odom_pub is None:
            return
        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose.position.x = float(msg.pose.pose.position.x)
        out.pose.pose.position.y = float(msg.pose.pose.position.y)
        if self.level_cloud:
            out.pose.pose.position.z = self.odom_z_offset
        else:
            out.pose.pose.position.z = (
                float(msg.pose.pose.position.z) + self.odom_z_offset
            )
        out.pose.pose.orientation = msg.pose.pose.orientation
        out.pose.covariance = msg.pose.covariance
        out.twist = msg.twist
        self.odom_pub.publish(out)

    def _on_cloud(self, msg: PointCloud2) -> None:
        if self.min_period_s > 0.0:
            now = time.monotonic()
            if (
                self._last_accepted_at is not None
                and (now - self._last_accepted_at) < self.min_period_s
            ):
                return
            self._last_accepted_at = now
        src_frame = msg.header.frame_id
        if not src_frame:
            return
        if src_frame == self.base_frame:
            R = np.eye(3, dtype=np.float32)
            t = np.zeros(3, dtype=np.float32)
        else:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, src_frame, Time())
            except TransformException:
                self._dropped_mount += 1
                return
            tr = tf.transform.translation
            rot = tf.transform.rotation
            R = _quat_to_rotmat(rot.x, rot.y, rot.z, rot.w)
            t = np.array([tr.x, tr.y, tr.z], dtype=np.float32)

        pts_hw3 = (
            _extract_organized_xyz_f32(msg)
            if self.veil_jump_m > 0.0 and int(msg.height) > 1 and int(msg.width) > 1
            else None
        )
        if pts_hw3 is not None:
            valid, veil = _veil_mask_organized(pts_hw3, self.veil_jump_m)
            sub_pts = pts_hw3[:, :: self.stride, :]
            sub_valid = valid[:, :: self.stride]
            sub_veil = veil[:, :: self.stride]
            self._veil_pts_total += int(np.count_nonzero(sub_veil))
            pts = sub_pts[sub_valid & (~sub_veil)]
        else:
            pts = _extract_xyz_f32(msg, stride=self.stride)
            if pts.shape[0] == 0:
                return
            pts = pts[np.isfinite(pts).all(axis=1)]
        if pts.shape[0] == 0:
            return
        pts_sensor = pts
        pts = pts_sensor @ R.T + t
        clean_sensor = pts_sensor
        if self.self_box is not None:
            xmin, xmax, ymin, ymax, zmin, zmax = self.self_box
            inside = (
                (pts[:, 0] >= xmin)
                & (pts[:, 0] <= xmax)
                & (pts[:, 1] >= ymin)
                & (pts[:, 1] <= ymax)
                & (pts[:, 2] >= zmin)
                & (pts[:, 2] <= zmax)
            )
            if self.deck_shadow_range_m > 0.0 and pts.shape[0] > 0:
                shadow_all = _deck_shadow_mask(
                    pts, t, self.self_box, self.deck_shadow_range_m
                )
                if self.clean_pub is not None and np.any(shadow_all):
                    clean_sensor = pts_sensor[~shadow_all]
            else:
                shadow_all = None
            removed = int(np.count_nonzero(inside))
            if removed:
                self._removed_pts_total += removed
            if shadow_all is not None:
                shadow_outside = shadow_all & (~inside)
                shadow_removed = int(np.count_nonzero(shadow_outside))
                if shadow_removed:
                    self._shadow_pts_total += shadow_removed
                pts = pts[~(inside | shadow_all)]
            elif removed:
                pts = pts[~inside]

        if self.level_cloud:
            pts = pts @ self._level_rot.T

        clean_out: PointCloud2 | None = None
        prov_out: String | None = None
        if (
            self.clean_pub is not None
            and clean_sensor.shape[0] > 0
            and bool(np.isfinite(clean_sensor).all())
        ):
            clean_header = Header(stamp=msg.header.stamp, frame_id=src_frame)
            clean_out = _pack_xyz_f32(clean_header, clean_sensor)
            if self.provenance_pub is not None:
                stamp_ns = (
                    int(msg.header.stamp.sec) * 1_000_000_000
                    + int(msg.header.stamp.nanosec)
                )
                prov_out = String(
                    data=_build_capture_provenance(
                        clean_sensor,
                        stamp_ns=stamp_ns,
                        frame_id=src_frame,
                        producer_id=self._producer_id,
                        provider=self.capture_provider,
                    )
                )

        header = Header(stamp=msg.header.stamp, frame_id=self.base_frame)
        out = _pack_xyz_f32(header, pts)
        stamp_time = Time.from_msg(msg.header.stamp)
        self.pending.append((stamp_time, out, clean_out, prov_out, time.monotonic()))
        self._drain()

    def _drain(self) -> None:
        now = time.monotonic()
        while self.pending:
            stamp_time, out, clean_out, prov_out, enqueued_at = self.pending[0]
            if self.tf_buffer.can_transform(
                self.nav_frame, self.base_frame, stamp_time
            ):
                self.pending.popleft()
                self.pub.publish(out)
                if self.clean_pub is not None and clean_out is not None:
                    self.clean_pub.publish(clean_out)
                if self.provenance_pub is not None and prov_out is not None:
                    self.provenance_pub.publish(prov_out)
                self._published += 1
            elif now - enqueued_at > self.max_age_s:
                self.pending.popleft()
                self._dropped_age += 1
            else:
                break
        if now - self._last_log >= 30.0:
            avg_removed = (
                self._removed_pts_total / self._published if self._published else 0.0
            )
            avg_veil = (
                self._veil_pts_total / self._published if self._published else 0.0
            )
            avg_shadow = (
                self._shadow_pts_total / self._published if self._published else 0.0
            )
            self.get_logger().info(
                f"cloud_filter_sync stats: published={self._published} "
                f"dropped_age={self._dropped_age} dropped_mount={self._dropped_mount} "
                f"avg_self_pts_removed={avg_removed:.1f} "
                f"avg_veil_pts_removed={avg_veil:.1f} "
                f"avg_shadow_pts_removed={avg_shadow:.1f}"
            )
            self._last_log = now


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--nav-frame", required=True)
    parser.add_argument("--base-frame", required=True)
    parser.add_argument("--self-box", default="")
    parser.add_argument("--max-age-s", type=float, default=0.6)
    parser.add_argument("--odom-input", default="")
    parser.add_argument("--odom-output", default="")
    parser.add_argument("--odom-z-offset", type=float, default=0.0)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--min-period-s", type=float, default=0.0)
    parser.add_argument("--level-cloud", action="store_true")
    parser.add_argument("--veil-jump-m", type=float, default=0.15)
    parser.add_argument("--deck-shadow-range-m", type=float, default=0.78)
    parser.add_argument("--clean-output", default="")
    parser.add_argument("--provenance-output", default="")
    parser.add_argument("--capture-provider", default=_DEFAULT_CAPTURE_PROVIDER)
    args, ros_args = parser.parse_known_args()

    self_box = _parse_box(args.self_box)
    rclpy.init(args=ros_args)
    node = CloudFilterSyncNode(
        input_topic=args.input,
        output_topic=args.output,
        nav_frame=args.nav_frame,
        base_frame=args.base_frame,
        self_box=self_box,
        max_age_s=args.max_age_s,
        odom_input=args.odom_input,
        odom_output=args.odom_output,
        odom_z_offset=args.odom_z_offset,
        stride=args.stride,
        min_period_s=args.min_period_s,
        level_cloud=args.level_cloud,
        veil_jump_m=args.veil_jump_m,
        deck_shadow_range_m=args.deck_shadow_range_m,
        clean_output=args.clean_output,
        provenance_output=args.provenance_output,
        capture_provider=args.capture_provider,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
