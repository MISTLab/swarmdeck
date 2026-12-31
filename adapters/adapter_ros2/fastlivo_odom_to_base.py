#!/usr/bin/env python3
"""Re-express FAST-LIVO2's odometry as botman's /laser_odometry.

WHY THIS IS NEEDED

  FAST-LIVO2 publishes the pose of the IMU it fuses, not the robot. Its
  odometry message carries T_world_imu with frame_id "camera_init" and
  child_frame_id "aft_mapped", taken straight from the filter state, and no
  twist.

  Botman's consumers (odom_tf, ouster_deskew, the adapter, Nav2's controller)
  expect /laser_odometry as SuperOdometry publishes it: frame "map", the pose
  of botman_base_link, which is the lidar origin with physical-forward axes
  (os_lidar yawed pi), and the body-frame twist.

  This node applies the fixed IMU -> base transform and republishes:

      T_world_base = T_world_imu . T_imu_base

  q_out = q_in (x) q_imu_base,  p_out = p_in + R_in . t_imu_base

  T_imu_base comes from the same FAST-LIVO2 parameter file the estimator
  runs with (extrin_calib: the lidar in the IMU frame), composed with the
  base's yaw in the lidar frame, so the estimator and this node cannot
  disagree about the mount. The base origin is the lidar origin, so
  t_imu_base is the measured lever arm (extrinsic_T), not zero: with a zero
  lever arm the output was the VN-100's position, 0.28 m below the lidar,
  and a spin in place showed that arm as translation.

ORIGIN
  With zero_at_start the first pose is moved to the origin and its heading
  to zero. Roll and pitch are kept: with uav.gravity_align_en FAST-LIVO2's
  world is gravity-aligned, and the attitude relative to gravity is what
  ouster_deskew levels each capture with.

TWIST
  FAST-LIVO2 publishes none, so it is the finite difference of consecutive
  output poses, in the base frame, as SuperOdometry reports it.

Usage:
    fastlivo_odom_to_base.py --ros-args \
        -p fast_livo_config:=.../botman_ouster.yaml \
        -p in_topic:=/aft_mapped_to_init -p out_topic:=/laser_odometry
"""

from __future__ import annotations

import math

import numpy as np
import yaml

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
except ImportError:  # pragma: no cover - the pose math is tested without ROS
    rclpy = Odometry = QoSProfile = HistoryPolicy = ReliabilityPolicy = None
    Node = object


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product, both (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def quat_to_R(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def R_to_quat(R: np.ndarray) -> np.ndarray:
    """(x, y, z, w) of a rotation matrix, w >= 0."""
    R = np.asarray(R, dtype=float)
    trace = np.trace(R)
    if trace > 0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = [
            (R[2, 1] - R[1, 2]) / s,
            (R[0, 2] - R[2, 0]) / s,
            (R[1, 0] - R[0, 1]) / s,
            0.25 * s,
        ]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(max(1.0 + R[i, i] - R[j, j] - R[k, k], 1e-12))
        q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def yaw_of(q: np.ndarray) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def z_rotation(yaw: float) -> np.ndarray:
    return np.array([0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)])


def imu_base_from_config(path: str, base_yaw_in_lidar: float):
    """(q_imu_base, t_imu_base) from a FAST-LIVO2 parameter file.

    extrin_calib holds the lidar in the IMU frame: p_imu = R p_lidar + T. The
    base shares the lidar's origin, with its axes yawed ``base_yaw_in_lidar``
    about the lidar's z (pi on botman: os_lidar faces backwards).
    """
    with open(path) as stream:
        document = yaml.safe_load(stream)
    params = document["/**"]["ros__parameters"]["extrin_calib"]
    R_imu_lidar = np.asarray(params["extrinsic_R"], dtype=float).reshape(3, 3)
    t_imu_lidar = np.asarray(params["extrinsic_T"], dtype=float).reshape(3)
    R_lidar_base = quat_to_R(z_rotation(base_yaw_in_lidar))
    return R_to_quat(R_imu_lidar @ R_lidar_base), t_imu_lidar


class BasePose:
    """FAST-LIVO2's IMU poses as base poses, re-origined and differentiated."""

    def __init__(self, q_imu_base, t_imu_base, zero_at_start: bool = True):
        self.q_ib = np.asarray(q_imu_base, dtype=float)
        self.q_ib /= np.linalg.norm(self.q_ib)
        self.t_ib = np.asarray(t_imu_base, dtype=float)
        self.zero_at_start = zero_at_start
        # (position, heading) of the first base pose.
        self.origin: tuple[np.ndarray, float] | None = None
        self.last: tuple[float, np.ndarray, np.ndarray] | None = None

    def base(self, p_wi, q_wi):
        """World pose (p, q) of the base, re-origined if asked."""
        q_wi = np.asarray(q_wi, dtype=float) / np.linalg.norm(q_wi)
        q_wb = quat_mul(q_wi, self.q_ib)
        p_wb = np.asarray(p_wi, dtype=float) + quat_to_R(q_wi) @ self.t_ib
        if self.zero_at_start:
            if self.origin is None:
                self.origin = (p_wb.copy(), yaw_of(q_wb))
            p0, yaw0 = self.origin
            unturn = z_rotation(-yaw0)
            p_wb = quat_to_R(unturn) @ (p_wb - p0)
            q_wb = quat_mul(unturn, q_wb)
        return p_wb, q_wb

    def twist(self, stamp_s: float, p_wb, q_wb):
        """Base-frame (linear, angular) velocity since the previous pose,
        zero for the first; then remembers this pose."""
        linear, angular = np.zeros(3), np.zeros(3)
        if self.last is not None and stamp_s - self.last[0] > 1e-4:
            dt = stamp_s - self.last[0]
            R_prev = quat_to_R(self.last[2])
            linear = R_prev.T @ (p_wb - self.last[1]) / dt
            delta = R_prev.T @ quat_to_R(q_wb)
            angle = math.acos(max(-1.0, min(1.0, (np.trace(delta) - 1.0) / 2.0)))
            axis = np.array(
                [
                    delta[2, 1] - delta[1, 2],
                    delta[0, 2] - delta[2, 0],
                    delta[1, 0] - delta[0, 1],
                ]
            )
            norm = np.linalg.norm(axis)
            if norm > 1e-12:
                angular = axis / norm * angle / dt
        self.last = (stamp_s, np.array(p_wb, dtype=float), np.array(q_wb))
        return linear, angular


class BaseOdometry:
    """BasePose behind the output's two gates: stamps strictly increase, and
    physically impossible motion mutes the output.

    ``update`` returns (position, quaternion, linear, angular) for the base,
    or None for an estimate that is not published. A refused estimate never
    moves the origin or the twist's reference."""

    STALE = "stamp not after the previous estimate"
    TOO_FAST = "implied speed over the limit"

    def __init__(self, pose: BasePose, max_speed: float = 5.0, max_bad: int = 5):
        self.pose = pose
        self.max_speed = float(max_speed)
        self.max_bad = int(max_bad)
        self.bad = 0
        self.muted = False
        self.last: tuple[float, np.ndarray] | None = None
        self.refused: dict[str, int] = {}

    def _refuse(self, reason: str) -> None:
        self.refused[reason] = self.refused.get(reason, 0) + 1

    def update(self, stamp_s: float, p_wi, q_wi):
        if self.last is not None and not stamp_s > self.last[0]:
            self._refuse(self.STALE)
            return None
        if self.muted:
            return None
        p_wb, q_wb = self.pose.base(p_wi, q_wi)
        if self.last is not None:
            dt = stamp_s - self.last[0]
            speed = float(np.linalg.norm(p_wb - self.last[1])) / dt
            if speed > self.max_speed:
                self.bad += 1
                self.muted = self.bad >= self.max_bad
                self._refuse(self.TOO_FAST)
                return None
            self.bad = 0
        self.last = (stamp_s, p_wb.copy())
        linear, angular = self.pose.twist(stamp_s, p_wb, q_wb)
        return p_wb, q_wb, linear, angular


class FastLivoOdomToBase(Node):
    def __init__(self) -> None:
        super().__init__("fastlivo_odom_to_base")
        self.declare_parameter("in_topic", "/aft_mapped_to_init")
        self.declare_parameter("out_topic", "/laser_odometry")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("child_frame", "botman_base_link")
        # The FAST-LIVO2 parameter file the estimator runs with.
        self.declare_parameter("fast_livo_config", "")
        # The base's heading in the lidar frame: botman_base_link is os_lidar
        # yawed pi (ouster_mount_tf).
        self.declare_parameter("base_yaw_in_lidar", math.pi)
        self.declare_parameter("zero_at_start", True)
        # Divergence gate. FAST-LIVO2 fails by losing scan-match lock, after
        # which the pose runs away on IMU integration alone: measured on Botman
        # going 9,696 -> 17,201 m over 18 s while still publishing at 15 Hz and
        # reporting finite numbers. A NaN check does not catch that, so gate on
        # implied speed and stop forwarding once it is clearly gone.
        self.declare_parameter("max_speed_mps", 5.0)
        self.declare_parameter("max_bad_before_mute", 5)

        config = self.get_parameter("fast_livo_config").value
        if not config:
            raise ValueError(
                "fast_livo_config (the estimator's parameter file) is required"
            )
        q_ib, t_ib = imu_base_from_config(
            config, float(self.get_parameter("base_yaw_in_lidar").value)
        )
        self.odometry = BaseOdometry(
            BasePose(q_ib, t_ib, self.get_parameter("zero_at_start").value),
            float(self.get_parameter("max_speed_mps").value),
            int(self.get_parameter("max_bad_before_mute").value),
        )
        self.frame_id = self.get_parameter("frame_id").value
        self.child = self.get_parameter("child_frame").value

        rpy = self._rpy(quat_to_R(q_ib))
        self.get_logger().info(
            "imu -> base rotation RPY %.2f %.2f %.2f deg, lever arm %s (from %s)"
            % (*[math.degrees(v) for v in rpy], np.round(t_ib, 4).tolist(), config)
        )

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(
            Odometry, self.get_parameter("out_topic").value, qos
        )
        self.create_subscription(
            Odometry,
            self.get_parameter("in_topic").value,
            self.on_odom,
            QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=20,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            ),
        )

    @staticmethod
    def _rpy(R: np.ndarray) -> tuple[float, float, float]:
        sy = math.hypot(R[0, 0], R[1, 0])
        return (
            math.atan2(R[2, 1], R[2, 2]),
            math.atan2(-R[2, 0], sy),
            math.atan2(R[1, 0], R[0, 0]),
        )

    def on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        p_wi = np.array([p.x, p.y, p.z])
        q_wi = np.array([o.x, o.y, o.z, o.w])
        n = np.linalg.norm(q_wi)
        if not np.isfinite(p_wi).all() or not np.isfinite(n) or n < 1e-9:
            # The estimator emits NaN once scan matching collapses. Do not
            # forward that to nav2: a diverged pose is worse than none.
            self.get_logger().warn(
                "dropping a non-finite pose from the estimator",
                throttle_duration_sec=5.0,
            )
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        was_muted = self.odometry.muted
        result = self.odometry.update(stamp, p_wi, q_wi)
        if self.odometry.muted and not was_muted:
            self.get_logger().error(
                "estimator diverged (implied speed over %.1f m/s %d times); muting "
                "output. Restart the estimator to clear."
                % (self.odometry.max_speed, self.odometry.max_bad)
            )
        if result is None:
            self.get_logger().warn(
                f"estimates not published: {self.odometry.refused}",
                throttle_duration_sec=5.0,
            )
            return
        p_wb, q_wb, linear, angular = result

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.child_frame_id = self.child
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = (
            float(v) for v in p_wb
        )
        (
            out.pose.pose.orientation.x,
            out.pose.pose.orientation.y,
            out.pose.pose.orientation.z,
            out.pose.pose.orientation.w,
        ) = (float(v) for v in q_wb)
        out.pose.covariance = msg.pose.covariance
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = (
            float(v) for v in linear
        )
        (
            out.twist.twist.angular.x,
            out.twist.twist.angular.y,
            out.twist.twist.angular.z,
        ) = (float(v) for v in angular)
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = FastLivoOdomToBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
