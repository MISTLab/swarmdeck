#!/usr/bin/env python3
"""Measure EGO-Planner's command rate and latency on the running DDS.

Upstream EGO-Planner-Swarm's ros2_version README reports that FastDDS makes it
lag and recommends CycloneDDS. SwarmDeck measures before changing anything:
this probe flies a perfectly tracking virtual drone (odometry = the latest
PositionCommand) up and down a synthetic corridor for `--duration` seconds and
reports traj_server's command rate, gaps and age, and EGO's replan rate.

    python3 deploy/drone/ego_dds_probe.py --robot robot_0 --duration 60

Exit status 0 when healthy, 2 when a threshold fails.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time

import numpy as np

# What "healthy" means for the flight chain: traj_server at about 100 Hz, no
# gap longer than three control periods, commands delivered within 20 ms of
# being stamped, and at least one replan every two seconds while flying.
DDS_THRESHOLDS = {
    "rate_hz_min": 90.0,
    "gap_p99_s_max": 0.03,
    "age_p99_s_max": 0.02,
    "bspline_rate_hz_min": 0.5,
}


def corridor_points(
    center_x: float,
    half_length: float = 10.0,
    half_width: float = 3.0,
    height: float = 3.0,
    spacing: float = 0.2,
) -> np.ndarray:
    """Two walls at y = +/-half_width, `height` tall, around x = center_x."""
    xs = np.arange(center_x - half_length, center_x + half_length + 1e-9, spacing)
    zs = np.arange(0.0, height + 1e-9, spacing)
    grid_x, grid_z = np.meshgrid(xs, zs)
    walls = []
    for y in (-half_width, half_width):
        walls.append(
            np.column_stack([grid_x.ravel(), np.full(grid_x.size, y), grid_z.ravel()])
        )
    return np.vstack(walls).astype(np.float32)


def pack_xyz(points: np.ndarray) -> bytes:
    return np.ascontiguousarray(points, dtype="<f4").tobytes()


class ArrivalStats:
    """Arrival times and header stamps of one topic, in seconds."""

    def __init__(self) -> None:
        self.arrivals: list[float] = []
        self.ages: list[float] = []

    def add(self, arrival_s: float, stamp_s: float) -> None:
        self.arrivals.append(float(arrival_s))
        self.ages.append(float(arrival_s) - float(stamp_s))

    def summary(self, duration_s: float) -> dict:
        count = len(self.arrivals)
        gaps = np.diff(np.asarray(self.arrivals)) if count > 1 else np.array([])
        ages = np.asarray(self.ages)
        nan = float("nan")
        return {
            "count": count,
            "rate_hz": count / duration_s if duration_s > 0 else 0.0,
            "gap_p99_s": float(np.percentile(gaps, 99)) if gaps.size else nan,
            "gap_max_s": float(gaps.max()) if gaps.size else nan,
            "age_p50_s": float(np.percentile(ages, 50)) if ages.size else nan,
            "age_p99_s": float(np.percentile(ages, 99)) if ages.size else nan,
        }


def dds_verdict(
    commands: dict, bspline_rate_hz: float, thresholds: dict = DDS_THRESHOLDS
) -> list[str]:
    """Every threshold the run missed, in words; empty when healthy."""
    failures = []
    if not commands["rate_hz"] >= thresholds["rate_hz_min"]:
        failures.append(
            f"command rate {commands['rate_hz']:.1f} Hz < {thresholds['rate_hz_min']}"
        )
    if not commands["gap_p99_s"] <= thresholds["gap_p99_s_max"]:
        failures.append(
            f"command gap p99 {commands['gap_p99_s']:.3f} s > "
            f"{thresholds['gap_p99_s_max']}"
        )
    if not commands["age_p99_s"] <= thresholds["age_p99_s_max"]:
        failures.append(
            f"command age p99 {commands['age_p99_s']:.3f} s > "
            f"{thresholds['age_p99_s_max']}"
        )
    if not bspline_rate_hz >= thresholds["bspline_rate_hz_min"]:
        failures.append(
            f"replan rate {bspline_rate_hz:.2f} Hz < "
            f"{thresholds['bspline_rate_hz_min']}"
        )
    return failures


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", default="robot_0")
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--goal-topic", default=None, help="default /<robot>/ego/goal")
    ap.add_argument("--start-z", type=float, default=1.2)
    args = ap.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import PointStamped, PoseStamped
    from nav_msgs.msg import Odometry
    from quadrotor_msgs.msg import PositionCommand
    from sensor_msgs.msg import PointCloud2, PointField
    from traj_utils.msg import Bspline

    rclpy.init()
    node = rclpy.create_node("ego_dds_probe")
    robot = args.robot
    frame = f"{robot}/odom"
    goal_topic = args.goal_topic or f"/{robot}/ego/goal"
    pub_odom = node.create_publisher(Odometry, f"/{robot}/odom", 10)
    pub_origin = node.create_publisher(PointStamped, f"/{robot}/scan/origin_odom", 10)
    pub_cloud = node.create_publisher(PointCloud2, f"/{robot}/scan/points_odom", 10)
    pub_goal = node.create_publisher(PoseStamped, goal_topic, 10)
    state = {"pos": [0.0, 0.0, args.start_z], "vel": [0.0, 0.0, 0.0], "leg": 0}
    goals = [(18.0, 0.0, args.start_z), (2.0, 0.0, args.start_z)]
    commands = ArrivalStats()
    bsplines = []

    def wall_now() -> float:
        return time.time()

    def on_command(msg) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        commands.add(wall_now(), stamp)
        state["pos"] = [msg.position.x, msg.position.y, msg.position.z]
        state["vel"] = [msg.velocity.x, msg.velocity.y, msg.velocity.z]

    node.create_subscription(
        PositionCommand, f"/{robot}/flight/position_cmd", on_command, 100
    )
    node.create_subscription(
        Bspline,
        f"/{robot}/ego/planning/bspline",
        lambda _msg: bsplines.append(wall_now()),
        10,
    )
    fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate("xyz")
    ]

    def publish_odom() -> None:
        odom = Odometry()
        odom.header.stamp = node.get_clock().now().to_msg()
        odom.header.frame_id = frame
        odom.child_frame_id = f"{robot}/base_link"
        (
            odom.pose.pose.position.x,
            odom.pose.pose.position.y,
            odom.pose.pose.position.z,
        ) = state["pos"]
        odom.pose.pose.orientation.w = 1.0
        (
            odom.twist.twist.linear.x,
            odom.twist.twist.linear.y,
            odom.twist.twist.linear.z,
        ) = state["vel"]
        pub_odom.publish(odom)

    def publish_cloud() -> None:
        points = corridor_points(state["pos"][0])
        stamp = node.get_clock().now().to_msg()
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = frame
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = fields
        cloud.is_bigendian = False
        cloud.point_step, cloud.row_step = 12, 12 * len(points)
        cloud.is_dense = True
        cloud.data = pack_xyz(points)
        pub_cloud.publish(cloud)
        origin = PointStamped()
        origin.header.stamp = stamp
        origin.header.frame_id = frame
        origin.point.x, origin.point.y, origin.point.z = state["pos"]
        pub_origin.publish(origin)

    def send_goal() -> None:
        x, y, z = goals[state["leg"] % 2]
        goal = PoseStamped()
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.header.frame_id = frame
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = x, y, z
        goal.pose.orientation.w = 1.0
        pub_goal.publish(goal)

    def check_arrival() -> None:
        x, y, _z = goals[state["leg"] % 2]
        if math.hypot(state["pos"][0] - x, state["pos"][1] - y) < 0.5:
            state["leg"] += 1
            send_goal()

    node.create_timer(0.01, publish_odom)
    node.create_timer(0.1, publish_cloud)
    node.create_timer(0.2, check_arrival)
    warmup_end = wall_now() + 5.0
    while wall_now() < warmup_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    send_goal()
    start = wall_now()
    commands.arrivals.clear()
    commands.ages.clear()
    while wall_now() - start < args.duration:
        rclpy.spin_once(node, timeout_sec=0.01)
    duration = wall_now() - start
    summary = commands.summary(duration)
    replans = sum(1 for t in bsplines if t >= start)
    report = {
        "robot": robot,
        "duration_s": round(duration, 1),
        "commands": summary,
        "bspline_rate_hz": replans / duration,
        "legs": state["leg"],
    }
    failures = dds_verdict(summary, report["bspline_rate_hz"])
    report["failures"] = failures
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 2 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
