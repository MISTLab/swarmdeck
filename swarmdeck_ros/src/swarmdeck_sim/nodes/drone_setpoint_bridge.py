#!/usr/bin/env python3
"""Hand EGO-Planner's PositionCommand (or the adapter's setpoint) to the
simulated drone, through the ARGoS bridge's /<robot>/flight/target_pose.

    python3 drone_setpoint_bridge.py --robot robot_4 [--lead-s 1.0]

Runs in the `drone` container, which has quadrotor_msgs. On real hardware the
same PositionCommand goes to PX4 offboard through MAVROS instead; this node is
the simulation's side of that interface. It keeps the wall clock: EGO-Planner
stamps and times its commands on it.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from drone_setpoint import (
    EgoCommand,
    EgoTrajectory,
    Setpoint,
    SetpointRelay,
)  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", required=True)
    ap.add_argument(
        "--lead-s",
        type=float,
        default=float(os.environ.get("SWARMDECK_DRONE_LEAD_S") or 0.0),
    )
    ap.add_argument("--timeout-s", type=float, default=0.5)
    ap.add_argument("--rate", type=float, default=50.0)
    args = ap.parse_args(argv)

    import math

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from quadrotor_msgs.msg import PositionCommand
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Float64MultiArray, String
    from traj_utils.msg import Bspline

    rclpy.init()
    node = rclpy.create_node(f"{args.robot}_setpoint_bridge")
    relay = SetpointRelay(args.lead_s, args.timeout_s)
    frame = f"{args.robot}/odom"
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_target = node.create_publisher(
        PoseStamped, f"/{args.robot}/flight/target_pose", 10
    )
    pub_status = node.create_publisher(
        String, f"/{args.robot}/flight/setpoint_status", latched
    )
    last_status = [None]

    def yaw_of(q) -> float:
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def on_source(msg) -> None:
        try:
            relay.set_source(msg.data, time.monotonic())
        except ValueError as exc:
            node.get_logger().warn(str(exc))

    def on_adapter(msg) -> None:
        p = msg.pose.position
        relay.adapter_setpoint(
            Setpoint(p.x, p.y, p.z, yaw_of(msg.pose.orientation)), time.monotonic()
        )

    def command_of(msg) -> EgoCommand:
        return EgoCommand(
            msg.position.x,
            msg.position.y,
            msg.position.z,
            msg.velocity.x,
            msg.velocity.y,
            msg.velocity.z,
            msg.yaw,
            int(msg.trajectory_id),
            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
        )

    def on_command(msg) -> None:
        relay.ego_command(command_of(msg), time.monotonic())

    def on_follower(msg) -> None:
        relay.follower_command(command_of(msg), time.monotonic())

    def on_trajectory(msg) -> None:
        try:
            relay.trajectory(
                EgoTrajectory(
                    int(msg.traj_id),
                    msg.start_time.sec + msg.start_time.nanosec * 1e-9,
                    int(msg.order),
                    tuple(msg.knots),
                    tuple((p.x, p.y, p.z) for p in msg.pos_pts),
                )
            )
        except ValueError as exc:
            node.get_logger().warn(str(exc))

    def on_band(msg) -> None:
        if len(msg.data) == 2:
            relay.flight_band(*msg.data, time.monotonic())

    def tick() -> None:
        setpoint, status = relay.output(time.monotonic())
        if setpoint is not None:
            target = PoseStamped()
            target.header.stamp = node.get_clock().now().to_msg()
            target.header.frame_id = frame
            target.pose.position.x = setpoint.x
            target.pose.position.y = setpoint.y
            target.pose.position.z = setpoint.z
            target.pose.orientation.z = math.sin(setpoint.yaw / 2.0)
            target.pose.orientation.w = math.cos(setpoint.yaw / 2.0)
            pub_target.publish(target)
        if status != last_status[0]:
            last_status[0] = status
            pub_status.publish(String(data=status))
            if status == "lost":
                node.get_logger().warn(
                    f"[{args.robot}] no PositionCommand for {args.timeout_s} s; hovering"
                )

    node.create_subscription(
        String, f"/{args.robot}/flight/setpoint_source", on_source, latched
    )
    node.create_subscription(
        PoseStamped, f"/{args.robot}/flight/adapter_setpoint", on_adapter, 10
    )
    node.create_subscription(
        PositionCommand, f"/{args.robot}/flight/position_cmd", on_command, 100
    )
    node.create_subscription(
        PositionCommand, f"/{args.robot}/flight/follower_cmd", on_follower, 100
    )
    node.create_subscription(
        Bspline, f"/{args.robot}/ego/planning/bspline", on_trajectory, 10
    )
    node.create_subscription(
        Float64MultiArray, f"/{args.robot}/ego/grid_map/flight_band", on_band, 10
    )
    node.create_timer(1.0 / args.rate, tick)
    node.get_logger().info(f"[{args.robot}] setpoint bridge, lead {args.lead_s} s")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
