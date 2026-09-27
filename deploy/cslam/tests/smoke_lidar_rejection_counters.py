"""Startup smoke inside the real C-SLAM image, with an isolated ROS domain.

Source the installed ROS/C-SLAM workspace first. Run with docker --rm --network
none (no host IPC) so the real node and DDS endpoints cannot contact a fleet.
No sensors, backend, simulator, epoch-state files or external services needed.
"""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from cslam.lidar_handler_node import LidarHandler
from cslam.closure_rejections import RejectionCounters


def main():
    rclpy.init()
    node = Node("lidar_counter_smoke", namespace="run8_smoke")
    try:
        mission = "12345678-1234-5678-9234-567812345678"
        node.declare_parameter("robot_id", 0)
        node.declare_parameter("swarmdeck.mission_id", mission)
        node.declare_parameter("swarmdeck.map_epoch", 3)
        received = []
        subscription = node.create_subscription(
            String,
            "cslam/closure_rejections",
            lambda message: received.append(json.loads(message.data)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        handler = LidarHandler(
            node,
            {
                "robot_id": 0,
                "frontend.pointcloud_topic": "points",
                "frontend.odom_topic": "odom",
                "frontend.pointcloud_odom_approx_time_sync_s": 0.1,
                "frontend.map_manager_process_period_ms": 100,
                "evaluation.enable_logs": False,
                "evaluation.enable_gps_recording": False,
            },
        )
        assert isinstance(handler.rejection_counters, RejectionCounters)
        for _ in range(105):
            handler.rejection_counters.record("registration")
        handler.rejection_counters.record("rotation")
        deadline = time.monotonic() + 15
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert received, "real counter timer/DDS publication was not received"
        snapshot = received[-1]
        assert (
            snapshot["mission_id"],
            snapshot["robot_id"],
            snapshot["map_epoch"],
        ) == (mission, 0, 3)
        assert snapshot["counters"]["registration"] == 105
        assert snapshot["counters"]["rotation"] == 1
        endpoints = node.get_publishers_info_by_topic(
            "/run8_smoke/cslam/closure_rejections"
        )
        assert len(endpoints) == 1
        # DDS discovery reports history/depth as UNKNOWN/0; inspect the local
        # publisher for depth and the discovered endpoint for durability.
        assert handler.rejection_counters.publisher.qos_profile.depth == 1
        assert endpoints[0].qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
        node.destroy_subscription(subscription)
        print(
            "PASS: real LidarHandler import/init, counter timer, DDS receipt, epoch payload and latched QoS"
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
