"""The simulated FollowPath controller stops the footprint short of a wall.

diag-nav mechanism A: an MGG route ended 0.08 m from a lethal cell, DWB's
centre-only BaseObstacle accepted every pose, and the Spot's flank sat in the
wall for 10 s while ARGoS let it climb. This runs the real controller_server
with the sim nav2_params.yaml, a Spot footprint, a wall seen on nav_scan and
odometry integrated from the controller's own cmd_vel.
"""

import math
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest

pytest.importorskip("launch_ros", reason="Nav2 launch tests require the ROS image")
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[4]
NAV = ROOT / "swarmdeck_ros/src/swarmdeck_nav/launch/nav.launch.py"
PARAMS = ROOT / "swarmdeck_ros/src/swarmdeck_nav/config/nav2_params.yaml"
NS = "fp_stop"
# Spot, as spawn_fleet.ROBOT_PROFILES["spot"].footprint gives it.
HALF_LENGTH, HALF_WIDTH = 0.55, 0.25
FOOTPRINT = "[[0.550,0.250],[0.550,-0.250],[-0.550,-0.250],[-0.550,0.250]]"
WALL_X = 2.0
ROUTE_END_X = WALL_X - 0.1


class FakeSpot:
    """Integrates cmd_vel into odom->base_link and shows a wall on nav_scan."""

    def __init__(self, node):
        self.node = node
        self.x = self.y = self.yaw = 0.0
        self.max_corner_x = -math.inf
        self.twist = Twist()
        self.tf_pub = node.create_publisher(TFMessage, f"/{NS}/tf", 10)
        self.scan_pub = node.create_publisher(LaserScan, f"/{NS}/nav_scan", 10)
        node.create_subscription(Twist, f"/{NS}/cmd_vel", self._on_cmd, 10)
        node.create_timer(0.02, self._step)
        node.create_timer(0.1, self._scan)

    def _on_cmd(self, msg):
        self.twist = msg

    def _step(self):
        dt = 0.02
        self.yaw += self.twist.angular.z * dt
        self.x += self.twist.linear.x * math.cos(self.yaw) * dt
        self.y += self.twist.linear.x * math.sin(self.yaw) * dt
        for dx in (HALF_LENGTH, -HALF_LENGTH):
            for dy in (HALF_WIDTH, -HALF_WIDTH):
                corner = self.x + dx * math.cos(self.yaw) - dy * math.sin(self.yaw)
                self.max_corner_x = max(self.max_corner_x, corner)
        tf = TransformStamped()
        tf.header.stamp = self.node.get_clock().now().to_msg()
        tf.header.frame_id = f"{NS}/odom"
        tf.child_frame_id = f"{NS}/base_link"
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = math.sin(self.yaw / 2.0)
        tf.transform.rotation.w = math.cos(self.yaw / 2.0)
        self.tf_pub.publish(TFMessage(transforms=[tf]))

    def _scan(self):
        # A wall across x = WALL_X, seen from the odom origin at z = 0.
        scan = LaserScan()
        scan.header.stamp = self.node.get_clock().now().to_msg()
        scan.header.frame_id = f"{NS}/odom"
        scan.angle_min, scan.angle_max, scan.angle_increment = -0.6, 0.6, 0.01
        scan.range_min, scan.range_max = 0.05, 20.0
        count = round((scan.angle_max - scan.angle_min) / scan.angle_increment) + 1
        scan.ranges = [
            WALL_X / math.cos(scan.angle_min + i * scan.angle_increment)
            for i in range(count)
        ]
        self.scan_pub.publish(scan)


def _spin_until(node, done, timeout):
    deadline = time.monotonic() + timeout
    while not done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    return done()


def test_follow_path_into_a_wall_aborts_before_the_footprint_touches_it(tmp_path):
    rclpy.init()
    node = rclpy.create_node("nav_footprint_stop_test")
    spot = FakeSpot(node)
    process = None
    log = (tmp_path / "nav.log").open("w+")
    try:
        process = subprocess.Popen(
            [
                "ros2",
                "launch",
                str(NAV),
                f"namespace:={NS}",
                "use_composition:=true",
                "use_sim_time:=false",
                "bounded_startup:=true",
                f"params_file:={PARAMS}",
                "robot_radius:=0.604",
                "inflation_radius:=0.854",
                f"footprint:={FOOTPRINT}",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        state = node.create_client(GetState, f"/{NS}/controller_server/get_state")
        active = False
        deadline = time.monotonic() + 40
        while not active and time.monotonic() < deadline:
            _spin_until(node, lambda: False, 0.2)
            if state.service_is_ready():
                reply = state.call_async(GetState.Request())
                _spin_until(node, reply.done, 5)
                active = reply.done() and reply.result().current_state.id == 3
        assert active, "controller never active"
        # Let the obstacle layer mark the wall before the route arrives.
        _spin_until(node, lambda: False, 2.0)

        client = ActionClient(node, FollowPath, f"/{NS}/follow_path")
        assert client.wait_for_server(timeout_sec=10)
        goal = FollowPath.Goal()
        goal.controller_id = "FollowPath"
        goal.goal_checker_id = "goal_checker"
        goal.path.header.frame_id = f"{NS}/odom"
        for i in range(round(ROUTE_END_X / 0.05) + 1):
            pose = PoseStamped()
            pose.header.frame_id = f"{NS}/odom"
            pose.pose.position.x = min(i * 0.05, ROUTE_END_X)
            pose.pose.orientation.w = 1.0
            goal.path.poses.append(pose)
        sent = client.send_goal_async(goal)
        assert _spin_until(node, sent.done, 10) and sent.result().accepted
        result = sent.result().get_result_async()
        assert _spin_until(node, result.done, 60), "FollowPath never finished"

        assert spot.x > 0.3, "the robot never drove toward the wall"
        assert spot.max_corner_x < WALL_X, spot.max_corner_x
        assert result.result().status == GoalStatus.STATUS_ABORTED
    finally:
        if process is not None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        log.seek(0)
        print(log.read())
        log.close()
