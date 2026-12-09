"""A Bunker rolled on a cross slope backs out along MGG's path, not off it.

SubT's x = 62 tube, 2026-11-23: MGG's path poses lie at its driving height,
0.325 m over a Bunker's base. RPP transforms them into the robot base frame
and drops their height, so from a base_link rolled 11.3 degrees a straight
back-out read as 6 cm to one side; at the 0.3 m lookahead of a start from rest
that is a curvature past the 0.6 rad/s turn cap, and the body swung 10-15
degrees off its certified poses within half a second. This runs the real
controller_server and velocity smoother with the sim nav2_params_v2.yaml and
the base frame session.launch.py gives Nav2, on a body rolled 11.3 degrees
whose odometry integrates the smoother's own output.
"""

import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import pytest

pytest.importorskip("launch_ros", reason="Nav2 launch tests require the ROS image")
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[4]
NAV = ROOT / "swarmdeck_ros/src/swarmdeck_nav/launch/nav.launch.py"
PARAMS = ROOT / "swarmdeck_ros/src/swarmdeck_nav/config/nav2_params_v2.yaml"
SESSION = ROOT / "swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py"
NS = "rev_slope"
# Bunker, as spawn_fleet.ROBOT_PROFILES["bunker"] gives it to session.launch.py.
FOOTPRINT = "[[0.511,0.389],[0.511,-0.389],[-0.511,-0.389],[-0.511,0.389]]"
RADIUS, INFLATION = 0.643, 0.643 + 0.85
ROLL = math.radians(11.3)  # the x = 62 tube's cross slope under the body
BASE_Z = 0.36
DRIVING_HEIGHT = 0.325  # MGG's pose height over a Bunker's base
BACK_OUT_M = 2.0
# Along the path within a stated deviation over the first second of the
# back-out: the planning box keeps 2.5 cm a side.
MAX_HEADING_DEG, MAX_LATERAL_M = 2.0, 0.025


def session_base_frame():
    match = re.search(r'"robot_base_frame": f"\{ns\}/(\w+)"', SESSION.read_text())
    assert match, "session.launch.py names no Nav2 base frame"
    return match.group(1)


class RolledBunker:
    """Integrates the smoothed cmd_vel into odom -> base_link, rolled ROLL,
    with the level odom -> base_footprint beside it, as the ARGoS bridge does,
    on open, admitted ground."""

    def __init__(self, node):
        self.node = node
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.moved_at = None
        self.trace = []  # (s since first motion, x, y, yaw)
        self.tf_pub = node.create_publisher(TFMessage, f"/{NS}/tf", 10)
        self.odom_pub = node.create_publisher(Odometry, f"/{NS}/odom", 10)
        self.scan_pubs = [
            node.create_publisher(LaserScan, f"/{NS}/{topic}", 10)
            for topic in ("nav_scan", "nav_proximity_scan")
        ]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.terrain_pub = node.create_publisher(
            OccupancyGrid, f"/{NS}/mgg/local_planner/traversability", latched
        )
        node.create_subscription(Twist, f"/{NS}/cmd_vel", self._on_cmd, 10)
        node.create_timer(0.02, self._step)
        node.create_timer(0.1, self._scan)
        self._terrain()

    def _on_cmd(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z

    def _transform(self, child, z, roll, stamp):
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = f"{NS}/odom"
        tf.child_frame_id = f"{NS}/{child}"
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = z
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cy, sy = math.cos(self.yaw / 2), math.sin(self.yaw / 2)
        tf.transform.rotation.w = cy * cr
        tf.transform.rotation.x = cy * sr
        tf.transform.rotation.y = sy * sr
        tf.transform.rotation.z = sy * cr
        return tf

    def _step(self):
        dt = 0.02
        self.yaw += self.w * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        now = time.monotonic()
        if self.moved_at is None and abs(self.v) + abs(self.w) > 1e-3:
            self.moved_at = now
        if self.moved_at is not None:
            self.trace.append((now - self.moved_at, self.x, self.y, self.yaw))
        stamp = self.node.get_clock().now().to_msg()
        base = self._transform("base_link", BASE_Z, ROLL, stamp)
        level = self._transform("base_footprint", 0.0, 0.0, stamp)
        self.tf_pub.publish(TFMessage(transforms=[base, level]))
        odom = Odometry()
        odom.header = base.header
        odom.child_frame_id = base.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.position.z = BASE_Z
        odom.pose.pose.orientation = base.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(odom)

    def _terrain(self):
        grid = OccupancyGrid()
        grid.header.stamp = self.node.get_clock().now().to_msg()
        grid.header.frame_id = f"{NS}/odom"
        grid.info.resolution = 0.2
        grid.info.width = grid.info.height = 60
        grid.info.origin.position.x = grid.info.origin.position.y = -6.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (60 * 60)
        self.terrain_pub.publish(grid)

    def _scan(self):
        for publisher in self.scan_pubs:
            scan = LaserScan()
            scan.header.stamp = self.node.get_clock().now().to_msg()
            scan.header.frame_id = f"{NS}/odom"
            scan.angle_min, scan.angle_max = -3.1, 3.1
            scan.angle_increment = 0.05
            scan.range_min, scan.range_max = 0.05, 20.0
            count = round((scan.angle_max - scan.angle_min) / scan.angle_increment)
            scan.ranges = [math.inf] * (count + 1)
            publisher.publish(scan)


def _spin_until(node, done, timeout):
    deadline = time.monotonic() + timeout
    while not done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    return done()


def _active(node, names):
    clients = [node.create_client(GetState, f"/{NS}/{n}/get_state") for n in names]
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        _spin_until(node, lambda: False, 0.2)
        if not all(c.service_is_ready() for c in clients):
            continue
        replies = [c.call_async(GetState.Request()) for c in clients]
        _spin_until(node, lambda: all(r.done() for r in replies), 5)
        if all(r.done() and r.result().current_state.id == 3 for r in replies):
            return True
    return False


def test_a_rolled_bunker_backs_out_along_the_path(tmp_path):
    rclpy.init()
    node = rclpy.create_node("nav_reverse_side_slope_test")
    body = RolledBunker(node)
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
                f"robot_base_frame:={NS}/{session_base_frame()}",
                f"robot_radius:={RADIUS:.3f}",
                f"inflation_radius:={INFLATION:.3f}",
                f"footprint:={FOOTPRINT}",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        assert _active(node, ("controller_server", "velocity_smoother"))
        # Let the costmap take the terrain and the scans.
        _spin_until(node, lambda: False, 2.0)

        client = ActionClient(node, FollowPath, f"/{NS}/follow_path")
        assert client.wait_for_server(timeout_sec=10)
        goal = FollowPath.Goal()
        goal.controller_id = "FollowReversePath"
        goal.goal_checker_id = "goal_checker"
        goal.path.header.frame_id = f"{NS}/odom"
        # MGG's back-out: straight behind the body, its poses facing the way
        # the body faces, at MGG's driving height.
        for i in range(round(BACK_OUT_M / 0.13) + 1):
            pose = PoseStamped()
            pose.header.frame_id = f"{NS}/odom"
            pose.pose.position.x = -min(i * 0.13, BACK_OUT_M)
            pose.pose.position.z = BASE_Z + DRIVING_HEIGHT
            pose.pose.orientation.w = 1.0
            goal.path.poses.append(pose)
        sent = client.send_goal_async(goal)
        assert _spin_until(node, sent.done, 10) and sent.result().accepted
        assert _spin_until(
            node, lambda: body.trace and body.trace[-1][0] >= 1.0, 20
        ), "the body never moved"

        first_second = [s for s in body.trace if s[0] <= 1.0]
        heading = max(abs(math.degrees(s[3])) for s in first_second)
        lateral = max(abs(s[2]) for s in first_second)
        print(
            f"base frame {session_base_frame()}: backed {-first_second[-1][1]:.2f} m,"
            f" heading off <= {heading:.1f} deg, lateral <= {lateral:.3f} m"
        )
        assert first_second[-1][1] < -0.2, "the body did not back out"
        assert heading <= MAX_HEADING_DEG
        assert lateral <= MAX_LATERAL_M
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
