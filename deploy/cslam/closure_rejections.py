"""Unthrottled gate counts, with bounded robot-local ROS diagnostic snapshots."""

import json

GATES = frozenset(
    ("registration", "translation", "rotation", "invalid_pose", "missing_odometry")
)


class RejectionCounters:
    def __init__(self, node, epochs):
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String

        self.epochs = epochs
        self.message_type = String
        self.identity = None
        self.counts = {}
        self.dirty = False
        self.publisher = node.create_publisher(
            String,
            "cslam/closure_rejections",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.timer = node.create_timer(5.0, self.publish)

    def _reset_epoch(self):
        identity = (self.epochs.mission, self.epochs.robot_id, self.epochs.map_epoch)
        if self.identity != identity:
            self.identity = identity
            self.counts = dict.fromkeys(sorted(GATES), 0)
            self.dirty = True

    def record(self, gate):
        self._reset_epoch()
        self.counts[gate] += 1
        self.dirty = True

    def publish(self):
        self._reset_epoch()
        if not self.dirty:
            return
        mission, robot, epoch = self.identity
        self.publisher.publish(
            self.message_type(
                data=json.dumps(
                    {
                        "mission_id": mission,
                        "robot_id": robot,
                        "map_epoch": epoch,
                        "counters": self.counts,
                    }
                )
            )
        )
        self.dirty = False
