"""Fleet terrain trips; each adapter projects shared discs into its own MGG frame."""

import json
import math
import time

import numpy as np

from adapters.mapping_authority import (
    authority_for_frame,
    get_mapping_authority,
    planning_frame,
    shared_subscription,
)
from adapters.peer_coordination import deployment_transform

TTL_S = 600.0


class TerrainExclusions:
    def __init__(self, bridge, config):
        from geometry_msgs.msg import Pose, PoseArray
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, DurabilityPolicy

        self.bridge = bridge
        self.frame = planning_frame(bridge)
        self.authority = get_mapping_authority(bridge)
        self.deployment_from_map = deployment_transform(
            config.get("deployment_start_pose")
        )
        self.pose_type, self.array_type, self.string_type = Pose, PoseArray, String
        self.clock, self.wall_clock = time.monotonic, time.time
        self.sources = {}
        self.projected = {}
        self.local = []
        self.last_projection = None
        self.warned = set()
        self.mission = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = bridge.node.create_publisher(
            PoseArray, f"/{bridge.id}/mgg/no_go_zones", qos
        )
        self.fleet_publisher = bridge.node.create_publisher(
            String, "/swarmdeck/terrain_exclusions", qos
        )
        self.subscription = shared_subscription(
            bridge.node, String, "/swarmdeck/terrain_exclusions", self.receive, qos
        )

    def _transform(self):
        raw = self.authority.current()
        if raw is None:
            return None
        selected = authority_for_frame(raw, self.frame)
        transform = np.asarray(selected["T_component_navigation"], dtype=float)
        coordinate_frame = raw["component_id"]
        if self.deployment_from_map is not None:
            transform = self.deployment_from_map @ np.linalg.solve(
                np.asarray(raw["T_component_navigation"], dtype=float), transform
            )
            coordinate_frame = "deployment:" + raw["mission_id"]
        if self.mission != raw["mission_id"]:
            if self.mission is not None:
                self.projected.clear()
                self.local.clear()
            self.mission = raw["mission_id"]
        return raw, coordinate_frame, transform

    def _warn(self, reason):
        if reason not in self.warned:
            self.bridge.node.get_logger().warning(
                f"[{self.bridge.id}] terrain no-go skipped: {reason}"
            )
            self.warned.add(reason)

    def record_trip(self):
        context = self._transform()
        pose_reader = getattr(self.bridge, "_route_progress_pose", None)
        pose = pose_reader(self.frame) if callable(pose_reader) else None
        if context is None or pose is None:
            self._warn("trip pose or map transform unavailable")
            return
        if pose.get("z") is None:
            self._warn("trip altitude unavailable")
            return
        raw, frame, transform = context
        center = transform @ np.array([pose["x"], pose["y"], pose["z"], 1.0])
        if not np.all(np.isfinite(center)):
            self._warn("nonfinite trip position")
            return
        self.local.append(
            {
                "frame": frame,
                "center": center[:3].tolist(),
                "expires": self.wall_clock() + TTL_S,
            }
        )
        self._publish_local(raw)
        self.tick()

    def _publish_local(self, raw):
        payload = {
            "mission_id": raw["mission_id"],
            "robot_id": self.bridge.id,
            "zones": self.local,
        }
        message = self.string_type(data=json.dumps(payload, allow_nan=False))
        self.fleet_publisher.publish(message)
        self.receive(message)

    def receive(self, message):
        try:
            if len(message.data) > 65536:
                return
            value = json.loads(message.data)
            robot, mission = value["robot_id"], value["mission_id"]
            if not isinstance(robot, str) or not isinstance(mission, str):
                return
            zones = []
            for zone in value["zones"]:
                center = tuple(float(v) for v in zone["center"])
                expiry = float(zone["expires"])
                if len(center) != 3 or not all(
                    math.isfinite(v) for v in (*center, expiry)
                ):
                    return
                frame = zone["frame"]
                if not isinstance(frame, str):
                    return
                remaining = min(TTL_S, expiry - self.wall_clock())
                if remaining > 0:
                    zones.append((frame, center, self.clock() + remaining))
            self.sources[robot] = (mission, zones)
            self.tick()
        except (KeyError, TypeError, ValueError, OverflowError):
            return

    def tick(self):
        context = self._transform()
        active_local = [z for z in self.local if z["expires"] > self.wall_clock()]
        if len(active_local) != len(self.local):
            self.local = active_local
            if context is not None:
                self._publish_local(context[0])
        centers, projected_now = [], {}
        for robot, (mission, zones) in list(self.sources.items()):
            zones = [z for z in zones if z[2] > self.clock()]
            if not zones or (
                context is not None
                and (
                    mission != context[0]["mission_id"]
                    or robot not in context[0]["participants"]
                )
            ):
                del self.sources[robot]
                continue
            self.sources[robot] = (mission, zones)
            for frame, center, _ in zones:
                key = (mission, robot, frame, center)
                if context is None:
                    projected = self.projected.get(key)
                    if projected is None:
                        continue
                elif frame != context[1]:
                    self._warn(f"no transform from {frame} to {self.frame}")
                    continue
                else:
                    point = np.linalg.solve(context[2], np.array([*center, 1.0]))
                    projected = tuple(float(v) for v in point[:3])
                centers.append(projected)
                projected_now[key] = projected
        self.projected = projected_now
        projection = tuple(sorted(centers))
        if projection == self.last_projection:
            return
        message = self.array_type()
        message.header.frame_id = self.frame
        for center in projection:
            pose = self.pose_type()
            pose.position.x, pose.position.y, pose.position.z = center
            pose.orientation.w = 1.0
            message.poses.append(pose)
        self.publisher.publish(message)
        self.last_projection = projection
