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
# A trip within this distance (metres, 3-D, in the shared frame) of an active
# zone from any robot adds none: run 9 added a copy of (16.49, -62.04) on every
# re-alert of a robot still tilted in place.
DUPLICATE_ZONE_M = 1.0
# Where the zone's centre goes: this far ahead of the base along its heading,
# where the rock the robot tipped on lies, rather than under the robot, whose
# own way out (backing off) then departs outward. Adapters set it from the
# platform (``trip_zone_ahead_m``, half the robot's length in simulation).
DEFAULT_TRIP_ZONE_AHEAD_M = 0.5
# How near a published centre the robot counts as inside a zone: MGG's
# no_go_radius_m (1.5 m, pinned in deploy/mgg/robot.launch.py) plus the
# largest simulated planning footprint's half-diagonal (Bunker, 1.073 m x
# 0.828 m with MGG's 0.05 m size extension: 0.68 m), rounded up. MGG itself
# blocks the radius plus half the box's longer side, so this also covers a
# robot turned in the zone. ``no_go_reach_m`` overrides it;
# tests/deployment/test_mgg_launch.py checks the pair.
DEFAULT_NO_GO_REACH_M = 2.2


def shared_terrain_exclusions(bridge, config=None):
    """The bridge's one TerrainExclusions, built on first use.

    Exploration and the objective planner share it, so a trip is published
    once, on one set of topics. ``config`` is the exploration config, which
    carries ``trip_zone_ahead_m`` and the deployment start pose; it defaults
    to the bridge's.
    """
    existing = getattr(bridge, "_terrain_exclusions", None)
    if isinstance(existing, TerrainExclusions):
        return existing
    if config is None:
        config = (getattr(bridge, "cfg", None) or {}).get("exploration") or {}
    bridge._terrain_exclusions = TerrainExclusions(bridge, config)
    return bridge._terrain_exclusions


class TerrainExclusions:
    def __init__(self, bridge, config):
        from geometry_msgs.msg import Pose, PoseArray
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, DurabilityPolicy

        self.bridge = bridge
        self.frame = planning_frame(bridge)
        self.authority = get_mapping_authority(bridge)
        from adapters.pad_exclusions import PadExclusions

        self.pads = PadExclusions(bridge, self.frame, self.authority)
        self.deployment_from_map = deployment_transform(
            config.get("deployment_start_pose")
        )
        try:
            ahead = float(config.get("trip_zone_ahead_m", DEFAULT_TRIP_ZONE_AHEAD_M))
        except (TypeError, ValueError):
            ahead = DEFAULT_TRIP_ZONE_AHEAD_M
        self.trip_zone_ahead_m = (
            ahead
            if math.isfinite(ahead) and 0.0 <= ahead <= 5.0
            else DEFAULT_TRIP_ZONE_AHEAD_M
        )
        try:
            reach = float(config.get("no_go_reach_m", DEFAULT_NO_GO_REACH_M))
        except (TypeError, ValueError):
            reach = DEFAULT_NO_GO_REACH_M
        self.no_go_reach_m = (
            reach if math.isfinite(reach) and reach > 0.0 else DEFAULT_NO_GO_REACH_M
        )
        self.pose_type, self.array_type, self.string_type = Pose, PoseArray, String
        self.clock, self.wall_clock = time.monotonic, time.time
        self.sources = {}
        self.projected = {}
        self.local = []
        self.last_projection = None
        # The zone that stands for the last recorded trip, in this robot's
        # planning frame: the zone it added, or the nearest active zone that
        # absorbed it (within DUPLICATE_ZONE_M). None when there is none.
        self.last_trip_zone = None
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

        bridge._pad_exclusions_ready = True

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

    def record_trip(self, pose=None):
        """Record a zone where the robot tripped; False when none was added.

        ``pose`` is the trip pose in ``self.frame`` when the caller captured
        it (before a tilt retreat moved the robot); otherwise the robot's
        pose now. The centre is ``trip_zone_ahead_m`` ahead of the base along
        its heading (under the base when the pose has no heading). A trip
        within DUPLICATE_ZONE_M of an active zone adds none; that nearest
        zone then stands for it. ``last_trip_zone`` names the zone standing
        for this trip, in the planning frame.
        """
        self.last_trip_zone = None
        context = self._transform()
        if pose is None:
            pose_reader = getattr(self.bridge, "_route_progress_pose", None)
            pose = pose_reader(self.frame) if callable(pose_reader) else None
        if context is None or pose is None:
            self._warn("trip pose or map transform unavailable")
            return False
        if pose.get("z") is None:
            self._warn("trip altitude unavailable")
            return False
        raw, frame, transform = context
        x, y = float(pose["x"]), float(pose["y"])
        yaw = pose.get("yaw")
        if yaw is not None and math.isfinite(float(yaw)):
            x += self.trip_zone_ahead_m * math.cos(float(yaw))
            y += self.trip_zone_ahead_m * math.sin(float(yaw))
        center = transform @ np.array([x, y, pose["z"], 1.0])
        if not np.all(np.isfinite(center)):
            self._warn("nonfinite trip position")
            return False
        absorbing = self._nearest_active_zone(frame, center[:3])
        if absorbing is not None:
            local = np.linalg.solve(transform, np.array([*absorbing, 1.0]))
            self.last_trip_zone = tuple(float(v) for v in local[:3])
            return False
        self.last_trip_zone = (x, y, float(pose["z"]))
        self.local.append(
            {
                "frame": frame,
                "center": center[:3].tolist(),
                "expires": self.wall_clock() + TTL_S,
            }
        )
        self._publish_local(raw)
        self.tick()
        return True

    def receive_pads(self, message):
        self.pads.receive(message)

    def robot_inside_pad(self):
        return self.pads.robot_inside()

    def robot_inside_zone(self):
        """Whether the robot stands within reach of a zone published to MGG.

        Horizontal distance in the planning frame, like MGG's discs of
        unbounded height; False when the pose is unavailable.
        """
        pose_reader = getattr(self.bridge, "_route_progress_pose", None)
        try:
            pose = pose_reader(self.frame) if callable(pose_reader) else None
            x, y = float(pose["x"]), float(pose["y"])
        except (KeyError, TypeError, ValueError):
            return False
        return self.robot_inside_pad() or any(
            math.hypot(x - cx, y - cy) <= self.no_go_reach_m
            for cx, cy, _ in self.last_projection or ()
        )

    def own_zone_expiries(self, x, y):
        """Seconds left on each of this robot's own zones in force that
        (x, y), planning frame, stands within ``no_go_reach_m`` of."""
        context = self._transform()
        if context is None:
            return []
        _raw, frame, transform = context
        wall = self.wall_clock()
        expiries = []
        for zone in self.local:
            if zone["frame"] != frame or zone["expires"] <= wall:
                continue
            centre = np.linalg.solve(transform, np.array([*zone["center"], 1.0]))
            if math.hypot(x - centre[0], y - centre[1]) <= self.no_go_reach_m:
                expiries.append(zone["expires"] - wall)
        return expiries

    def _near_active_zone(self, frame, center):
        """Whether an active zone in ``frame``, from any robot, is that near."""
        return self._nearest_active_zone(frame, center) is not None

    def _nearest_active_zone(self, frame, center):
        """The nearest active centre in ``frame`` within DUPLICATE_ZONE_M, or None."""
        now, wall = self.clock(), self.wall_clock()
        candidates = [
            z["center"]
            for z in self.local
            if z["frame"] == frame and z["expires"] > wall
        ]
        for mission, zones in self.sources.values():
            if mission == self.mission:
                candidates.extend(
                    c for f, c, expiry in zones if f == frame and expiry > now
                )
        near = [
            (math.dist(center, existing), tuple(existing))
            for existing in candidates
            if math.dist(center, existing) <= DUPLICATE_ZONE_M
        ]
        return min(near)[1] if near else None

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
        self.pads.tick()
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
