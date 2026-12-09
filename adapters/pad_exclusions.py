"""Publish fleet-approved pad discs to MGG, never infer a frame link onboard.

``no_go_discs`` is a latched PoseArray: position.x/y are the planning-frame
centre; position.z is the already body-inflated centre-line reach in metres,
NOT altitude. Orientation is unused. Each message replaces only this topic's
set. ``no_go_zones`` retains its independent, fixed-radius terrain semantics.

A drone gets other drones' pads (fleet/drone_pads.py): it never lands on one
(return-persist, review r0 #2). They are kept for its landing sites only, as
``landing_projection`` in its navigation frame (the frame of ``map_pose``);
MGG gets none, and the drone is never "inside a pad", so its overflight and
exploration are unchanged.
"""

from copy import deepcopy
import math
import threading

import numpy as np

from adapters.mapping_authority import authority_for_frame
from autonomy.live_mapping import compatible_solution_orders, solution_order


class PadExclusions:
    def __init__(self, bridge, frame, authority):
        self.bridge, self.frame, self.authority = bridge, frame, authority
        self.message = None
        self.projection = ()
        # A drone's other robots' pads, (x, y, z, reach) in its navigation
        # frame, for its landing sites only.
        self.landing_projection = ()
        self.last_published = None
        self.publisher = None
        self.timer = None
        self.lock = threading.RLock()

    def receive(self, message):
        try:
            value = deepcopy(message)
            if not isinstance(value["frame"], str) or not value["frame"]:
                return
            token = value["authority"]
            if token is not None and (
                not isinstance(token, dict)
                or set(token)
                != {
                    "mission_id",
                    "component_id",
                    "solution_order",
                    "robot_map_epoch",
                    "navigation_frame",
                    "T_component_navigation",
                }
            ):
                return
            if token is not None:
                token["solution_order"] = solution_order(token["solution_order"])
            for zone in value["zones"]:
                center = tuple(float(v) for v in zone["center"])
                radius = float(zone["radius_m"])
                if (
                    len(center) != 3
                    or not all(math.isfinite(v) for v in (*center, radius))
                    or radius <= 0
                ):
                    return
                zone["center"], zone["radius_m"] = center, radius
        except (KeyError, TypeError, ValueError, OverflowError):
            return
        with self.lock:
            self.message = value
            if self.timer is None:
                self.timer = self.bridge.node.create_timer(0.2, self.tick)
            self.tick()

    def tick(self):
        with self.lock:
            self._tick()

    def _flies(self):
        return getattr(self.bridge, "robot_type", None) in ("drone", "iridia_drone")

    def _tick(self):
        message = self.message
        if message is None:
            return
        # Freshness is not an unlink: value survives expiry and is cleared on reset.
        raw = getattr(self.authority, "value", self.authority.current())
        if self._flies():
            frame = getattr(self.bridge, "navigation_frame", None) or self.frame
            self.landing_projection = tuple(self._project(message, raw, frame))
            self.projection = ()
        else:
            self.landing_projection = ()
            self.projection = tuple(self._project(message, raw, self.frame))
        if self.projection == self.last_published:
            return
        from geometry_msgs.msg import Pose, PoseArray
        from rclpy.qos import QoSProfile, DurabilityPolicy

        if self.publisher is None:
            self.publisher = self.bridge.node.create_publisher(
                PoseArray,
                f"/{self.bridge.id}/mgg/no_go_discs",
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        output = PoseArray()
        output.header.frame_id = self.frame
        for x, y, _z, reach in self.projection:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = x, y, reach
            pose.orientation.w = 1.0
            output.poses.append(pose)
        self.publisher.publish(output)
        self.last_published = self.projection

    def _project(self, message, raw, frame):
        """The message's zones in `frame`, (x, y, z, reach); none when the
        mapping authority does not (or no longer) link them."""
        projected = []
        token = message["authority"]
        current = token is None or (
            raw is not None
            and all(
                (
                    compatible_solution_orders(raw[k], v)
                    if k == "solution_order"
                    else k == "T_component_navigation" or raw.get(k) == v
                )
                for k, v in token.items()
            )
        )
        if not current:
            return projected
        try:
            if token is not None:
                if message["frame"] != token["navigation_frame"]:
                    raise ValueError("pad navigation frame unavailable")
                selected = authority_for_frame(raw, frame)
                transform = np.linalg.solve(
                    np.asarray(selected["T_component_navigation"]),
                    np.asarray(token["T_component_navigation"]),
                )
            elif message["frame"] == frame:
                transform = np.eye(4)
            else:
                if raw is None or message["frame"] != raw["navigation_frame"]:
                    raise ValueError("pad navigation frame unavailable")
                selected = authority_for_frame(raw, frame)
                transform = np.linalg.solve(
                    np.asarray(selected["T_component_navigation"]),
                    np.asarray(raw["T_component_navigation"]),
                )
            for zone in message["zones"]:
                point = transform @ np.array([*zone["center"], 1.0])
                projected.append((*map(float, point[:3]), zone["radius_m"]))
        except (KeyError, TypeError, ValueError, np.linalg.LinAlgError):
            projected = []
        return projected

    def robot_inside(self):
        read = getattr(self.bridge, "_route_progress_pose", None)
        try:
            pose = read(self.frame) if callable(read) else None
            x, y = float(pose["x"]), float(pose["y"])
        except (KeyError, TypeError, ValueError):
            return False
        return any(math.hypot(x - cx, y - cy) <= r for cx, cy, _, r in self.projection)
