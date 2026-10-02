"""A robot's own failed sites, applied by its MGG to exploration ONLY.

The drone's occupied-start sites (drone_bridge) and a ground robot's
geometry-wedged sites (adapters/wedge_sites.py, ground-escape D3) both go
here: per robot, never shared with another, never a fleet terrain zone.

/<drone>/mgg/scouting_exclusions is a full-set PoseArray in the planning
frame: position.x/y = centre, position.z = centre-line reach (not altitude).
MGG must ignore this set for NAVIGATE and RETURN_HOME. Exploration may depart
an enclosing disc with nondecreasing XY radius, never re-entering; targets must
be outside all discs. Static geometry and EGO still enforce physical safety.
Do not put these on
no_go_discs: that topic's pad exclusions intentionally apply to all routes.
XY-only discs also exclude overflight/other levels until producer-owned expiry.
"""

import math
import threading
import time

from adapters.mapping_authority import planning_frame

FAILED_SITE_MAX = 16
FAILED_SITE_REACH_M = 0.75
# Leave a timer period of headroom to meet the <=1 s publication cadence.
REFRESH_S = 0.8
# Time to obtain and admit a replacement after the last local disc expires.
SCOUTING_REPLAN_GRACE_S = 15.0


def shared_scouting_exclusions(bridge):
    existing = getattr(bridge, "_scouting_exclusions", None)
    if existing is None:
        existing = bridge._scouting_exclusions = ScoutingExclusions(bridge)
    return existing


class ScoutingExclusions:
    def __init__(self, bridge):
        self.bridge = bridge
        self.frame = planning_frame(bridge)
        self.clock = time.monotonic
        self.lock = threading.RLock()
        self.sites = ()
        self.publisher = None
        self.timer = None
        self.last_set = None
        self.last_at = 0.0
        self.publications = 0
        self.revision = 0
        self.replan_until = 0.0
        if getattr(bridge, "robot_type", None) in ("drone", "iridia_drone"):
            self.timer = bridge.node.create_timer(0.2, self.tick)
            self.tick()  # A restarted producer withdraws its old set immediately.

    def record_failed_site(self, point, reach, frame, ttl_s, limit=FAILED_SITE_MAX):
        """Exclude a disc round ``point`` for ``ttl_s``; the oldest go first
        beyond ``limit`` sites. False in another frame than the planning one."""
        if str(frame).lstrip("/") != self.frame.lstrip("/"):
            return False
        with self.lock:
            now = self.clock()
            disc = (*map(float, point), float(reach))
            live = tuple(
                (d, until) for d, until in self.sites if until > now and d != disc
            )
            self.sites = (*live, (disc, now + ttl_s))[-max(1, int(limit)) :]
            self.replan_until = (
                max(until for _, until in self.sites) + SCOUTING_REPLAN_GRACE_S
            )
            if self.timer is None:
                self.timer = self.bridge.node.create_timer(0.2, self.tick)
            self.tick()
        return True

    def replan_state(self):
        """Published set revision and its bounded replacement-path deadline."""
        with self.lock:
            return self.revision, self.replan_until

    def live_sites(self):
        """The (x, y, z, reach) discs in force now, planning frame."""
        with self.lock:
            now = self.clock()
            return tuple(d for d, until in self.sites if until > now)

    def expiries_near(self, x, y):
        """Seconds left on each disc in force that (x, y) stands within."""
        with self.lock:
            now = self.clock()
            return [
                until - now
                for (cx, cy, _z, reach), until in self.sites
                if until > now and math.hypot(x - cx, y - cy) <= reach
            ]

    def clear_failed_sites(self):
        with self.lock:
            self.sites = ()
            # No publisher is necessary until this drone has had a failure.
            if self.publisher is not None:
                self.tick()

    def tick(self):
        with self.lock:
            now = self.clock()
            self.sites = tuple((d, until) for d, until in self.sites if until > now)
            current = tuple(d for d, _ in self.sites)
            if current == self.last_set and now - self.last_at < REFRESH_S:
                return
            from geometry_msgs.msg import Pose, PoseArray
            from rclpy.qos import QoSProfile, DurabilityPolicy

            if self.publisher is None:
                self.publisher = self.bridge.node.create_publisher(
                    PoseArray,
                    f"/{self.bridge.id}/mgg/scouting_exclusions",
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )
            output = PoseArray()
            output.header.frame_id = self.frame
            for x, y, _z, reach in current:
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = x, y, reach
                pose.orientation.w = 1.0
                output.poses.append(pose)
            self.publisher.publish(output)
            if current != self.last_set:
                self.revision += 1
                if self.last_set is not None:
                    expiry = max((until for _, until in self.sites), default=now)
                    self.replan_until = expiry + SCOUTING_REPLAN_GRACE_S
                elif current:
                    self.replan_until = (
                        max(until for _, until in self.sites) + SCOUTING_REPLAN_GRACE_S
                    )
            self.publications += 1
            self.last_set, self.last_at = current, now
