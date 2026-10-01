"""Geometry-wedged sites of a ground robot, remembered for its own MGG.

drone-r3 robot_2 (S:829-872): three "Failed to make progress" failures within
5 cm of (24.6, -21.5). MGG sent a 19-, a 20- and a 40-pose path through the
same place each time (M:1450, 1506, 1581), until the movement budget ran out.

A second physical no-progress failure within WEDGE_SITE_RADIUS_M of an
earlier one, and within WEDGE_SITE_WINDOW_S of it, marks a wedge. A wedge
excludes the site from this robot's own exploration through
``scouting_exclusions`` (adapters/scouting_exclusions.py). The exclusion is a
disc of WEDGE_EXCLUSION_REACH_M centre-line reach, WEDGE_EXCLUSION_AHEAD_M
ahead of the base, where the geometry it pushed against lies. It lasts
WEDGE_EXCLUSION_TTL_S, at most WEDGE_EXCLUSION_MAX per robot.

Supervisor ruling (ground-escape D3) on what a wedge is not:
- It is never a fleet terrain zone. Wedges are body-specific (a Spot passes
  where a Bunker sticks), and a 1.5 m disc closes a tunnel for everyone.
- It is never shared with another robot.
- Operator goals and RETURN_HOME ignore it; MGG applies scouting exclusions to
  exploration only.

ROS-free: exploration feeds ``failed`` and publishes the exclusion.
"""

from __future__ import annotations

import math

WEDGE_SITE_RADIUS_M = 1.0
WEDGE_SITE_WINDOW_S = 300.0
WEDGE_EXCLUSION_REACH_M = 1.0
WEDGE_EXCLUSION_AHEAD_M = 0.5
WEDGE_EXCLUSION_TTL_S = 300.0
WEDGE_EXCLUSION_MAX = 3
# Failures remembered at once; older ones are forgotten first.
WEDGE_SITE_MEMORY = 16
# Robot types that fly: their EGO "no progress" is no ground wedge.
AERIAL_ROBOT_TYPES = ("drone", "iridia_drone")


class WedgeSites:
    """Recent physical no-progress failures of one robot, by place."""

    def __init__(self):
        # (at, x, y) of each remembered failure, oldest first.
        self.recent: list[tuple[float, float, float]] = []

    def failed(self, now, x, y) -> bool:
        """Record a failure at (x, y); True when it makes that site a wedge.

        A wedge consumes the failures it was made of, so the next one there
        starts a new count.
        """
        now, here = float(now), (float(x), float(y))
        self.recent = [
            (at, *xy) for at, *xy in self.recent if now - at <= WEDGE_SITE_WINDOW_S
        ]
        near = [
            entry
            for entry in self.recent
            if math.dist(entry[1:], here) <= WEDGE_SITE_RADIUS_M
        ]
        if near:
            self.recent = [entry for entry in self.recent if entry not in near]
            return True
        self.recent = [*self.recent, (now, *here)][-WEDGE_SITE_MEMORY:]
        return False


def wedge_exclusion_centre(pose) -> tuple[float, float, float] | None:
    """Where a wedge's exclusion goes: ahead of the base along its heading.

    Under the base when the pose has no heading; None without a position.
    """
    try:
        x, y, z = float(pose["x"]), float(pose["y"]), float(pose.get("z", 0.0))
    except (KeyError, TypeError, ValueError, AttributeError):
        return None
    if not all(math.isfinite(v) for v in (x, y, z)):
        return None
    yaw = pose.get("yaw")
    try:
        yaw = float(yaw)
    except (TypeError, ValueError):
        yaw = math.nan
    if math.isfinite(yaw):
        x += WEDGE_EXCLUSION_AHEAD_M * math.cos(yaw)
        y += WEDGE_EXCLUSION_AHEAD_M * math.sin(yaw)
    return (x, y, z)
