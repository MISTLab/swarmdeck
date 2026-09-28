"""Stop a route before the robot meets a peer; nothing here imports ROS.

Endpoint reservations (``adapters.peer_coordination``) do not reserve the
corridor between two endpoints, and MGG pins peer bodies once per planning
request. Run 12 (sim ~716 s): Scout robot_2 and Spot robot_3 held leases
~50 m apart on routes through one corridor and met head-on; ground truth
then keeps them 0.86 m apart, their half-length sum, while Scout is pushed
backwards.

While a FollowPath goal executes, ``PeerSeparationMonitor`` compares the
robot with the fresh peer poses peer coordination already receives. A peer
within the stop distance (both half-lengths plus ``DEFAULT_STOP_MARGIN_M``)
that is closing the gap, or that stands ahead within
``AHEAD_HALF_ANGLE_DEG`` of the direction of travel along the path, stops the
route: the bridge cancels the goal with a zero Twist and records
``PeerYield.reason()`` as the goal's failure. It never reverses.

Planners treat that reason as a recoverable wait: they hold the robot for
``peer_yield_hold_s`` and then request a fresh plan, which MGG routes around
the peer's pinned body or answers blocked. When two robots yield to each
other, the one with the lower robot id holds twice as long, so the other
replans first. Every yield counts against the planner's movement budget.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import re

from adapters.route_progress import advance_route_progress, route_points

DEFAULT_STOP_MARGIN_M = 0.5
DEFAULT_YIELD_HOLD_S = 2.0
# Peer coordination drops a peer's pose after the same interval.
PEER_FRESH_S = 3.0
AHEAD_HALF_ANGLE_DEG = 60.0
# How far along the path the direction of travel is taken, metres.
LOOKAHEAD_M = 1.0
# The gap is closing when it shrank by CLOSING_MIN_M against the oldest
# sample of the last CLOSING_WINDOW_S that is at least CLOSING_MIN_AGE_S old.
# Peer poses arrive about every 0.5 s, so the window spans at least one.
CLOSING_WINDOW_S = 1.0
CLOSING_MIN_AGE_S = 0.1
CLOSING_MIN_M = 0.02
REASON_PATTERN = re.compile(r"\byielding to peer ([A-Za-z0-9_./-]+)")


@dataclass(frozen=True)
class PeerYield:
    """Why the route stops for ``peer_id``."""

    peer_id: str
    distance_m: float
    stop_distance_m: float
    closing: bool
    ahead: bool

    def reason(self) -> str:
        """The goal's failure reason; ``is_peer_yield`` matches it."""
        why = " and ".join(
            word
            for word, on in (("ahead", self.ahead), ("closing", self.closing))
            if on
        )
        return (
            f"yielding to peer {self.peer_id} ({self.distance_m:.2f} m, {why}; "
            f"stop distance {self.stop_distance_m:.2f} m)"
        )


def is_peer_yield(reason) -> bool:
    return isinstance(reason, str) and REASON_PATTERN.search(reason) is not None


def yielded_peer(reason) -> str | None:
    match = REASON_PATTERN.search(reason) if isinstance(reason, str) else None
    return match.group(1) if match else None


def robot_id_order(robot_id) -> tuple:
    """Natural order of robot ids: robot_9 before robot_10."""
    return tuple(
        (0, int(part), "") if part.isdigit() else (1, 0, part)
        for part in re.split(r"(\d+)", str(robot_id))
        if part
    )


def peer_yield_hold_s(own_id, peer_id, hold_s=DEFAULT_YIELD_HOLD_S) -> float:
    """How long a yielding robot stands before it asks for a fresh plan.

    Deadlock avoidance without messages: if both robots yield to each other,
    the lower robot id holds twice as long, so the other replans first.
    """
    hold = max(0.0, float(hold_s))
    if peer_id is None:
        return hold
    return 2.0 * hold if robot_id_order(own_id) < robot_id_order(peer_id) else hold


def _xy(pose):
    try:
        if isinstance(pose, dict):
            x, y = float(pose["x"]), float(pose["y"])
        else:
            x, y = float(pose[0]), float(pose[1])
    except (KeyError, IndexError, TypeError, ValueError):
        return None
    return (x, y) if math.isfinite(x) and math.isfinite(y) else None


class PeerSeparationMonitor:
    """Decides, one observation at a time, whether to stop for a peer.

    ``observe`` is called periodically (the simulation bridge's 20 Hz
    watchdog), also between routes, so the gap history is ready when a route
    starts. ``half_length_m`` is this robot's; ``peer_half_lengths_m`` maps
    peer ids to theirs, and an unknown peer counts as the longest known.
    ``stop_distance_m``, when given, replaces the per-peer default.
    """

    def __init__(
        self,
        half_length_m: float,
        peer_half_lengths_m: dict | None = None,
        stop_distance_m: float | None = None,
        margin_m: float = DEFAULT_STOP_MARGIN_M,
    ):
        self.half_length_m = max(0.0, float(half_length_m))
        self.peer_half_lengths_m = {
            str(robot): max(0.0, float(half))
            for robot, half in (peer_half_lengths_m or {}).items()
        }
        fixed = None if stop_distance_m is None else float(stop_distance_m)
        self.fixed_stop_distance_m = (
            fixed if fixed is not None and math.isfinite(fixed) and fixed > 0 else None
        )
        self.margin_m = max(0.0, float(margin_m))
        self._gaps: dict[str, deque] = {}
        self._path = None
        self._points: tuple = ()
        self._progress = None

    def stop_distance_m(self, peer_id) -> float:
        if self.fixed_stop_distance_m is not None:
            return self.fixed_stop_distance_m
        longest = max([self.half_length_m, *self.peer_half_lengths_m.values()])
        peer = self.peer_half_lengths_m.get(str(peer_id), longest)
        return self.half_length_m + peer + self.margin_m

    def observe(self, now, pose, peers, *, path=None, active=True):
        """A ``PeerYield`` for the nearest peer to stop for, or None.

        ``pose`` is the robot's pose ({x, y[, yaw]}) in the frame of the
        ``peers`` mapping (peer id -> (x, y, received_at)); ``path``, if
        given, is the executing route in that same frame. Peers received more
        than ``PEER_FRESH_S`` before ``now`` are ignored.
        """
        here = _xy(pose)
        if here is None:
            return None
        fresh = {}
        for robot, value in dict(peers or {}).items():
            there = _xy(value)
            try:
                seen = float(value[2])
            except (IndexError, TypeError, ValueError):
                continue
            if there is None or not math.isfinite(seen) or now - seen > PEER_FRESH_S:
                continue
            fresh[str(robot)] = there
        closing = self._record_gaps(now, here, fresh)
        if not active:
            self._path, self._points, self._progress = None, (), None
            return None
        heading = self._direction_of_travel(here, pose, path)
        best = None
        for robot, there in fresh.items():
            distance = math.dist(here, there)
            stop = self.stop_distance_m(robot)
            if distance > stop:
                continue
            ahead = False
            if heading is not None and distance > 1e-6:
                bearing = math.atan2(there[1] - here[1], there[0] - here[0])
                offset = abs((bearing - heading + math.pi) % (2.0 * math.pi) - math.pi)
                ahead = offset <= math.radians(AHEAD_HALF_ANGLE_DEG)
            if not (ahead or closing.get(robot, False)):
                continue
            if best is None or distance < best.distance_m:
                best = PeerYield(
                    robot, distance, stop, closing.get(robot, False), ahead
                )
        return best

    def _record_gaps(self, now, here, fresh):
        closing = {}
        for robot in list(self._gaps):
            if robot not in fresh:
                del self._gaps[robot]
        for robot, there in fresh.items():
            distance = math.dist(here, there)
            samples = self._gaps.setdefault(robot, deque())
            while samples and now - samples[0][0] > CLOSING_WINDOW_S:
                samples.popleft()
            reference = next(
                (gap for at, gap in samples if now - at >= CLOSING_MIN_AGE_S), None
            )
            closing[robot] = (
                reference is not None and reference - distance >= CLOSING_MIN_M
            )
            samples.append((now, distance))
        return closing

    def _direction_of_travel(self, here, pose, path):
        """Towards the point LOOKAHEAD_M further along the path; else heading."""
        if path is not None and path is not self._path:
            self._path, self._points, self._progress = path, route_points(path), None
        if path is not None and len(self._points) >= 2:
            self._progress = advance_route_progress(self._points, here, self._progress)
            direction = self._path_direction(here)
            if direction is not None:
                return direction
        try:
            yaw = float(pose["yaw"])
        except (KeyError, TypeError, ValueError):
            return None
        return yaw if math.isfinite(yaw) else None

    def _path_direction(self, here):
        progress = self._progress
        if progress is None:
            return None
        points = self._points
        target = progress.distance_m + LOOKAHEAD_M
        travelled = 0.0
        for index, (a, b) in enumerate(zip(points, points[1:])):
            length = math.dist(a, b)
            if index >= progress.index and travelled + length >= target:
                fraction = (target - travelled) / length if length > 0 else 1.0
                point = (
                    a[0] + fraction * (b[0] - a[0]),
                    a[1] + fraction * (b[1] - a[1]),
                )
                break
            travelled += length
        else:
            point = points[-1]
        if math.dist(here, point) > 0.05:
            return math.atan2(point[1] - here[1], point[0] - here[0])
        index = min(progress.index, len(points) - 2)
        a, b = points[index], points[index + 1]
        return math.atan2(b[1] - a[1], b[0] - a[0])
