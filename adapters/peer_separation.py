"""Stop a route before the robot meets a peer; nothing here imports ROS.

Endpoint reservations (``adapters.peer_coordination``) do not reserve the
corridor between two endpoints, and MGG pins peer bodies once per planning
request. Run 12 (sim ~716 s): Scout robot_2 and Spot robot_3 held leases
~50 m apart on routes through one corridor and met head-on; ground truth
then keeps them 0.86 m apart, their half-length sum, while Scout is pushed
backwards.

While a FollowPath goal executes, ``PeerSeparationMonitor`` predicts contact
with the fresh peer poses peer coordination already receives. Over a horizon
of the peer pose's age, the watchdog latency and this robot's stopping time
(speed / ``brake_decel_mps2``), it moves the robot along the rest of its path
at its current speed and each peer, first from its stale pose to now, at the
velocity of its recent poses. A peer whose velocity is not known yet (a
single pose) is taken as stationary, and its pose age times
``peer_max_speed_mps`` is added to the required gap. When the predicted
minimum centre distance falls below the required gap and more than
``CLOSING_TOLERANCE_M`` below the current one, or at all below the current
one and below both half-lengths, the bridge cancels the
goal with a zero Twist and records ``PeerYield.reason()`` as the goal's
failure. It never reverses. A route passing a parked peer at a safe distance,
or leaving a staged one, is not stopped.

The required gap is both half-lengths (the long axis: conservative across
the width) plus a margin of at most ``margin_m``, and no more than MGG's own
peer clearance for this robot (``pin_clearance_m``: its peer disc plus half
its planning box) leaves over those half-lengths, less
``PIN_CLEARANCE_TOLERANCE_M``. A route MGG admits past a standing peer is
therefore not stopped, and replanned into the same stop, until the movement
budget runs out. ``stop_distance_m``, when configured, replaces the gap.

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

DEFAULT_GAP_MARGIN_M = 0.1
# Of MGG's peer clearance, what the stopping gap leaves to a route MGG admits
# at exactly that clearance (tracking error, pose rounding).
PIN_CLEARANCE_TOLERANCE_M = 0.02
# Inside the required gap, a route stops only if it brings the robot this
# much closer than it already is (MGG's sweep rule admits motion that does
# not bring the body closer). Below the half-length sum any approach stops.
CLOSING_TOLERANCE_M = 0.02
# Conservative until the simulated platforms' braking after a cancelled goal
# is measured; run 13 logs the predicted gap and horizon at every yield.
DEFAULT_BRAKE_DECEL_MPS2 = 0.5
# From a pose sample to the cancelled goal: the 20 Hz watchdog period and
# the cancellation itself.
DEFAULT_LATENCY_S = 0.1
# Nav2's max_vel_x for every simulated ground platform
# (swarmdeck_nav/config/nav2_params.yaml). It bounds a peer of unknown
# velocity, and is the least speed the robot itself is predicted at: from a
# standstill odometry shows no speed for 0.2 s, while the robot may already
# be accelerating toward a peer.
DEFAULT_PEER_MAX_SPEED_MPS = 0.6
DEFAULT_YIELD_HOLD_S = 2.0
# Peer coordination drops a peer's pose after the same interval.
PEER_FRESH_S = 3.0
# Velocities come from two samples at least this far apart, within the
# history kept. Peer poses arrive about every 0.5 s, odometry at 10 Hz.
VELOCITY_MIN_DT_S = 0.2
HISTORY_S = 1.5
PREDICTION_STEP_S = 0.05
REASON_PATTERN = re.compile(r"\byielding to peer ([A-Za-z0-9_./-]+)")


@dataclass(frozen=True)
class PeerYield:
    """Why the route stops for ``peer_id``."""

    peer_id: str
    predicted_gap_m: float
    required_gap_m: float
    current_gap_m: float
    horizon_s: float
    pose_age_s: float
    speed_mps: float

    def reason(self) -> str:
        """The goal's failure reason; ``is_peer_yield`` matches it."""
        return (
            f"yielding to peer {self.peer_id} (predicted gap "
            f"{self.predicted_gap_m:.2f} m < {self.required_gap_m:.2f} m within "
            f"horizon {self.horizon_s:.2f} s; now {self.current_gap_m:.2f} m, "
            f"pose age {self.pose_age_s:.2f} s, speed {self.speed_mps:.2f} m/s)"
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
    watchdog), also between routes, so the robot's and the peers' pose
    histories are ready when a route starts. ``half_length_m`` is this
    robot's; ``peer_half_lengths_m`` maps peer ids to theirs, and an unknown
    peer counts as the longest known. ``pin_clearance_m`` is MGG's clearance
    between this robot's route and a peer's centre; it bounds the margin.
    ``stop_distance_m``, when given, replaces the required gap for every peer.
    """

    def __init__(
        self,
        half_length_m: float,
        peer_half_lengths_m: dict | None = None,
        stop_distance_m: float | None = None,
        margin_m: float = DEFAULT_GAP_MARGIN_M,
        brake_decel_mps2: float = DEFAULT_BRAKE_DECEL_MPS2,
        latency_s: float = DEFAULT_LATENCY_S,
        peer_max_speed_mps: float = DEFAULT_PEER_MAX_SPEED_MPS,
        pin_clearance_m: float | None = None,
    ):
        self.half_length_m = max(0.0, float(half_length_m))
        self.peer_half_lengths_m = {
            str(robot): max(0.0, float(half))
            for robot, half in (peer_half_lengths_m or {}).items()
        }
        self.fixed_gap_m = _positive(stop_distance_m, None)
        self.margin_m = max(0.0, _finite(margin_m, DEFAULT_GAP_MARGIN_M))
        self.pin_clearance_m = _positive(pin_clearance_m, None)
        self.brake_decel_mps2 = _positive(brake_decel_mps2, DEFAULT_BRAKE_DECEL_MPS2)
        self.latency_s = max(0.0, _finite(latency_s, DEFAULT_LATENCY_S))
        self.peer_max_speed_mps = max(
            0.0, _finite(peer_max_speed_mps, DEFAULT_PEER_MAX_SPEED_MPS)
        )
        self._own = deque()
        self._peers: dict[str, deque] = {}
        self._path = None
        self._points: tuple = ()
        self._cumulative: tuple = ()
        self._progress = None

    def contact_m(self, peer_id) -> float:
        """Both half-lengths: the physical floor (long axis, conservative)."""
        longest = max([self.half_length_m, *self.peer_half_lengths_m.values()])
        return self.half_length_m + self.peer_half_lengths_m.get(str(peer_id), longest)

    def required_gap_m(self, peer_id) -> float:
        """Centre distance that must remain: both half-lengths plus a margin.

        The margin is ``margin_m`` at most, and at most what MGG's peer
        clearance leaves over the half-lengths, less the tolerance; never
        negative.
        """
        if self.fixed_gap_m is not None:
            return self.fixed_gap_m
        contact = self.contact_m(peer_id)
        margin = self.margin_m
        if self.pin_clearance_m is not None:
            available = self.pin_clearance_m - contact - PIN_CLEARANCE_TOLERANCE_M
            margin = min(margin, max(0.0, available))
        return contact + margin

    def observe(self, now, pose, peers, *, path=None, active=True):
        """A ``PeerYield`` for the peer predicted to come closest, or None.

        ``pose`` is the robot's odometry pose ({x, y[, yaw]}) in the frame of
        the ``peers`` mapping (peer id -> (x, y, received_at)); ``path``, if
        given, is the executing route in that same frame. Peers received more
        than ``PEER_FRESH_S`` before ``now`` are ignored.
        """
        here = _xy(pose)
        if here is None:
            return None
        velocity = self._record_own(now, here)
        self._record_peers(now, peers)
        if not active:
            self._path, self._points, self._progress = None, (), None
            return None
        speed = math.hypot(*velocity) if velocity is not None else 0.0
        predicted_speed = max(speed, self.peer_max_speed_mps)
        own_at = self._own_prediction(here, pose, path, predicted_speed)
        stopping_s = self.latency_s + predicted_speed / self.brake_decel_mps2
        worst = None
        for robot, samples in self._peers.items():
            x, y, seen = samples[-1]
            age = max(0.0, now - seen)
            required = self.required_gap_m(robot)
            contact = self.contact_m(robot)
            peer_velocity = _velocity(samples)
            if peer_velocity is None:
                peer_velocity = (0.0, 0.0)
                required += age * self.peer_max_speed_mps
            vx, vy = peer_velocity
            peer_now = (x + vx * age, y + vy * age)
            current = math.dist(here, peer_now)
            horizon = age + stopping_s
            predicted = current
            steps = max(1, math.ceil(horizon / PREDICTION_STEP_S))
            for step in range(1, steps + 1):
                t = horizon * step / steps
                own = own_at(t)
                predicted = min(
                    predicted,
                    math.dist(own, (peer_now[0] + vx * t, peer_now[1] + vy * t)),
                )
            closing = predicted < current - CLOSING_TOLERANCE_M
            into_contact = predicted < contact and predicted < current - 1e-9
            if not ((predicted < required and closing) or into_contact):
                continue
            verdict = PeerYield(
                robot, predicted, required, current, horizon, age, speed
            )
            if worst is None or (
                verdict.predicted_gap_m - verdict.required_gap_m
                < worst.predicted_gap_m - worst.required_gap_m
            ):
                worst = verdict
        return worst

    def _record_own(self, now, here):
        samples = self._own
        if not samples or samples[-1][0] < now:
            samples.append((now, *here))
        while len(samples) > 1 and now - samples[0][0] > HISTORY_S:
            samples.popleft()
        return _velocity([(x, y, at) for at, x, y in samples])

    def _record_peers(self, now, peers):
        fresh = set()
        for robot, value in dict(peers or {}).items():
            there = _xy(value)
            try:
                seen = float(value[2])
            except (IndexError, TypeError, ValueError):
                continue
            if there is None or not math.isfinite(seen) or now - seen > PEER_FRESH_S:
                continue
            robot = str(robot)
            fresh.add(robot)
            samples = self._peers.setdefault(robot, deque())
            if not samples or seen > samples[-1][2]:
                samples.append((*there, seen))
            while len(samples) > 1 and seen - samples[0][2] > HISTORY_S:
                samples.popleft()
        for robot in list(self._peers):
            if robot not in fresh:
                del self._peers[robot]

    def _own_prediction(self, here, pose, path, speed):
        """Where the robot is ``t`` s from now at ``speed``, as a function.

        Along the rest of the path when it is usable, keeping the robot's
        offset from it; otherwise straight along the heading; otherwise still.
        """
        if path is not None and path is not self._path:
            self._path, self._points, self._progress = path, route_points(path), None
            cumulative = [0.0]
            for a, b in zip(self._points, self._points[1:]):
                cumulative.append(cumulative[-1] + math.dist(a, b))
            self._cumulative = tuple(cumulative)
        if path is not None and len(self._points) >= 2:
            self._progress = advance_route_progress(self._points, here, self._progress)
        if path is not None and self._progress is not None:
            start = self._progress.distance_m
            origin = self._point_at(start)
            offset = (here[0] - origin[0], here[1] - origin[1])

            def along_path(t):
                point = self._point_at(start + speed * t)
                return (point[0] + offset[0], point[1] + offset[1])

            return along_path
        try:
            yaw = float(pose["yaw"])
        except (KeyError, TypeError, ValueError):
            yaw = math.nan
        if not math.isfinite(yaw):
            return lambda t: here
        c, s = math.cos(yaw), math.sin(yaw)
        return lambda t: (here[0] + c * speed * t, here[1] + s * speed * t)

    def _point_at(self, distance):
        """The path point ``distance`` metres along it, clamped to its ends."""
        points, cumulative = self._points, self._cumulative
        if distance <= 0.0:
            return points[0]
        for index in range(len(points) - 1):
            if cumulative[index + 1] >= distance:
                a, b = points[index], points[index + 1]
                length = cumulative[index + 1] - cumulative[index]
                fraction = (distance - cumulative[index]) / length if length else 1.0
                return (
                    a[0] + fraction * (b[0] - a[0]),
                    a[1] + fraction * (b[1] - a[1]),
                )
        return points[-1]


def _velocity(samples):
    """(vx, vy) from the newest sample and the newest one VELOCITY_MIN_DT_S
    older, as (x, y, at) tuples; None without two such samples."""
    if len(samples) < 2:
        return None
    x1, y1, t1 = samples[-1]
    for x0, y0, t0 in reversed(list(samples)[:-1]):
        if t1 - t0 >= VELOCITY_MIN_DT_S:
            return ((x1 - x0) / (t1 - t0), (y1 - y0) / (t1 - t0))
    return None


def _finite(value, default):
    try:
        parsed = float(value)
    except (TypeError, ValueError, OverflowError):
        return default
    return parsed if math.isfinite(parsed) else default


def _positive(value, default):
    parsed = _finite(value, math.nan) if value is not None else math.nan
    return parsed if math.isfinite(parsed) and parsed > 0 else default
