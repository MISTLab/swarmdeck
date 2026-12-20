"""Stop a route before the robot meets a peer, and say which of two robots
in each other's way gives way; nothing here imports ROS.

MGG's local planner sees another robot only as what the lidar returns from
it: an obstacle that is routed round where it stands, with nothing said
about where it is going. Run 12 (sim ~716 s): Scout robot_2 and Spot robot_3
drove routes through one corridor and met head-on; ground truth then keeps
them 0.86 m apart, their half-length sum, while Scout is pushed backwards.

While a FollowPath goal executes, ``PeerSeparationMonitor`` predicts contact
with the fresh peer poses peer coordination already receives. Over a horizon
of the peer pose's age, the watchdog latency and this robot's stopping time
(speed / ``brake_decel_mps2``), it moves the robot along the rest of its path
at its current speed and each peer, first from its stale pose to now, at the
velocity of its recent poses. A peer whose velocity is not known yet (a
single pose) is taken as stationary, and its pose age times
``max_speed_mps`` is added to the required gap. The robot itself is
predicted at ``max_speed_mps`` at least: from a standstill its odometry shows
no speed for 0.2 s, while it may already be accelerating toward a peer. When
the predicted
minimum centre distance falls below the required gap and more than
``CLOSING_TOLERANCE_M`` below the current one, or at all below the current
one and below both half-lengths, the bridge cancels the
goal with a zero Twist and records ``PeerYield.reason()`` as the goal's
failure. It never reverses. A route passing a parked peer at a safe distance,
or leaving a staged one, is not stopped.

The required gap is both half-lengths (the long axis: conservative across
the width) plus ``margin_m``. ``stop_distance_m``, when configured, replaces
the gap.

Departures from rest close to a peer need more than a nominal prediction:
two robots that start together, each trusting the other to stand still, can
both turn into the same space before either sees the other move (review r2).
A peer is in the close zone while the age-corrected distance is below the
required gap plus ``close_band_m``, the distance a peer starting from rest
closes before this robot sees it and stops: v_max (publication period +
latency) + v_max^2 / (2 a_brake). A robot departing from rest (its measured
speed below ``STATIONARY_SPEED_MPS``) with a peer in that zone:

- as the higher robot id, relies on the peer's stationary prediction only if
  its velocity is known from two poses, its newest pose is at most one
  publication period old, and it stands still; otherwise any predicted
  minimum below the required gap stops it;
- as the lower robot id, waits its turn (``waiting for peer <id> to
  depart``) until the peer has stood still for ``settle_s`` since the latest
  of: the start of that stillness, the first tick this robot wanted to leave
  with the peer in the zone, and the last time a peer with a still higher id
  stood in the peer's own close zone (stillness while the peer waits its own
  turn says nothing about it staying put). That intent is forgotten when the
  peer leaves the zone, or after ``INTENT_MEMORY_S`` without an active route.
  Planners hold on such a wait and replan without counting it against the
  movement budget, up to their ``peer_priority_wait_max_s``.

A robot already moving is not held; the prediction applies as above. The
physical floor (never closer below both half-lengths) is absolute, except
on a certified route.

A certified route (exploration v2: a local path MGG certified against this
robot's own map, where a peer's observed body is an ordinary obstacle, with
no peer disc) is not stopped for a peer standing still: velocity known from
two poses, below ``STATIONARY_SPEED_MPS``, its newest pose at most one
publication period old. MGG's body sweep already keeps the route off that
peer, and the half-length sum, conservative across the width, refused
routes MGG had certified 1.06-1.16 m from a parked Bunker (p1a-acc-2
robot_3, until its recovery ran out), nor held by departure priority for
it: a parked higher id would otherwise hold a lower id for as long as
another parked peer keeps refreshing its gating. A moving or approaching
peer, or one whose velocity is not known, still stops it, and departure
priority still applies to it.

Aerial peers (``aerial_peer_ids``) are not watched at all: they neither
stop the route nor take part in departure priority. Peer poses are 2-D and
carry no flight state, so a drone flying over or beside the route would read
as a peer in the way whether it is airborne or landed; a flying drone keeps
clear of the ground robots itself.

Planners treat that reason as a recoverable wait: they hold the robot for
``peer_yield_hold_s`` and then take a fresh plan, which MGG routes around
the peer's observed body or answers blocked. When two robots stop for each
other, the one with the lower robot id holds twice as long, so the other
replans first. A yield is no movement attempt: it counts against the
planner's own peer-stop bounds (``peer_yield_max_consecutive``,
``peer_yield_max_total``).

Giving way (``robot_to_give_way_to``). Two robots that meet where only one
fits each see a closed tunnel, and neither stop above opens it. The robot
with the higher id gives way: once it has stood with no way on for
``GIVE_WAY_AFTER_S`` with a robot of lower id in front of it within
``GIVE_WAY_RANGE_M``, the local executor reports it BLOCKED, and MGG backs it
out along its own track (three body lengths, or to the first place it can
turn), exactly as for a robot that did not move as commanded. It gives way
again each time that robot has come on ``GIVE_WAY_AGAIN_M``, so it is pushed
back to where the other finds room to pass it; a robot that stands for
another reason is given way to once. The lower id waits and drives on.

Waiting on a route (``robot_in_front``). A ground robot's Navigate or Return
Home fails once its planner has had no way on for 10 s with the robot
standing (adapters/local_execution.py ``NO_WAY_ON_S``); that is for ways that
will not change. Those 10 s do not run while another ground robot, of any
id, is within ``GIVE_WAY_RANGE_M`` in front of it: that robot may move, and
the lower id must wait out a back-out that can take longer. The 120 s idle
limit still ends the route.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import re

from adapters.route_progress import advance_route_progress, route_points

DEFAULT_GAP_MARGIN_M = 0.1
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
DEFAULT_YIELD_HOLD_S = 2.0
# Per goal, how long a robot may wait its turn to depart beside higher ids
# before a further wait counts as a movement failure.
DEFAULT_PRIORITY_WAIT_MAX_S = 30.0
# Giving way: a robot of lower id this near (m, centres) in front of a robot
# that has stood with no way on this long (s). 5 m is two robots nose to nose
# (2 m) and how far their reported positions, each from its own drifting map,
# are off while they drive (0.3 to 1.5 m each, fleet6-base-r1; under 0.1 m
# once they have stood a while); 3 s is longer than a blocked spell that
# passes by itself (2.6 s at most, fleet6-base-r1).
GIVE_WAY_RANGE_M = 5.0
GIVE_WAY_AFTER_S = 3.0
# It gives way to the same robot again once that robot has come on this far.
GIVE_WAY_AGAIN_M = 0.5
# Peer coordination drops a peer's pose after the same interval.
PEER_FRESH_S = 3.0
# Velocities come from two samples at least this far apart, within the
# history kept. Peer poses use the 0.2 s exploration timer, odometry 10 Hz.
VELOCITY_MIN_DT_S = 0.2
HISTORY_S = 1.5
PREDICTION_STEP_S = 0.05
# Below this a robot or peer counts as standing still.
STATIONARY_SPEED_MPS = 0.05
# Conservative report-age budget for prediction and stationary admission.
# The 0.2 s publisher leaves room for scheduling and transport jitter.
DEFAULT_PUBLICATION_PERIOD_S = 0.6
# The lower id's wait for a peer to stay put, matching its 4 s yield hold.
DEFAULT_CLOSE_SETTLE_S = 4.0
# How long a departure intent is remembered without an active route: the
# exploration recovery's replacement-path window (controller_replan_deadline_s),
# so a yield, its hold and the replan keep it.
INTENT_MEMORY_S = 15.0
REASON_PATTERN = re.compile(r"\byielding to peer ([A-Za-z0-9_./-]+)")
PRIORITY_PATTERN = re.compile(r"\bwaiting for peer ([A-Za-z0-9_./-]+) to depart\b")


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
    # Seconds of stillness the lower id still waits for, when departure
    # priority, not a predicted gap, stops it (None otherwise).
    priority_wait_s: float | None = None

    def reason(self) -> str:
        """The goal's failure reason: ``is_peer_yield`` matches a stop for
        predicted contact, ``is_priority_wait`` a turn waited."""
        if self.priority_wait_s is not None:
            return (
                f"waiting for peer {self.peer_id} to depart (departure priority: "
                f"waiting {self.priority_wait_s:.1f} s more for the higher id to "
                f"stand still; predicted gap {self.predicted_gap_m:.2f} m, required "
                f"{self.required_gap_m:.2f} m, horizon {self.horizon_s:.2f} s; "
                f"now {self.current_gap_m:.2f} m, pose age {self.pose_age_s:.2f} "
                f"s, speed {self.speed_mps:.2f} m/s)"
            )
        return (
            f"yielding to peer {self.peer_id} (predicted gap "
            f"{self.predicted_gap_m:.2f} m < {self.required_gap_m:.2f} m within "
            f"horizon {self.horizon_s:.2f} s; now {self.current_gap_m:.2f} m, "
            f"pose age {self.pose_age_s:.2f} s, speed {self.speed_mps:.2f} m/s)"
        )


def is_peer_yield(reason) -> bool:
    """A stop for predicted contact: a counted movement failure."""
    return isinstance(reason, str) and REASON_PATTERN.search(reason) is not None


def is_priority_wait(reason) -> bool:
    """A lower id waiting its turn to depart: not a movement failure."""
    return isinstance(reason, str) and PRIORITY_PATTERN.search(reason) is not None


def is_peer_stop(reason) -> bool:
    """Either stop for a peer robot; neither is terrain or stall evidence."""
    return is_peer_yield(reason) or is_priority_wait(reason)


def yielded_peer(reason) -> str | None:
    """The peer a yield or a priority wait names."""
    if not isinstance(reason, str):
        return None
    match = REASON_PATTERN.search(reason) or PRIORITY_PATTERN.search(reason)
    return match.group(1) if match else None


def robot_id_order(robot_id) -> tuple:
    """Natural order of robot ids: robot_9 before robot_10.

    The id string itself breaks ties of the natural key (robot_01 and
    robot_1), so distinct ids are always strictly ordered.
    """
    natural = tuple(
        (0, int(part), "") if part.isdigit() else (1, 0, part)
        for part in re.split(r"(\d+)", str(robot_id))
        if part
    )
    return natural, str(robot_id)


def peer_yield_hold_s(own_id, peer_id, hold_s=DEFAULT_YIELD_HOLD_S) -> float:
    """How long a yielding robot stands before it asks for a fresh plan.

    Deadlock avoidance without messages: if both robots yield to each other,
    the lower robot id holds twice as long, so the other replans first.
    """
    hold = max(0.0, float(hold_s))
    if peer_id is None:
        return hold
    return 2.0 * hold if robot_id_order(own_id) < robot_id_order(peer_id) else hold


def robot_to_give_way_to(
    robot_id, pose, peers, aerial_peer_ids=(), range_m=GIVE_WAY_RANGE_M
):
    """The nearest robot this one gives way to, as ``(peer id, (x, y))``, or
    None: the nearest ground robot in front of it (``robot_in_front``) that
    has a lower id."""
    return robot_in_front(
        pose,
        {
            peer: value
            for peer, value in dict(peers or {}).items()
            if robot_id_order(peer) < robot_id_order(robot_id)
        },
        aerial_peer_ids,
        range_m,
    )


def robot_in_front(pose, peers, aerial_peer_ids=(), range_m=GIVE_WAY_RANGE_M):
    """The nearest ground robot of ``peers`` within ``range_m`` (centres) in
    front of the robot, as far round as abeam, as ``(peer id, (x, y))``, or
    None.

    ``pose`` is the robot's ({x, y, yaw}) in the frame of ``peers`` (peer id
    -> (x, y, ...)), fresh ones only (peer coordination drops the rest).
    Only a robot in front: one behind is not what the robot cannot get past,
    and is where its way back lies.
    """
    here = _xy(pose)
    try:
        yaw = float(pose["yaw"])
    except (KeyError, TypeError, ValueError):
        return None
    if here is None or not math.isfinite(yaw):
        return None
    nearest = None
    for peer, value in dict(peers or {}).items():
        there = _xy(value)
        if there is None or str(peer) in aerial_peer_ids:
            continue
        dx, dy = there[0] - here[0], there[1] - here[1]
        gap = math.hypot(dx, dy)
        if gap > range_m or math.cos(yaw) * dx + math.sin(yaw) * dy < 0.0:
            continue
        if nearest is None or gap < nearest[0]:
            nearest = (gap, str(peer), there)
    return None if nearest is None else nearest[1:]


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
    peer counts as the longest known. ``max_speed_mps`` is the fastest a
    ground robot of this fleet drives, from the platform's own limits (no
    default here: one of 0.6 m/s stayed when the robots went to 1.5 m/s).
    ``stop_distance_m``, when given, replaces the required gap for every peer.
    Peers in ``aerial_peer_ids`` are ignored (see the module docstring).
    """

    def __init__(
        self,
        half_length_m: float,
        peer_half_lengths_m: dict | None = None,
        *,
        max_speed_mps: float,
        stop_distance_m: float | None = None,
        margin_m: float = DEFAULT_GAP_MARGIN_M,
        brake_decel_mps2: float = DEFAULT_BRAKE_DECEL_MPS2,
        latency_s: float = DEFAULT_LATENCY_S,
        robot_id: str | None = None,
        publication_period_s: float = DEFAULT_PUBLICATION_PERIOD_S,
        settle_s: float = DEFAULT_CLOSE_SETTLE_S,
        aerial_peer_ids=None,
    ):
        self.half_length_m = max(0.0, float(half_length_m))
        self.peer_half_lengths_m = {
            str(robot): max(0.0, float(half))
            for robot, half in (peer_half_lengths_m or {}).items()
        }
        self.fixed_gap_m = _positive(stop_distance_m, None)
        self.margin_m = max(0.0, _finite(margin_m, DEFAULT_GAP_MARGIN_M))
        self.brake_decel_mps2 = _positive(brake_decel_mps2, DEFAULT_BRAKE_DECEL_MPS2)
        self.latency_s = max(0.0, _finite(latency_s, DEFAULT_LATENCY_S))
        self.max_speed_mps = _positive(max_speed_mps, None)
        if self.max_speed_mps is None:
            raise ValueError(f"max_speed_mps must be positive: {max_speed_mps!r}")
        self.robot_id = None if robot_id is None else str(robot_id)
        self.publication_period_s = _positive(
            publication_period_s, DEFAULT_PUBLICATION_PERIOD_S
        )
        self.settle_s = max(0.0, _finite(settle_s, DEFAULT_CLOSE_SETTLE_S))
        self.aerial_peer_ids = frozenset(str(robot) for robot in aerial_peer_ids or ())
        v = self.max_speed_mps
        self.close_band_m = v * (self.publication_period_s + self.latency_s) + v * v / (
            2.0 * self.brake_decel_mps2
        )
        self._stationary_since: dict[str, float] = {}
        self._intent_since: dict[str, float] = {}
        # When each peer last had a peer of still higher id in its own close
        # zone, and so may have stood still only to wait its own turn.
        self._gated_at: dict[str, float] = {}
        self._active_at = None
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
        """Centre distance that must remain: both half-lengths plus the
        margin."""
        if self.fixed_gap_m is not None:
            return self.fixed_gap_m
        return self.contact_m(peer_id) + self.margin_m

    def observe(
        self,
        now,
        pose,
        peers,
        *,
        path=None,
        active=True,
        certified_route=False,
        cbf_active=False,
    ):
        """A ``PeerYield`` for the peer predicted to come closest, or None.

        ``pose`` is the robot's odometry pose ({x, y[, yaw]}) in the frame of
        the ``peers`` mapping (peer id -> (x, y, received_at)); ``path``, if
        given, is the executing route in that same frame. Peers received more
        than ``PEER_FRESH_S`` before ``now`` are ignored. With
        ``certified_route``, a peer standing still stops nothing (see the
        module docstring). When ``cbf_active`` is True, continuous reciprocal
        CBF-QP handles nominal avoidance and this monitor acts only as an
        emergency physical-separation backstop.
        """
        here = _xy(pose)
        if here is None:
            return None
        velocity = self._record_own(now, here)
        self._record_peers(now, peers)
        self._record_gating(now)
        if self._active_at is not None and now - self._active_at > INTENT_MEMORY_S:
            self._intent_since.clear()
        if not active:
            self._path, self._points, self._progress = None, (), None
            return None
        self._active_at = now
        speed = math.hypot(*velocity) if velocity is not None else 0.0
        at_rest = speed < STATIONARY_SPEED_MPS
        predicted_speed = max(speed, self.max_speed_mps)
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
                required += age * self.max_speed_mps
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
            still = (
                _velocity(samples) is not None
                and age <= self.publication_period_s + 1e-6
                and math.hypot(vx, vy) < STATIONARY_SPEED_MPS
            )
            if certified_route and still:
                # MGG certified the route around this peer's observed body:
                # neither a yield nor a departure-priority wait.
                continue
            if cbf_active:
                # Reciprocal CBF-QP smoothly steers/slows around moving peers;
                # only emergency-cancel if physical separation drops to the
                # hard floor while still closing.
                emergency_gap = contact + 0.15
                if not (
                    (current <= emergency_gap and closing)
                    or (current <= contact + 0.25 and into_contact)
                ):
                    continue
                stop = True
                wait = None
            else:
                stop = (predicted < required and closing) or into_contact
                wait = None
                if current < required + self.close_band_m:
                    intent = self._intent_since.setdefault(robot, now)
                    if at_rest:
                        if not self._outranks(robot):
                            since = self._stationary_since.get(robot)
                            settled = (
                                None
                                if not still or since is None
                                else max(
                                    since, intent, self._gated_at.get(robot, since)
                                )
                                + self.settle_s
                            )
                            if settled is None or now < settled:
                                wait = (
                                    self.settle_s if settled is None else settled - now
                                )
                        elif not still:
                            stop = stop or predicted < required
                else:
                    self._intent_since.pop(robot, None)
            if stop:
                wait = None  # predicted contact: a yield, not a wait
            elif wait is None:
                continue
            verdict = PeerYield(
                robot, predicted, required, current, horizon, age, speed, wait
            )
            if worst is None or _ranks_before(verdict, worst):
                worst = verdict
        return worst

    def _peer_now(self, robot, now):
        """A peer's newest pose extrapolated to ``now`` at its velocity."""
        x, y, seen = self._peers[robot][-1]
        vx, vy = _velocity(self._peers[robot]) or (0.0, 0.0)
        age = max(0.0, now - seen)
        return x + vx * age, y + vy * age

    def _record_gating(self, now):
        """Note each peer that has a higher-id peer in its own close zone."""
        robots = list(self._peers)
        for peer in robots:
            here = self._peer_now(peer, now)
            for other in robots:
                if robot_id_order(other) <= robot_id_order(peer):
                    continue
                zone = self.pair_contact_m(peer, other) + self.margin_m
                if math.dist(here, self._peer_now(other, now)) < (
                    zone + self.close_band_m
                ):
                    self._gated_at[peer] = now
                    break
        for peer in list(self._gated_at):
            if peer not in self._peers:
                del self._gated_at[peer]

    def pair_contact_m(self, a, b) -> float:
        """Both half-lengths of two peers (unknown ones as the longest)."""
        longest = max([self.half_length_m, *self.peer_half_lengths_m.values()])
        return self.peer_half_lengths_m.get(
            str(a), longest
        ) + self.peer_half_lengths_m.get(str(b), longest)

    def _outranks(self, peer_id) -> bool:
        """Whether this robot has the higher id; without an id, never."""
        return self.robot_id is not None and robot_id_order(
            self.robot_id
        ) > robot_id_order(peer_id)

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
            if robot in self.aerial_peer_ids:
                continue
            fresh.add(robot)
            samples = self._peers.setdefault(robot, deque())
            if not samples or seen > samples[-1][2]:
                samples.append((*there, seen))
                self._update_stillness(robot, samples)
            while len(samples) > 1 and seen - samples[0][2] > HISTORY_S:
                samples.popleft()
        for robot in list(self._peers):
            if robot not in fresh:
                del self._peers[robot]
                self._stationary_since.pop(robot, None)

    def _update_stillness(self, robot, samples):
        """Since when the peer has stood still, from its newest two poses."""
        pair = _velocity_pair(samples)
        if pair is None:
            return
        (vx, vy), since = pair
        if math.hypot(vx, vy) >= STATIONARY_SPEED_MPS:
            self._stationary_since.pop(robot, None)
        else:
            self._stationary_since.setdefault(robot, since)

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
    pair = _velocity_pair(samples)
    return None if pair is None else pair[0]


def _velocity_pair(samples):
    """``_velocity`` and the time of the older sample it was taken from."""
    if len(samples) < 2:
        return None
    x1, y1, t1 = samples[-1]
    for x0, y0, t0 in reversed(list(samples)[:-1]):
        if t1 - t0 >= VELOCITY_MIN_DT_S:
            return ((x1 - x0) / (t1 - t0), (y1 - y0) / (t1 - t0)), t0
    return None


def _ranks_before(verdict, other):
    """Predicted contact first, the peer furthest inside its required gap;
    then departure-priority waits, for the highest peer id (the longest
    hold)."""
    if (verdict.priority_wait_s is None) != (other.priority_wait_s is None):
        return verdict.priority_wait_s is None
    if verdict.priority_wait_s is not None:
        return robot_id_order(verdict.peer_id) > robot_id_order(other.peer_id)
    return (
        verdict.predicted_gap_m - verdict.required_gap_m
        < other.predicted_gap_m - other.required_gap_m
    )


def _finite(value, default):
    try:
        parsed = float(value)
    except (TypeError, ValueError, OverflowError):
        return default
    return parsed if math.isfinite(parsed) else default


def _positive(value, default):
    parsed = _finite(value, math.nan) if value is not None else math.nan
    return parsed if math.isfinite(parsed) and parsed > 0 else default
