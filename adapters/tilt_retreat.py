"""Tilt retreat: back a tilted ground robot out along its own recent track.

Operator decision (2026-09-27): "Back out automatically." diag-gate (SubT
hangar gate): a Scout climbing the rubble apron tilted to 27°. Its way ahead
lay inside its own tilt-trip no-go zone, and MGG refused a straight reverse on
the first 0.25 m (cross-slope 25.4° > 18°). The adapter skipped the wedge
escape, waited 600 s for the zone to expire, and retripped at once.

A recoverable tilt-limit failure (past ``tilt_limit_deg``, below the terminal
limit), rising tilt without progress, or a stalled 104/105/106 controller while
tilted can now back the robot out, slowly, over its own recent forward-driven
track. The limit form deliberately allows motion above the tilt limit, with
these bounds:

- The track is breadcrumbs of the driven pose, one per ``CRUMB_SPACING_M`` of
  travel over the last ``TRACK_LENGTH_M``, recorded only while the tilt is
  below the limit. Every sample, level or not and during a retreat too, is
  checked for continuity: a jump over ``TRACK_GAP_M`` from the previous one
  (a teleport, a localisation reset) restarts the track and aborts an active
  retreat, and a retreat never starts more than ``TRACK_GAP_M`` from the
  newest crumb (ground driven over the limit is never bridged). Each crumb keeps the heading and whether the robot drove
  forward to it: only forward driving is retraced in reverse, never a
  stretch the robot reversed along off its track (reversing back over its
  own forward track within ``RETRACE_TOLERANCE_M`` trims the track back to
  that point instead: drone-r3 robot_0, rocking on a ledge), nor a track it
  has turned more than
  ``MAX_HEADING_CHANGE_DEG`` away from since its last crumb. A gap wider than ``TRACK_GAP_M`` between the last crumb and
  the next level pose (a teleport, a map reset, a stretch driven over the
  limit) restarts it.
- The retreat reverses at ``RETREAT_SPEED_M_S`` in the robot's own frame,
  steering pure-pursuit style along the crumbs backwards, curvature capped at
  ``MAX_CURVATURE``, for at most ``RETREAT_PATH_M`` of track.
- It succeeds at ``SUCCESS_TILT_DEG`` or less after ``SUCCESS_MIN_RETRACED_M``
  of track (and, begun with ``clear_of``, once far enough along to stand
  beyond ``zone_reach`` of its own zone, and actually standing there), or at
  the end of its track below the limit. Stopping at the
  ``RETREAT_PATH_M`` bound with older crumbs left is outcome ``bounded``
  below the limit (a planner replans as after success) and an abort at or
  above it. A tilt more than ``TILT_RISE_ABORT_DEG`` above the worse of
  its start and the highest tilt its own track was driven at (each crumb
  keeps it; trimming the track drops the tilt of what it discards) holds
  the robot still, and aborts it once that has lasted
  ``TILT_RISE_HOLD_S``: drone-r3 robot_0's retreat aborted on a 10° to 13°
  rise in its first 3 cm, over a track it had driven at up to 15.6°. It
  aborts (stops) on no progress along the track for
  ``NO_PROGRESS_S``, contact, a peer within ``PEER_CLEARANCE_M`` of the next
  crumb, ``TIMEOUT_S`` in all, or the end of its track still past the limit.
  Pose and attitude arrive together as one ``PoseSample``; one older than
  ``STALE_SAMPLE_S`` aborts it too, so a TF dropout never leaves it driving
  on stale attitude.
  The terminal tilt ends it as the terminal failure it is.
- A retreat is refused when ``MAX_RETREATS_PER_SPOT`` retreats have already
  started within ``SPOT_RADIUS_M`` of where it would start, for as long as
  this object lives.

Operator decision (2026-09-27): "Trust its own track." Along this track,
driven forward and level moments ago, the retreat does not apply MGG's
map-based terrain checks (cross-slope, footprint plane, rise). It still
stops for peers, for worsening or terminal tilt, for stale or discontinuous
odometry, off a forward-driven stretch, and at the boundary of every active
no-go zone except the one this trip created: ``zones`` are the other zones'
centres, reached within ``zone_reach`` as the adapter already judges a robot
inside a zone. A path starting inside one of them may only move away from
its centre (as MGG's start-zone exemption); entering one, or closing on the
centre of one it stands in, ends the path there. The same rules apply to the
motion itself: before each command is returned, the current pose and the
command driven for ``MOTION_HORIZON_S`` are checked, so drift off the track
never carries the robot into a zone. The trust extends only to the track:
more than ``MAX_TRACK_ERROR_M`` from it, the retreat aborts. The retreat
starts where the robot's coast from its trip ends: the ground up to
``TRACK_GAP_M`` straight ahead of where it began, along the heading it began
at, is its track, and the tilt it reaches there is the trip's (it widens the
worsening-tilt envelope), so it backs to where it began. Motion is never
renewed from an unchanged sample: each non-zero command needs a sample newer
than the one that authorized the previous command, since re-validating from
an old pose ignores the motion already executed since. A tick without one
returns ``HOLD`` (zero velocity) and advances nothing, until a fresh sample
arrives or the sample goes stale (``STALE_SAMPLE_S``) and the retreat aborts. Reaching that boundary is
outcome ``bounded`` below the limit, an abort at or above it.

A controller that merely stalls while tilted is an ordinary stall, not a tilt
failure: on a 16° ramp that rule tripped a no-go zone over the ramp itself
(SubT, 2026-10-23). Run 14 off-1's robot_1 stalled at the hangar hazard on
rising tilt without progress. That cancellation starts the same retreat, and
its success waits until the robot stands beyond its own zone's planning reach
(``clear_of``): actual XY beyond the own-zone reach, or the 2 m bound. All admission and safety stops remain, including refusal of a
recent track driven in reverse; rising tilt does not relax that refusal.

Nothing here imports ROS. A bridge feeds ``record`` with every pose sample,
calls ``begin`` from its tilt failure, sends each ``tick``'s ``RetreatCommand``
on its low-level velocity path (never Nav2, whose costmap and critics refuse a
tilted start), and stops the robot on a ``RetreatEnd``. Between motion ticks
it may call ``check``, which only applies the safety stops. An ``on_end``
callback passed to ``tick``/``check`` runs before ``status`` can report the
outcome to another thread, so the bridge publishes its failure reason first. Only ground robots
retreat this way; see ``is_ground_platform``.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import NamedTuple
import math
import re
import threading

from adapters.tilt_guard import RISING_REASON_PATTERN

CRUMB_SPACING_M = 0.1
TRACK_LENGTH_M = 5.0
TRACK_GAP_M = 0.5
RETREAT_SPEED_M_S = 0.15
RETREAT_PATH_M = 2.0
LOOKAHEAD_M = 0.25
MAX_CURVATURE = 1.0  # 1/m
SUCCESS_TILT_DEG = 15.0
SUCCESS_MIN_RETRACED_M = 0.3
# The tilt may rise this far above the worst of its start and the tilt its
# own track was driven at; above that the retreat holds still, and aborts
# once it has stayed above for TILT_RISE_HOLD_S (ground-escape D2).
TILT_RISE_ABORT_DEG = 2.0
TILT_RISE_HOLD_S = 0.6
# A reversing sample this near the forward-driven track backs over it: the
# track is trimmed back to it rather than ended (ground-escape D1), metres.
RETRACE_TOLERANCE_M = 0.15
NO_PROGRESS_S = 3.0
# Less than this much further along the track in NO_PROGRESS_S is no progress.
PROGRESS_M = 0.02
PEER_CLEARANCE_M = 0.8
TIMEOUT_S = 20.0
# A pose/attitude sample older than this stops the retreat, seconds.
STALE_SAMPLE_S = 0.5
MAX_RETREATS_PER_SPOT = 2
SPOT_RADIUS_M = 1.5
# The end of the track counts as reached this close to it, along the track.
END_TOLERANCE_M = 0.05
# How far ahead in time each command's own motion is checked against no-go
# zones: one 5 Hz motion tick, plus margin, seconds.
MOTION_HORIZON_S = 0.3
# Spacing of the points at which the remaining path is checked against no-go
# zones, metres; the retreat stops at the last point outside a zone.
ZONE_STEP_M = 0.02
# Further than this from its recorded track, the robot is no longer on the
# ground it drove level, and the own-track trust ends: the retreat aborts.
MAX_TRACK_ERROR_M = 0.25
# Turned further than this from the newest crumb's heading, the track is no
# longer behind the robot, and reversing would not retrace it.
MAX_HEADING_CHANGE_DEG = 30.0

# The tilt guard's recoverable limit form keeps its tilt-based success rule.
# Rising failures also retreat, but require the controller-style zone clearance.
RECOVERABLE_LIMIT_PATTERN = re.compile(
    r"\btilt \d+° past the \d+° limit \([^;]*\); replanning\b"
)


def is_recoverable_tilt_limit(reason) -> bool:
    """Whether ``reason`` is the tilt guard's recoverable limit failure."""
    return isinstance(reason, str) and bool(RECOVERABLE_LIMIT_PATTERN.search(reason))


def is_recoverable_tilt_rising(reason) -> bool:
    """Whether ``reason`` is a rising-tilt no-progress cancellation."""
    return isinstance(reason, str) and bool(re.search(RISING_REASON_PATTERN, reason))


def is_ground_platform(spec) -> bool:
    """Whether a platform drives on the ground. Aerial specs carry ``flight``."""
    return getattr(spec, "flight", None) is None


@dataclass(frozen=True)
class PoseSample:
    """One odometry pose with its attitude, taken together at ``at``.

    ``yaw`` and ``tilt`` are radians; ``at`` is the caller's clock (monotonic
    seconds) when the sample arrived.
    """

    x: float
    y: float
    yaw: float
    tilt: float
    at: float


class Crumb(NamedTuple):
    """A recorded pose, and whether the robot drove forward to reach it.

    ``forward`` is None for the first crumb of a track, which has no
    predecessor to have driven from. ``tilt`` (radians) is the highest tilt
    sampled on the way from the previous crumb to this one.
    """

    x: float
    y: float
    yaw: float
    forward: bool | None
    tilt: float = 0.0


@dataclass(frozen=True)
class RetreatCommand:
    """One velocity command in the robot's frame; ``linear`` < 0 is reverse."""

    linear: float
    angular: float


# Zero velocity while waiting for a newer sample than the last command's.
HOLD = RetreatCommand(0.0, 0.0)


@dataclass(frozen=True)
class RetreatEnd:
    """How a retreat ended: ``succeeded``, ``bounded``, ``aborted`` or ``terminal``.

    ``bounded`` stopped at the ``RETREAT_PATH_M`` bound below the limit:
    not the start of its track, but recovered enough to replan from.
    """

    outcome: str
    reason: str
    retraced_m: float
    start_tilt_deg: float
    end_tilt_deg: float | None

    def summary(self) -> str:
        end = "unknown" if self.end_tilt_deg is None else f"{self.end_tilt_deg:.0f}°"
        return (
            f"{self.reason}; retraced {self.retraced_m:.2f} m, "
            f"tilt {self.start_tilt_deg:.0f}° -> {end}"
        )


def _finite(*values) -> bool:
    try:
        return all(math.isfinite(float(v)) for v in values)
    except (TypeError, ValueError, OverflowError):
        return False


def _point_at(path, arc, s):
    """The point ``s`` metres along ``path``, whose arc lengths are ``arc``."""
    for (a, b), start, end in zip(zip(path, path[1:]), arc, arc[1:]):
        if s <= end:
            f = 0.0 if end <= start else (s - start) / (end - start)
            return (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
    return path[-1]


def _zone_limit(path, arc, s0, zones, reach):
    """Where, from ``s0`` along ``path``, it would enter a no-go zone.

    The arc length of the last checked point before it enters one (comes
    within ``reach`` of a centre), or closes on the centre of one it stands
    in; None when the rest of the path does neither.
    """
    total = arc[-1]
    stations = [s0]
    while stations[-1] + ZONE_STEP_M < total:
        stations.append(stations[-1] + ZONE_STEP_M)
    if stations[-1] < total:
        stations.append(total)
    points = [_point_at(path, arc, s) for s in stations]
    index = _zone_violation(points, zones, reach)
    return None if index is None else stations[index - 1]


def _zone_violation(points, zones, reach):
    """The first index of ``points`` (a motion) that breaks a no-go zone.

    Moving into a zone (within ``reach`` of its centre) breaks it; so does
    closing on the centre of one the motion starts inside, which it may only
    leave. None when no point does. Index 0 is where the motion starts.
    """
    first = None
    for zone in zones:
        if not _finite(*zone[:2]):
            continue
        # Pad discs carry an already body-inflated reach; two-coordinate
        # terrain centres keep the caller's existing global reach.
        zone_reach = float(zone[2]) if len(zone) == 3 else reach
        centre = (float(zone[0]), float(zone[1]))
        previous = math.dist(points[0], centre)
        inside = previous <= zone_reach
        for index in range(1, len(points)):
            distance = math.dist(points[index], centre)
            if inside:
                if distance > zone_reach:
                    inside = False
                elif distance < previous - 1e-9:
                    break
            elif distance <= zone_reach:
                break
            previous = distance
        else:
            continue
        first = index if first is None else min(first, index)
    return first


def clear_distance(path, arc, centre, reach):
    """How far along ``path`` it first stands beyond ``reach`` of ``centre``.

    Checked every ZONE_STEP_M; ``math.inf`` when no point of the path does,
    so only its end (the 2 m bound, a zone, the track's start) stops it.
    """
    if not _finite(*centre[:2]):
        return math.inf
    centre = (float(centre[0]), float(centre[1]))
    s = 0.0
    while True:
        if math.dist(_point_at(path, arc, s), centre) > reach:
            return s
        if s >= arc[-1]:
            return math.inf
        s = min(arc[-1], s + ZONE_STEP_M)


def _driven(here, yaw, command, horizon_s):
    """Where ``command`` drives the body from ``here`` over ``horizon_s``.

    A unicycle, sampled every ZONE_STEP_M of travel; index 0 is ``here``.
    """
    travel = abs(command.linear) * horizon_s
    steps = max(1, math.ceil(travel / ZONE_STEP_M))
    dt = horizon_s / steps
    x, y, heading = here[0], here[1], yaw
    points = [(x, y)]
    for _ in range(steps):
        heading += command.angular * dt / 2.0
        x += command.linear * dt * math.cos(heading)
        y += command.linear * dt * math.sin(heading)
        heading += command.angular * dt / 2.0
        points.append((x, y))
    return points


def _wrapped(angle) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _unusable(now, sample) -> str | None:
    """Why ``sample`` cannot steer a retreat at ``now``, or None."""
    if sample is None or not _finite(
        now, sample.x, sample.y, sample.yaw, sample.tilt, sample.at
    ):
        return "pose or attitude unavailable"
    age = float(now) - float(sample.at)
    if age > STALE_SAMPLE_S:
        return f"odometry sample stale ({age:.2f} s old)"
    return None


class TiltRetreat:
    """Breadcrumbs of one ground robot, and at most one retreat along them.

    ``record`` may run on another thread than ``begin``/``tick``/``stop``.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._track: deque[Crumb] = deque()
        self._track_length = 0.0
        self._track_epoch = 0
        # Where every retreat so far started.
        self._starts: list[tuple[float, float]] = []
        self._active = False
        self._generation = None
        self._outcome = None
        self._on_end = None
        # The previous sample of any tilt, for continuity, and a jump seen
        # during a retreat (metres), which stops it at its next check.
        self._last_seen: tuple[float, float] | None = None
        self._jump: float | None = None
        # The newest sample, published only once its continuity is judged.
        self._latest: PoseSample | None = None
        # The highest tilt recorded since the newest crumb (radians).
        self._tilt_peak = 0.0

    # -------------------------------------------------------- breadcrumbs

    def record(self, sample: PoseSample, limit) -> None:
        """One pose sample; kept as a crumb when level-ish and far enough on."""
        with self._lock:
            x, y, tilt = sample.x, sample.y, sample.tilt
            if _finite(x, y):
                seen = (float(x), float(y))
                if self._last_seen is not None:
                    jump = math.dist(self._last_seen, seen)
                    if jump > TRACK_GAP_M:
                        self._clear_track()
                        if self._active and self._jump is None:
                            self._jump = jump
                self._last_seen = seen
            # One step with the continuity check above: a reader never gets
            # a sample whose jump is not yet latched.
            self._latest = sample
            if self._active or not _finite(x, y, tilt, limit):
                return
            if limit <= 0.0 or tilt >= limit:
                return
            if not _finite(sample.yaw):
                return
            here = (float(x), float(y))
            yaw = float(sample.yaw)
            tilt = float(tilt)
            if not self._track:
                self._track.append(Crumb(*here, yaw, None, tilt))
                self._tilt_peak = tilt
                return
            last = self._track[-1]
            moved = math.dist(last[:2], here)
            if moved > TRACK_GAP_M:
                self._clear_track()
                self._track.append(Crumb(*here, yaw, None, tilt))
                self._tilt_peak = tilt
                return
            self._tilt_peak = max(self._tilt_peak, tilt)
            if moved < CRUMB_SPACING_M:
                return
            along = (here[0] - last.x) * math.cos(yaw) + (here[1] - last.y) * math.sin(
                yaw
            )
            if along < 0.0 and self._retrace(here, tilt):
                return
            self._track.append(Crumb(*here, yaw, along >= 0.0, self._tilt_peak))
            self._tilt_peak = tilt
            self._track_length += moved
            while len(self._track) > 1 and self._track_length > TRACK_LENGTH_M:
                oldest = self._track.popleft()
                self._track_length -= math.dist(oldest[:2], self._track[0][:2])

    def latest_sample(self) -> PoseSample | None:
        """The newest sample ``record`` took, its continuity already judged."""
        with self._lock:
            return self._latest

    def reset_track(self) -> None:
        """Forget the track, e.g. after a map reset."""
        with self._lock:
            self._clear_track()

    def track(self) -> list[tuple[float, float]]:
        with self._lock:
            return [crumb[:2] for crumb in self._track]

    def _clear_track(self):
        self._track.clear()
        self._track_length = 0.0
        self._track_epoch += 1
        self._tilt_peak = 0.0

    def _retrace(self, here, tilt) -> bool:
        """Trim the track back to ``here``, reversing over its own forward
        track; False when ``here`` is off every forward-driven stretch.
        ``tilt`` is this sample's: the only evidence left for the connector
        from the new newest crumb to ``here`` (see ``_trimmed``).

        drone-r3 robot_0 rocked 0.15 m back and forth on a ledge for 20 s:
        each reverse laid a reversed crumb, and the retreat, which never
        backs along a reversed stretch, found 0.18 m of track. Ground the
        robot backs over within RETRACE_TOLERANCE_M of a stretch it drove
        forward is that stretch: the crumbs ahead of it are dropped, so the
        track stays forward-driven ground only. Under the lock.
        """
        best = None
        for k in range(len(self._track) - 1):
            a, b = self._track[k], self._track[k + 1]
            if b.forward is not True:
                continue
            dx, dy = b.x - a.x, b.y - a.y
            length_sq = dx * dx + dy * dy
            t = (
                0.0
                if length_sq <= 0.0
                else max(
                    0.0,
                    min(1.0, ((here[0] - a.x) * dx + (here[1] - a.y) * dy) / length_sq),
                )
            )
            distance = math.dist(here, (a.x + t * dx, a.y + t * dy))
            if distance <= RETRACE_TOLERANCE_M and (best is None or distance < best[0]):
                best = (distance, k, t)
        if best is None:
            return False
        _distance, k, t = best
        self._trimmed(k + 2 if t >= 1.0 - 1e-9 else k + 1, tilt)
        return True

    def _trimmed(self, keep, tilt) -> None:
        """Drop the crumbs from ``keep`` on, and the tilt peak driven past
        them: a retreat's tilt envelope may only use the tilt of the track it
        backs over and of the connector to the robot (review finding 2: a
        24° stretch discarded by a trim raised the next retreat's envelope
        over a track driven at 2°). ``tilt`` restarts that connector's peak:
        the current sample's, or 0.0 when there is none. Under the lock."""
        while len(self._track) > keep:
            self._track.pop()
        self._track_length = sum(
            math.dist(a[:2], b[:2]) for a, b in zip(self._track, list(self._track)[1:])
        )
        self._tilt_peak = tilt

    # ------------------------------------------------------------ retreat

    def status(self, generation) -> str | None:
        """``active`` or the outcome of the retreat begun for ``generation``."""
        with self._lock:
            if generation is None or generation != self._generation:
                return None
            return "active" if self._active else self._outcome

    @property
    def active(self) -> bool:
        return self._active

    def begin(
        self,
        now,
        sample: PoseSample | None,
        generation,
        *,
        limit,
        terminal,
        zones=(),
        zone_reach=0.0,
        clear_of=None,
    ):
        """Start backing out from a trip; None when started, else why not.

        ``zones`` are the (x, y) centres of the active no-go zones other than
        this trip's, None when they are unknown; ``zone_reach`` is how near a
        centre counts as inside one. ``clear_of``, the (x, y) centre of this
        trip's own zone, makes success also wait until the robot has retraced
        far enough along its track to stand beyond ``zone_reach`` of it (a
        tilted controller failure; see ``clear_distance``) and its own pose
        does stand at least ``zone_reach`` from it; short of that it keeps
        reversing within the usual bound, track end and stops. A third
        element of ``clear_of`` is that zone's own reach (a disc), used
        instead of ``zone_reach`` for it.
        """
        with self._lock:
            if self._active:
                return "a retreat is already in progress"
            if zones is None:
                return "no-go zones unavailable"
            unusable = _unusable(now, sample)
            if unusable is not None:
                return unusable
            x, y, tilt = sample.x, sample.y, sample.tilt
            here = (float(x), float(y))
            nearby = sum(
                math.dist(start, here) <= SPOT_RADIUS_M for start in self._starts
            )
            if nearby >= MAX_RETREATS_PER_SPOT:
                return (
                    f"already {MAX_RETREATS_PER_SPOT} retreats within "
                    f"{SPOT_RADIUS_M:.1f} m of this trip"
                )
            if not self._track:
                return "no recorded track to back out along"
            newest = self._track[-1]
            gap = math.dist(here, newest[:2])
            if gap > TRACK_GAP_M:
                return (
                    f"it is {gap:.2f} m from its last crumb, over ground "
                    "it never recorded"
                )
            if newest.forward is False:
                return "its recent track was driven in reverse"
            turned = abs(_wrapped(float(sample.yaw) - newest.yaw))
            if turned > math.radians(MAX_HEADING_CHANGE_DEG):
                return (
                    f"it turned {math.degrees(turned):.0f}° since its last crumb, "
                    "so its track is not behind it"
                )
            path, crumbs_left = [here], []
            length, bounded = 0.0, False
            oldest = len(self._track) - 1
            for index in range(len(self._track) - 1, -1, -1):
                if index < len(self._track) - 1 and not self._track[index + 1].forward:
                    break  # It reversed along the stretch before here.
                oldest = index
                crumb = self._track[index][:2]
                step = math.dist(path[-1], crumb)
                if step < 0.01:
                    crumbs_left[-1:] = [index] if crumbs_left else []
                    continue
                if length + step >= RETREAT_PATH_M:
                    f = (RETREAT_PATH_M - length) / step
                    path.append(tuple(a + (b - a) * f for a, b in zip(path[-1], crumb)))
                    # Passing this point leaves crumb ``index`` still behind.
                    crumbs_left.append(index + 1)
                    bounded = True
                    break
                path.append(crumb)
                length += step
                crumbs_left.append(index)
            if len(path) < 2:
                return "no recorded track to back out along"
            arc = [0.0]
            for a, b in zip(path, path[1:]):
                arc.append(arc[-1] + math.dist(a, b))
            reach = float(zone_reach)
            success_s = SUCCESS_MIN_RETRACED_M
            clear_centre = None
            clear_reach = reach
            if clear_of is not None:
                if len(clear_of) == 3 and _finite(clear_of[2]):
                    clear_reach = float(clear_of[2])
                clear_s = clear_distance(path, arc, clear_of, clear_reach)
                # Never beyond the path: the stop there ends it as before
                # (``bounded`` at the 2 m bound).
                success_s = max(success_s, clear_s)
                if math.isfinite(clear_s):
                    clear_centre = (float(clear_of[0]), float(clear_of[1]))
            stop_s, stop_kind = arc[-1], ("bound" if bounded else "track")
            boundary = _zone_limit(path, arc, 0.0, zones, reach)
            if boundary is not None:
                if boundary <= END_TOLERANCE_M:
                    return "its track enters another no-go zone at once"
                stop_s, stop_kind = boundary, "zone"
            self._starts.append(here)
            self._path, self._arc, self._crumbs_left = path, arc, crumbs_left
            self._ahead = (math.cos(float(sample.yaw)), math.sin(float(sample.yaw)))
            self._zone_reach = reach
            self._success_s = success_s
            self._clear_of = clear_of is not None
            # Where the robot itself must stand beyond ``reach`` of: the
            # track's projection allows MAX_TRACK_ERROR_M of slide (r0 P1).
            self._clear_centre = clear_centre
            self._clear_reach = clear_reach
            self._stop_s, self._stop_kind = stop_s, stop_kind
            self._begun_epoch = self._track_epoch
            self._generation = generation
            self._outcome = None
            self._started = self._progress_at = float(now)
            self._progress_s = self._retraced = 0.0
            self._jump = None
            # ``at`` of the sample that authorized the last non-zero command.
            self._authorized_at = None
            self._start_tilt = float(tilt)
            # The worst tilt it may meet backing over its own track: what it
            # was driven forward at (operator: "trust its own track").
            self._tilt_envelope = max(
                self._start_tilt,
                self._tilt_peak,
                *(self._track[k].tilt for k in range(oldest + 1, len(self._track))),
            )
            self._rise_since = None
            self._limit, self._terminal = float(limit), float(terminal)
            self._active = True
            return None

    def path_length(self) -> float:
        with self._lock:
            return self._arc[-1] if self._active else 0.0

    def stop(self, reason) -> RetreatEnd | None:
        """End an active retreat from outside (a new command, a new route)."""
        with self._lock:
            if not self._active:
                return None
            return self._end("aborted", reason, None)

    def check(
        self, now, sample: PoseSample | None, *, on_end=None
    ) -> RetreatEnd | None:
        """The safety stops alone, between motion ticks; a ``RetreatEnd`` or None."""
        with self._lock:
            if not self._active:
                return None
            self._on_end = on_end
            try:
                return self._safety_stop(now, sample)
            finally:
                self._on_end = None

    def _safety_stop(self, now, sample):
        unusable = _unusable(now, sample)
        if unusable is not None:
            return self._end("aborted", unusable, None)
        if self._jump is not None:
            return self._end(
                "aborted", f"odometry jumped {self._jump:.2f} m", sample.tilt
            )
        return None

    def tick(
        self,
        now,
        sample: PoseSample | None,
        *,
        peers=(),
        zones=(),
        contact=None,
        on_end=None,
        horizon_s=MOTION_HORIZON_S,
    ):
        """The next command, a ``RetreatEnd``, or None when not retreating.

        ``zones`` as for ``begin``, now: a zone published meanwhile stops the
        retreat at its boundary. ``horizon_s`` is how long the returned
        command may be driven before the next tick (plus margin).
        """
        with self._lock:
            if not self._active:
                return None
            self._on_end = on_end
            try:
                return self._tick(now, sample, peers, zones, contact, horizon_s)
            finally:
                self._on_end = None

    def _tick(self, now, sample, peers, zones, contact, horizon_s):
        # Under the lock, from tick().
        stopped = self._safety_stop(now, sample)
        if stopped is not None:
            return stopped
        if self._authorized_at is not None and sample.at <= self._authorized_at:
            # That pose already authorized motion the body has since been
            # executing: hold until odometry shows where it is now.
            return HOLD
        x, y, yaw, tilt = sample.x, sample.y, sample.yaw, float(sample.tilt)
        if self._terminal > 0.0 and tilt >= self._terminal:
            return self._end(
                "terminal",
                f"tilt {math.degrees(tilt):.0f}° reached the "
                f"{math.degrees(self._terminal):.0f}° terminal limit",
                tilt,
            )
        if contact:
            return self._end("aborted", "contact", tilt)
        if zones is None:
            return self._end("aborted", "no-go zones unavailable", tilt)
        here = (float(x), float(y))
        s, off_track = self._project(here)
        self._retraced = max(0.0, s)
        if off_track > MAX_TRACK_ERROR_M:
            return self._end(
                "aborted", f"left its recorded track by {off_track:.2f} m", tilt
            )
        if s < 0.0:
            # Still coasting on from its trip (ahead of where the retreat
            # began): progress counts from where the coast stops, and the
            # tilt it meets there is the trip's, not the retreat worsening it.
            self._progress_s = min(self._progress_s, s)
            self._tilt_envelope = max(self._tilt_envelope, tilt)
        if s > self._progress_s + PROGRESS_M:
            self._progress_s, self._progress_at = s, float(now)
        boundary = _zone_limit(
            self._path, self._arc, max(0.0, s), zones, self._zone_reach
        )
        if boundary is not None and boundary < self._stop_s:
            self._stop_s, self._stop_kind = boundary, "zone"
        if (
            tilt <= math.radians(SUCCESS_TILT_DEG)
            and s >= self._success_s
            and (
                self._clear_centre is None
                or math.dist(here, self._clear_centre) >= self._clear_reach
            )
        ):
            return self._end(
                "succeeded",
                f"tilt down to {math.degrees(tilt):.0f}°"
                + (", clear of its own no-go zone" if self._clear_of else ""),
                tilt,
            )
        if s >= self._stop_s - END_TOLERANCE_M and self._stop_kind != "track":
            where = (
                "the boundary of another no-go zone"
                if self._stop_kind == "zone"
                else f"its {RETREAT_PATH_M:.1f} m bound"
            )
            if tilt < self._limit:
                return self._end("bounded", f"reached {where}", tilt)
            return self._end("aborted", f"reached {where} still past the limit", tilt)
        if s >= self._stop_s - END_TOLERANCE_M:
            if tilt < self._limit:
                return self._end(
                    "succeeded", "reached the end of its recorded track", tilt
                )
            return self._end(
                "aborted",
                "reached the end of its recorded track still past the limit",
                tilt,
            )
        if now - self._started > TIMEOUT_S:
            return self._end("aborted", f"no success within {TIMEOUT_S:.0f} s", tilt)
        if now - self._progress_at > NO_PROGRESS_S:
            return self._end(
                "aborted",
                f"no progress along its track for {NO_PROGRESS_S:.0f} s",
                tilt,
            )
        following = next(
            (p for p, a in zip(self._path, self._arc) if a > s + 1e-6),
            self._path[-1],
        )
        for peer in peers or ():
            if _finite(*peer[:2]) and (
                math.dist(following, peer[:2]) < PEER_CLEARANCE_M
            ):
                return self._end(
                    "aborted",
                    f"a peer robot is within {PEER_CLEARANCE_M:.1f} m of its track",
                    tilt,
                )
        if tilt > self._tilt_envelope + math.radians(TILT_RISE_ABORT_DEG):
            # Worsening, or a spike (rocking, a wheel over a stone): stand
            # still; it aborts only if the tilt stays up for TILT_RISE_HOLD_S.
            if self._rise_since is None:
                self._rise_since = float(now)
            if float(now) - self._rise_since >= TILT_RISE_HOLD_S - 1e-9:
                return self._end(
                    "aborted",
                    f"tilt rose to {math.degrees(tilt):.0f}° from "
                    f"{math.degrees(self._start_tilt):.0f}°",
                    tilt,
                )
            return HOLD
        self._rise_since = None
        command = self._steer(here, float(yaw), s)
        if command is None:
            return self._end("aborted", "its track is no longer behind it", tilt)
        driven = _driven(here, float(yaw), command, horizon_s)
        if _zone_violation(driven, zones, self._zone_reach) is not None:
            # Off the crumbs, the body itself would enter a zone: stop here.
            where = "the boundary of another no-go zone"
            if tilt < self._limit:
                return self._end("bounded", f"reached {where}", tilt)
            return self._end("aborted", f"reached {where} still past the limit", tilt)
        self._authorized_at = float(sample.at)
        return command

    def _project(self, here) -> tuple[float, float]:
        """Arc length along the retreat path of the point nearest ``here``,
        and how far ``here`` is from it.

        The robot is still driving forward when the retreat begins: the
        ground up to ``TRACK_GAP_M`` straight ahead of the path's start, along
        the heading it began at, is its track too, at negative arc length.
        stallfix-r2 coasted 0.39 m on from a 25° trip at 1 m/s; the retreat
        aborted at its first tick as off its track, MGG then led the robot on,
        past its own zone into a dead end, and it never came back.
        """
        origin, (ux, uy) = self._path[0], self._ahead
        ahead = max(
            0.0,
            min(TRACK_GAP_M, (here[0] - origin[0]) * ux + (here[1] - origin[1]) * uy),
        )
        best_s = -ahead
        best = math.dist(here, (origin[0] + ahead * ux, origin[1] + ahead * uy))
        for (a, b), start in zip(zip(self._path, self._path[1:]), self._arc):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length_sq = dx * dx + dy * dy
            t = (
                0.0
                if length_sq <= 0.0
                else max(
                    0.0,
                    min(
                        1.0, ((here[0] - a[0]) * dx + (here[1] - a[1]) * dy) / length_sq
                    ),
                )
            )
            nearest = (a[0] + t * dx, a[1] + t * dy)
            distance = math.dist(here, nearest)
            if distance < best:
                best, best_s = distance, start + t * math.sqrt(length_sq)
        return best_s, best

    def _point_at(self, s):
        return _point_at(self._path, self._arc, s)

    def _steer(self, here, yaw, s) -> RetreatCommand | None:
        """Reverse pure pursuit toward the track ``LOOKAHEAD_M`` further back.

        The arc through the robot, tangent to its heading, through the target
        has curvature 2*y/d² in the robot's frame whichever way it drives, and
        reversing at speed v along it turns at v times that curvature.
        """
        target = self._point_at(max(0.0, min(s + LOOKAHEAD_M, self._stop_s)))
        dx, dy = target[0] - here[0], target[1] - here[1]
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        ahead = cos_yaw * dx + sin_yaw * dy
        left = -sin_yaw * dx + cos_yaw * dy
        if ahead > 0.0:
            return None  # Reversing would drive away from the track.
        distance_sq = ahead * ahead + left * left
        curvature = 2.0 * left / distance_sq if distance_sq > 1e-9 else 0.0
        curvature = max(-MAX_CURVATURE, min(MAX_CURVATURE, curvature))
        linear = -RETREAT_SPEED_M_S
        return RetreatCommand(linear, linear * curvature)

    def _end(self, outcome, reason, tilt) -> RetreatEnd:
        self._active = False
        self._outcome = outcome
        if self._begun_epoch == self._track_epoch:
            # The crumbs backed over now lie ahead of the robot.
            passed = [
                left
                for left, a in zip(self._crumbs_left, self._arc[1:])
                if a <= self._retraced + END_TOLERANCE_M
            ]
            if passed:
                # Nothing the retreat itself drove is evidence: the next
                # level sample restarts the connector's peak.
                self._trimmed(passed[-1], 0.0)
        end = RetreatEnd(
            outcome,
            reason,
            self._retraced,
            math.degrees(self._start_tilt),
            None if tilt is None else math.degrees(tilt),
        )
        if self._on_end is not None:
            # Still under the lock: no other thread sees the outcome first.
            self._on_end(end)
        return end
