"""MGG's paths handed to EGO-Planner, and EGO's progress (drone scout §3.2).

MGG plans a whole path; EGO flies to one goal at a time and smooths between
them. The path's waypoints become a sequence of EGO goals, spaced so EGO can
smooth between them and so each lies within reach of EGO's rolling map (8 m
tall: a 10 m descent is split), ending exactly at the path's final pose. The
next goal is handed over shortly before the current one is reached, so the
drone does not stop at each.

Vertical reach (Task 10 review): the rolling map is 8 m tall around the
drone and outside it counts as occupied, so a goal beyond it makes EGO's
planning fail rather than stop at the edge. Every goal EGO is handed lies
within `EGO_GOAL_REACH_M` of the drone's height when it is sent:
consecutive goals are at most `EGO_GOAL_STEP_M` apart vertically (the first
one from the drone's position, when the route knows it), and a goal is
handed over only once it is within reach of the drone's current height.

EGO reports its state (`planning/fsm_state`). Planning that does not produce
a trajectory within `plan_timeout_s` is a trajectory failure, worded so that
exploration and objective planning replan as after a no-progress failure.
Physical progress is supervised in 3D whatever EGO's state: a goal the drone
has not come `progress_m` closer to within `stall_s` fails with the ground
robots' no-progress wording (EGO may be executing a trajectory that goes
nowhere, or sit in WAIT_TARGET after taking the goal). The window restarts
on progress and on each hand-off.
A drone's first goal after launch waits in SEQUENTIAL_START for EGO's startup
handshake (up to `fsm/sequential_start_timeout_s`, 10 s): EGO has not started
it yet, so this is not planning; the goal is re-sent meanwhile.

Whose state (diag-drone3 §1.2): EGO's state may still be about the goal
before this one. The bridge's link to EGO (adapters/ego_link.py) says
whether it is this goal's (`current`); one that is not counts as EGO not
having taken the goal, never as planning for it. A goal EGO has not taken,
or has dropped (WAIT_TARGET after taking it, short of arrival: a late
cancel, say), is re-sent every `plan_timeout_s`, at most MAX_GOAL_RESENDS
times per goal; a hand-off starts the count again. A goal still not taken
2 x `plan_timeout_s` after its last sending fails as not taken.

Stopping short (diag-drone4 §1.2, run drone-r2): EGO's B-spline has a free
end, pulled towards the goal by a soft terminal cost (bspline_optimizer.cpp
`rebound_optimize`, "Free end") against smoothness and obstacle distance,
so a short leg's trajectory ends short of the goal, the more so when the
goal is inside EGO's inflated map. EGO replans only after
`fsm/thresh_replan_time` (1 s) and never within `fsm/thresh_no_replan_meter`
(1 m) of the goal; 128 of 147 trajectories ended within 1 s, so EGO went to
WAIT_TARGET wherever the spline ended, 0.5-1.4 m short, and every re-send
stopped short again (74 re-sends, about 4 min of hovering). A route built
with `settled_arrival_m` (scouting: EGO_NO_REPLAN_M) arrives when EGO waits
for its final goal (taken, and EGO's state is this goal's) within that
distance and the drone has settled below EGO_SETTLED_MPS. Only arrival is
judged differently; EGO's clearance is untouched.

Continuity (lane drone-smooth, SubT session of 2026-10-02): a scouting
route (`scouting=True`) is never braked by the adapter. Within `arrival_m`
it arrives on EGO's own completion (WAIT_TARGET for this goal): EGO's
trajectory already decelerates to the goal, where the adapter's hold at
0.5 m stopped the drone mid-trajectory (44 of 92 such arrivals). EGO done
within `arrival_m` + STOPPED_SHORT_MARGIN_M, the drone settled with no
progress for STOPPED_SHORT_S, arrives too, without the 3 s re-send (34
re-sends at a median 1.2 m). Operator goals keep both. The next route is
asked for while this one is flown, `lookahead_distance_m` before its end
(adapters/exploration.py), and handed to EGO before the drone has to brake.
"""

from __future__ import annotations

import math

from adapters.drone_config import EGO_ARRIVAL_M

EGO_EXECUTING = "EXEC_TRAJ"
EGO_STARTING = "SEQUENTIAL_START"
EGO_PLANNING_STATES = frozenset({"GEN_NEW_TRAJ", "REPLAN_TRAJ", "EMERGENCY_STOP"})
# EGO's fsm/sequential_start_timeout_s (deploy/drone/drone.launch.py).
EGO_STARTUP_TIMEOUT_S = 10.0
# The rolling map spans 8 m vertically on 0.1 m voxels: a goal within 3.5 m
# of the drone's height keeps 0.4-0.5 m of margin above and 0.5-0.6 m below.
EGO_GOAL_REACH_M = 3.5
# Consecutive goals at most this far apart vertically, so the next goal comes
# within reach while the drone is still within hand-off distance.
EGO_GOAL_STEP_M = 3.0
# Per goal. With plan_timeout_s 3 s, a goal EGO never takes fails after
# 3 + 3 + 3 + 6 = 15 s, inside the 20 s stall window.
MAX_GOAL_RESENDS = 3
EGO_WAITING = "WAIT_TARGET"
# EGO's fsm/thresh_no_replan_meter (deploy/drone/drone.launch.py): within it
# EGO never replans towards the goal, so a trajectory ending there is final.
EGO_NO_REPLAN_M = 1.0
# The drone has stopped where EGO's trajectory ended: slower than this.
EGO_SETTLED_MPS = 0.2
# A scouting route arrives where EGO stopped (its trajectory done, the drone
# settled) within arrival_m + this, once no progress has been made for
# STOPPED_SHORT_S (supervisor ruling, lane drone-smooth); progress is coming
# STOPPED_SHORT_PROGRESS_M closer.
STOPPED_SHORT_MARGIN_M = 1.5
STOPPED_SHORT_S = 0.5
STOPPED_SHORT_PROGRESS_M = 0.05
# The lookahead (lane drone-smooth): the next MGG route is asked for once the
# drone is within lookahead_distance_m of its route's end. Braking from its
# speed at the platform's acceleration limit (spawn_fleet FlightSpec
# max_accel_mps2, EGO's max_acc), plus the next route's latency flown at that
# speed: MGG's replan (p90 0.49 s in the SubT session), the reservation settle
# (0.15 s), the hand-over to EGO and its replan, and the 0.1-0.2 s ticks.
LOOKAHEAD_BRAKE_MPS2 = 3.0
LOOKAHEAD_LATENCY_S = 0.8
LOOKAHEAD_MARGIN_M = 0.5
TRAJECTORY_FAILED_REASON = (
    "trajectory failed: EGO-Planner found no collision-free trajectory for "
    "{seconds:.0f} s; replanning"
)
NOT_TAKEN_REASON = (
    "trajectory failed: EGO-Planner did not take the goal within {seconds:.0f} s; "
    "replanning"
)
NO_PROGRESS_REASON = (
    "no progress along the route: the drone came no closer than {best:.1f} m "
    "to its EGO goal for {seconds:.0f} s; replanning"
)
CONTINUE = "continue"
NEXT = "next"
ARRIVED = "arrived"
FAILED = "failed"


def _lerp(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(3))


def lookahead_distance_m(speed_mps: float) -> float:
    """How far from its route's end the drone flying at `speed_mps` asks
    for the next route: braking distance plus the next route's latency at
    that speed, plus LOOKAHEAD_MARGIN_M."""
    speed = max(0.0, float(speed_mps))
    return (
        speed * speed / (2.0 * LOOKAHEAD_BRAKE_MPS2)
        + speed * LOOKAHEAD_LATENCY_S
        + LOOKAHEAD_MARGIN_M
    )


def ego_waypoints(plan, spacing_m: float = 4.0, max_vertical_m: float = 3.0):
    """Goals along the plan: one whenever `spacing_m` of horizontal travel or
    `max_vertical_m` of height change has accumulated, every direction-change
    turn, and the exact final pose. Collinear samples do not add goals."""
    points = [(float(p.x), float(p.y), float(p.z)) for p in plan.poses]
    if len(points) == 1:
        return (points[0],)
    # Repeated poses do not define a turn. Preserve direction changes in 3D,
    # including reversals and vertical corners, as explicit handoff goals.
    points = [p for i, p in enumerate(points) if i == 0 or p != points[i - 1]]
    turns = set()
    for a, b, c in zip(points, points[1:], points[2:]):
        u = tuple(b[i] - a[i] for i in range(3))
        v = tuple(c[i] - b[i] for i in range(3))
        scale = math.dist(a, b) * math.dist(b, c)
        cross = (
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        )
        if sum(u[i] * v[i] for i in range(3)) <= 0 or math.hypot(*cross) > 1e-9 * scale:
            turns.add(b)
    out = []
    progress = 0.0
    for a, b in zip(points, points[1:]):
        horizontal = math.hypot(b[0] - a[0], b[1] - a[1])
        vertical = abs(b[2] - a[2])
        cost = max(horizontal / spacing_m, vertical / max_vertical_m)
        if cost <= 0.0:
            continue
        t = 0.0
        while progress + cost * (1.0 - t) >= 1.0 - 1e-12:
            t += (1.0 - progress) / cost
            out.append(_lerp(a, b, min(1.0, t)))
            progress = 0.0
        progress += cost * (1.0 - t)
        if b in turns:
            if not out or math.dist(out[-1], b) >= 1e-6:
                out.append(b)
            else:
                out[-1] = b
            progress = 0.0
    final = points[-1]
    if out and math.dist(out[-1], final) < 1e-6:
        out[-1] = final
    else:
        out.append(final)
    # A goal just before the end is dropped, unless the end would then lie
    # further than max_vertical_m below or above the goal before it.
    before = out[-3] if len(out) >= 3 else points[0]
    if (
        len(out) >= 2
        and out[-2] not in turns
        and math.dist(out[-2], out[-1]) < 1.0
        and abs(final[2] - before[2]) <= max_vertical_m + 1e-9
    ):
        del out[-2]
    return tuple(out)


def within_height_band(waypoints, ground_at, band):
    """Scouting waypoints kept within the preferred height band above the
    ground under them (drone scout §2). `ground_at(x, y)` is the observed
    ground there, or None: over unobserved ground MGG's height stands.
    EgoRoute splits any vertical step this leaves too large."""
    low, high = band
    out = []
    for x, y, z in waypoints:
        ground = ground_at(x, y)
        if ground is not None:
            z = min(max(z, ground + low), ground + high)
        out.append((x, y, z))
    return tuple(out)


def plan_length_m(plan) -> float:
    points = [(p.x, p.y, p.z) for p in plan.poses]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def plan_cruise_equivalent_m(
    plan, cruise_mps: float, climb_mps: float, descent_mps: float
) -> float:
    """The plan's flight time as metres flown at cruise (the return budget).

    Horizontal travel is flown at cruise, climbs at `climb_mps` and descents
    at `descent_mps`. A sloped leg pays its horizontal and vertical times in
    full: conservative, and the budget only ever errs towards leaving early.
    A 10 m shaft costs 10 / descent_mps s, not 10 / cruise_mps s.
    """
    points = [(p.x, p.y, p.z) for p in plan.poses]
    seconds = 0.0
    for a, b in zip(points, points[1:]):
        seconds += math.hypot(b[0] - a[0], b[1] - a[1]) / cruise_mps
        rise = b[2] - a[2]
        seconds += rise / climb_mps if rise > 0.0 else -rise / descent_mps
    return seconds * cruise_mps


def _split_vertical_steps(waypoints, start):
    """`waypoints` with goals inserted so that no two consecutive ones (nor
    `start` and the first) are more than EGO_GOAL_STEP_M apart vertically."""
    out = []
    previous = start
    for point in waypoints:
        if previous is not None:
            steps = math.ceil(abs(point[2] - previous[2]) / EGO_GOAL_STEP_M - 1e-9)
            for k in range(1, steps):
                out.append(_lerp(previous, point, k / steps))
        out.append(point)
        previous = point
    return tuple(out)


class EgoRoute:
    """One MGG path being flown by EGO, goal by goal.

    `start` is the drone's position when the route begins; with it, the leg
    from there to the first goal is split like the others.
    """

    def __init__(
        self,
        waypoints,
        frame_id: str,
        started_at: float,
        handoff_m: float = 1.5,
        arrival_m: float = EGO_ARRIVAL_M,
        plan_timeout_s: float = 3.0,
        *,
        start=None,
        stall_s: float = 20.0,
        progress_m: float = 0.5,
        settled_arrival_m: float | None = None,
        scouting: bool = False,
    ) -> None:
        if not waypoints:
            raise ValueError("an EGO route needs at least one waypoint")
        self.waypoints = _split_vertical_steps(
            tuple(tuple(float(v) for v in p) for p in waypoints),
            None if start is None else tuple(float(v) for v in start),
        )
        self.frame_id = frame_id
        self.handoff_m = handoff_m
        self.arrival_m = arrival_m
        # EGO waiting for the final goal this close, the drone settled, is
        # arrival too (see the module docstring); None: arrival_m only.
        self.settled_arrival_m = settled_arrival_m
        # A scouting route (see the module docstring): arrival on EGO's
        # completion within arrival_m, and where EGO stopped short within
        # arrival_m + STOPPED_SHORT_MARGIN_M.
        self.scouting = scouting
        self._stopped_since: float | None = None
        self._stopped_best = math.inf
        # The next route has been asked for while this one is flown
        # (adapters/adapter_sim/drone_bridge.py lookahead_route): once.
        self.lookahead_requested = False
        self.plan_timeout_s = plan_timeout_s
        self.stall_s = stall_s
        self.progress_m = progress_m
        self.index = 0
        # The distance to the goal at the last progress, and when; None until
        # the first observation outside EGO's startup handshake.
        self._best: float | None = None
        self._best_at = 0.0
        self._goal_sent_at = float(started_at)
        self._planning_since: float | None = None
        self._starting_since: float | None = None
        self._resend_at: float | None = None
        self._taken = False
        self._reason: str | None = None
        # Since when EGO has sat in WAIT_TARGET after taking the goal.
        self._waiting_since: float | None = None
        self.resends = 0
        # Stationary WAIT_TARGET waste, separate from moving/settling.
        # Both interval endpoints need current, taken state and fresh speed.
        self.short_of_goal_s = 0.0
        self._short_seen_at: float | None = None
        self._wait_kind = None
        self.settling_s = 0.0
        self.last_event = None

    def target(self):
        return self.waypoints[self.index]

    def is_final(self) -> bool:
        return self.index == len(self.waypoints) - 1

    def failure_reason(self) -> str | None:
        return self._reason

    def observe(
        self,
        now: float,
        position,
        fsm_state: str | None,
        current: bool = True,
        speed_mps: float | None = None,
    ) -> str:
        """CONTINUE, NEXT (send `target()` to EGO: the next goal, or the same
        one again), ARRIVED or FAILED. `current`: EGO's state is about this
        goal (adapters/ego_link.py). `speed_mps`: the drone's speed, None
        when unknown (never settled)."""
        self.last_event = None
        if fsm_state == EGO_STARTING:
            self._short_seen_at = None
            outcome = self._observe_starting(now)
            if outcome == NEXT:
                self._event("resend", math.dist(position, self.target()))
            return outcome
        self._starting_since = None
        state = fsm_state if current else None
        if state == "PLANNING_FAILED":
            # Only the matching explicit outcome may retire this route.
            return CONTINUE
        if state == EGO_EXECUTING:
            self._taken = True
            self._planning_since = None
            self._waiting_since = None
        elif state in EGO_PLANNING_STATES:
            self._taken = True
            self._waiting_since = None
            if self._planning_since is None:
                self._planning_since = now
            elif now - self._planning_since >= self.plan_timeout_s:
                self._reason = TRAJECTORY_FAILED_REASON.format(
                    seconds=now - self._planning_since
                )
                return FAILED
        elif state == EGO_WAITING and self._taken:
            self._planning_since = None
            if self._waiting_since is None:
                self._waiting_since = now
        elif (
            not self._taken
            and self.resends >= MAX_GOAL_RESENDS
            and now - self._goal_sent_at > 2 * self.plan_timeout_s
        ):
            self._reason = NOT_TAKEN_REASON.format(seconds=now - self._goal_sent_at)
            return FAILED
        distance = math.dist(position, self.target())
        waiting = state == EGO_WAITING and self._taken
        kind = None
        if waiting and speed_mps is not None:
            if speed_mps >= EGO_SETTLED_MPS:
                kind = "settling"
            elif (
                distance > self.arrival_m
                and not self._stopped_short_within(distance, state, speed_mps)
                and (
                    self.is_final()
                    or distance > self.handoff_m
                    or abs(self.waypoints[self.index + 1][2] - position[2])
                    > EGO_GOAL_REACH_M + 1e-9
                )
            ):
                kind = "stationary"
        # Require both ends of an interval to agree: unknown/stale speed,
        # braking and arrival are never charged as stationary waste.
        if (
            kind is not None
            and kind == self._wait_kind
            and self._short_seen_at is not None
        ):
            elapsed = now - self._short_seen_at
            if kind == "stationary":
                self.short_of_goal_s += elapsed
            else:
                self.settling_s += elapsed
        self._wait_kind = kind
        self._short_seen_at = now if kind is not None else None
        if self._best is None or distance <= self._best - self.progress_m:
            self._best, self._best_at = distance, now
        if self.is_final():
            ego_done = state == EGO_WAITING and self._taken
            if distance <= self.arrival_m and (ego_done or not self.scouting):
                self._event("arrival_0_5m", distance)
                return ARRIVED
            if self._stopped_short_within(distance, state, speed_mps):
                self._event("arrival_d2", distance)
                return ARRIVED
            if self._stopped_short_for(now, distance, ego_done, speed_mps):
                self._event("arrival_stopped_short", distance)
                return ARRIVED
        else:
            following = self.waypoints[self.index + 1]
            if (
                distance <= self.handoff_m
                and abs(following[2] - position[2]) <= EGO_GOAL_REACH_M + 1e-9
            ):
                self._event("intermediate", distance)
                self.index += 1
                self._restart_goal(now)
                self.resends = 0
                self._best = math.dist(position, self.target())
                self._best_at = now
                return NEXT
        if self._stalled(now) == FAILED:
            return FAILED
        outcome = self._resend_if_due(now)
        if outcome == NEXT:
            self._event("resend", distance)
        return outcome

    def _event(self, branch, distance):
        self.last_event = dict(
            branch=branch,
            target=self.target(),
            distance_m=distance,
            final=self.is_final(),
        )

    def _stopped_short_within(self, distance, state, speed_mps) -> bool:
        """EGO has finished its trajectory for this goal (WAIT_TARGET after
        taking it, the state this goal's) within settled_arrival_m, and the
        drone has stopped there."""
        return (
            self.settled_arrival_m is not None
            and state == EGO_WAITING
            and self._taken
            and distance <= self.settled_arrival_m
            and speed_mps is not None
            and speed_mps < EGO_SETTLED_MPS
        )

    def _stopped_short_for(self, now, distance, ego_done, speed_mps) -> bool:
        """A scouting route's EGO is done with its final goal within
        arrival_m + STOPPED_SHORT_MARGIN_M, and the drone, settled, has come
        no closer for STOPPED_SHORT_S."""
        if not (
            self.scouting
            and ego_done
            and distance <= self.arrival_m + STOPPED_SHORT_MARGIN_M
            and speed_mps is not None
            and speed_mps < EGO_SETTLED_MPS
        ):
            self._stopped_since = None
            return False
        if (
            self._stopped_since is None
            or distance < self._stopped_best - STOPPED_SHORT_PROGRESS_M
        ):
            self._stopped_since, self._stopped_best = now, distance
        return now - self._stopped_since >= STOPPED_SHORT_S - 1e-9

    def _restart_goal(self, now: float) -> None:
        self._stopped_since = None
        self._short_seen_at = None
        self._wait_kind = None
        self._goal_sent_at = now
        self._planning_since = None
        self._waiting_since = None
        self._taken = False

    def _resend_if_due(self, now: float) -> str:
        """NEXT to send the same goal again: EGO has not taken it, or has
        dropped it, for plan_timeout_s; at most MAX_GOAL_RESENDS times."""
        if self.resends >= MAX_GOAL_RESENDS:
            return CONTINUE
        if self._taken:
            due = (
                self._waiting_since is not None
                and now - self._waiting_since >= self.plan_timeout_s
            )
        else:
            due = now - self._goal_sent_at >= self.plan_timeout_s
        if not due:
            return CONTINUE
        self.resends += 1
        self._restart_goal(now)
        return NEXT

    def _stalled(self, now: float) -> str:
        if now - self._best_at > self.stall_s:
            self._reason = NO_PROGRESS_REASON.format(
                best=self._best, seconds=now - self._best_at
            )
            return FAILED
        return CONTINUE

    def _observe_starting(self, now: float) -> str:
        self._best = None  # the handshake is not a stall
        if self._starting_since is None:
            self._starting_since = now
            self._resend_at = now + self.plan_timeout_s
        waited = now - self._starting_since
        if waited > EGO_STARTUP_TIMEOUT_S + self.plan_timeout_s:
            self._reason = NOT_TAKEN_REASON.format(seconds=waited)
            return FAILED
        if now >= self._resend_at:
            self._resend_at = now + self.plan_timeout_s
            self._goal_sent_at = now
            return NEXT
        return CONTINUE
