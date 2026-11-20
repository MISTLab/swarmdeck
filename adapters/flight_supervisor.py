"""The drone's flight orchestration (drone scout design §4).

Take-off: arm, climb to `takeoff_height_m` above the ground it stood on, hold
`takeoff_hold_s`, then fly; exploration resumes only if the drone was
exploring when it last left. Landing: move over a safe observed spot, descend
slowly, disarm on touchdown; at home the battery recharges, and with
`battery.auto_relaunch` the drone takes off again. Every tick the battery
drains and the return budget is checked: within `battery.return_slack_s` of
the time needed to get home the drone stops exploring, leaves the fleet and
flies home; at the critical level it lands where it is. An operator stop
hovers in place; the motors are cut only on touchdown. Any stop but during
an emergency landing also cancels the automatic relaunch, and so does the
operator's Return Home: after either the drone takes off only on a new
operator command, whose take-off re-enables it for later recharges. An
operator task ("Explore here") takes
the drone out of the fleet until it is done or ended; a stop, a landing or a
return ends it.

Home (diag-drone3 §2): a return lands only on a site the bridge found within
`home_tolerance_m` of the pad and clear for the next take-off
(`FlightInputs.home_site`), so the recharge follows. With none, the drone
holds over the pad, alerting "no safe landing site at home", until one
appears; at the critical level it lands on the nearest safe site anywhere
(`away_site`), alerting that no recharge will follow, or in place with none.
A touchdown farther than `home_tolerance_m` from home alerts `no_recharge`.

A failed route home (operator policy after diag-drone6 §5.1) is asked for
again, a fresh MGG route each time, for as long as the battery covers the
trip home and the reserve: at once after the first failure or after progress
toward home, else after a short backoff (`return_retry`). Once the battery no
longer covers it, the drone lands on the nearest safe site the bridge finds
wherever it is (`landing_away`), before the reserve is used: once the time
left no longer covers the costlier of the trip home and the landing at that
site (its approach, its descent to the site's ground and the settling), each
with the reserve. With no site it keeps returning, alerting
`no_landing_site`, and the emergency landing at the critical level stays the
last resort. The bridge looks up a fallback site where the drone is every
second while it flies or returns (`fallback_site`), whatever the battery, so
the low-battery return starts within the slack of the costlier of the trip
home and that landing (`budget_basis`). A landing (not an emergency) whose
site the bridge finds taken (`landing_blocked`: a fresh peer, another
robot's pad) stops its descent where the drone is and chooses again
(`landing_site_taken`).

EGO-Planner down (operator policy after run drone-r5, diag-drone7: EGO was
OOM-killed and the adapter retried exploration and the way home for 290 s
with no planner running): the bridge says why (`FlightInputs.ego_down`,
adapters/ego_health.py), and the supervisor alerts `ego_down` (critical).
Flying or returning (not holding over the pad, which needs no planner), the
route is dropped and the drone holds; exploration and the return are paused,
not retried: no route is accepted (`route_refusal`), a failed route home is
not counted, and no exploration start or route home is asked for. Still down
after `ego_down_land_s`, the drone lands at the nearest safe site the bridge
finds (`away_site`, with its peer and foreign-pad checks), alerting
`landing_away`; with none it holds, and the low-battery paths and the
emergency landing at the critical level stay as they are. Back before that
(`ego_recovered`), the objective resumes from a fresh plan: exploration if
it was exploring (or held for a blocked-exploration retry), the return with
a fresh route and count. An operator task is broken off, an operator goal
dropped; neither resumes, nor does anything after an operator stop.

No-plan scouting has a separate bounded escalation: after no_plan_return_s
without an executable path it returns; after no_plan_land_s of refused return
it lands away. With no qualified away site it may descend vertically onto
observed flat ground directly below, checked below the underside and clear
of peers/foreign pads by the bridge; otherwise it holds with a critical
operator alert. EGO owns outages but recovery preserves this return reason.
Battery emergencies still take precedence.

The supervisor decides; the bridge carries out the actions it returns. No ROS.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

from adapters.drone_battery import (
    LAND_NOW,
    NO_ACTION,
    RETURN,
    DroneBattery,
    battery_verdict,
    time_needed_home,
)
from adapters.drone_config import DroneConfig
from adapters.flight_state import (
    AIRBORNE,
    EMERGENCY_LANDING,
    FLYING,
    LANDED,
    LANDING,
    RETURNING,
    TAKING_OFF,
    FlightStateMachine,
    takeoff_check,
)
from adapters.landing_ground import LandingCheck

LANDED_REASON = "the drone is landed; take off first"
RELAUNCH_CANCELLED = "automatic relaunch cancelled by operator stop"
TOUCHDOWN_SETTLE_S = 1.0
TOUCHDOWN_HEIGHT_M = 0.15
LANDING_STALL_S = 20.0
LANDING_PROGRESS_M = 0.1
LANDING_SITE_TOLERANCE_M = 0.2
# A critical landing on a site away from the drone flies there level at its
# altitude (the bridge checked that approach, within 3 m) and descends only
# once over it (review r0 C1); if it is not there within this, it descends
# where it is. 3 m at the relay's ~1 m/s position tracking, with margin.
EMERGENCY_APPROACH_S = 10.0
# A landing descends only once the drone has slowed to this over its site
# (diag-drone3 §3: the return's landing began at about 2 m/s).
LANDING_SETTLE_MPS = 0.2
# A route home that failed again with no progress toward home is asked for
# again after this (operator policy after diag-drone6 §5.1); the first
# failure, and one after RETURN_PROGRESS_M closer to home (straight line)
# than the last, are retried at once. EGO's occupied-start retreat runs
# before a route fails.
RETURN_RETRY_BACKOFF_S = 3.0
RETURN_PROGRESS_M = 2.0
# The collision alert clears after this long with no contact, and at touchdown.
COLLISION_CLEAR_S = 10.0
# Every route is refused while EGO-Planner is down.
EGO_DOWN_REASON = "the trajectory planner (EGO-Planner) is down"
# EGO back this long is stable: the `ego_recovered` notice clears, and a
# later outage gets a whole landing grace of its own. An outage within this
# of the last recovery keeps the grace of the first (review r1 #2: short
# revivals must not keep postponing the landing).
EGO_STABLE_S = 30.0


@dataclass(frozen=True)
class Hold:
    x: float
    y: float
    z: float
    yaw: float


@dataclass(frozen=True)
class Arm:
    armed: bool


@dataclass(frozen=True)
class StopExploration:
    pass


@dataclass(frozen=True)
class StartExploration:
    # An automatic start's operator-takeover epoch (the drone bridge's
    # blocked-exploration restart, review r7 I1); None for any other start.
    automatic_epoch: int | None = None


@dataclass(frozen=True)
class FlyHome:
    reason: str = field(default="return route retry", compare=False)


@dataclass(frozen=True)
class CancelRoute:
    pass


@dataclass(frozen=True)
class LeaveFleet:
    pass


@dataclass(frozen=True)
class RejoinFleet:
    pass


@dataclass(frozen=True)
class Notice:
    """Something the bridge logs; no flight action."""

    message: str


@dataclass(frozen=True)
class FlightAlert:
    code: str
    level: str
    message: str


@dataclass(frozen=True)
class FlightInputs:
    now: float
    pose: tuple[float, float, float, float]
    speed_mps: float = 0.0
    # Filtered vertical speed of fresh odometry; None when the odometry is
    # stale or absent, which never counts as a touchdown.
    climb_mps: float | None = None
    armed: bool = False
    colliding: bool = False
    exploring: bool = False
    home: tuple[float, float, float] | None = None
    home_route_m: float | None = None
    setpoints_lost: bool = False
    # While holding over the pad for a site (FlightSupervisor.holding_home):
    # the best site within the home tolerance, and the nearest safe one.
    home_site: LandingCheck | None = None
    away_site: LandingCheck | None = None
    # While landing: the site under the drone, and whether it passes the
    # home checks (an in-place descent's recharge, review r2 I3). Also, when
    # a no-plan return is refused past its bound with no away site: the
    # bridge's observed, flat, below-underside, peer/pad-clear vertical site.
    here_site: LandingCheck | None = None
    here_home: bool = False
    # While landing (not an emergency): why the site landed on is no longer
    # clear (a fresh peer on it, another robot's pad), or None.
    landing_blocked: str | None = None
    # Flying or returning: the fallback landing site the bridge last found
    # where the drone was (looked up every FALLBACK_SITE_PERIOD_S whatever
    # the battery), for the budget only; None when it has not found one.
    fallback_site: LandingCheck | None = None
    # Why EGO-Planner cannot plan (adapters/ego_health.py), or None while
    # its heartbeat lives.
    ego_down: str | None = None
    # Exploration stopped for the bridge's blocked-exploration retry (a hold
    # or a restart under way): scouting all the same.
    exploration_held: bool = False
    # EGO's invalidation generation (adapters/ego_health.py), read with
    # `ego_down`; None without a health monitor. Moved since the last tick,
    # with EGO up, an outage or restart came and went between two ticks.
    ego_generation: int | None = None
    # Scouting (including blocked/restarting), without a route accepted by
    # the flight controller. Planner "active" alone is not an executable path.
    no_plan: bool = False
    path_active: bool = False
    operator_epoch: int = 0
    scouting_replan_until: float = 0.0


class FlightSupervisor:
    def __init__(
        self, config: DroneConfig, battery: DroneBattery, now: float = 0.0
    ) -> None:
        self.config = config
        self.battery = battery
        self.operator_task: str | None = None
        self._machine = FlightStateMachine(now)
        self._last_now = float(now)
        self._alerts: dict[str, FlightAlert] = {}
        self._setpoint: tuple[float, float, float, float] | None = None
        self._target_z = 0.0
        self._ground_z: float | None = None
        self._landing_site: tuple[float, float, float | None] | None = None
        self._hold_since: float | None = None
        self._touch_since: float | None = None
        self._descent_z: float | None = None
        self._descent_since: float | None = None
        self._landing_stalled = False
        # A critical landing's level approach to its site: the altitude held
        # and until when (EMERGENCY_APPROACH_S); None when not approaching.
        self._approach: tuple[float, float] | None = None
        # The landing under way is on a qualified home site (it passed the
        # home checks): only its touchdown recharges (review r0 I7).
        self._recharge_authorized = False
        # The landing under way flies a level approach the bridge checked
        # (review r2 I3): only then may a critical crossing keep flying it.
        self._approach_checked = False
        # What the landing under way ends: "home" (a return's landing at
        # home), "away" (a landing away from home), or None (the operator's).
        # A taken site (landing_blocked) is chosen again accordingly.
        self._landing_return: str | None = None
        self._resume_exploration = False
        self._relaunch_due = False
        # An operator stop: no automatic relaunch until the next take-off.
        self._relaunch_cancelled = False
        self._return_attempts = 0
        # The pending retry of a failed route home (RETURN_RETRY_BACKOFF_S),
        # and the distance from home at the last failure.
        self._return_retry_at: float | None = None
        self._return_failed_m: float | None = None
        self._no_plan_since: float | None = None
        self._no_plan_epoch = 0
        self._no_plan_return = False
        self._no_plan_refused_since: float | None = None
        # Arrived home with no site to land on: holding over the pad.
        self._holding_home = False
        self._verdict = None
        # The time a landing on `FlightInputs.fallback_site` needs, reserve
        # included, at the last tick; None without a site (review r1).
        self._fallback_s: float | None = None
        self._collision_at: float | None = None
        # EGO-Planner down: since when (while airborne), why, and what to
        # resume when it is back ("explore", or None; a return resumes
        # whenever the drone is still returning).
        self._ego_down_since: float | None = None
        # When the outage the landing grace counts from began: the first of
        # outages less than EGO_STABLE_S apart.
        self._ego_outage_start: float | None = None
        self._ego_down_reason: str | None = None
        self._ego_resume: str | None = None
        self._ego_paused = ""
        self._ego_recovered_at: float | None = None
        # The EGO generation at the last tick.
        self._ego_generation_seen: int | None = None

    # ------------------------------------------------------------- queries

    @property
    def state(self) -> str:
        return self._machine.state

    @property
    def holding_home(self) -> bool:
        """Returning, arrived over the pad, waiting for a safe home site."""
        return self._holding_home and self.state == RETURNING

    @property
    def away_site_wanted(self) -> bool:
        """Flying, or returning and not holding over the pad, with the
        battery margin warning up or the return due: the bridge looks for a
        site to land on where the drone is (FlightInputs.away_site), whose
        landing the supervisor budgets (review r0 #3): flying, the return
        starts within the slack of it too; returning, the drone lands there
        once the time left no longer covers it or the trip home."""
        verdict = self._verdict
        return (
            (self.state == FLYING or self.state == RETURNING)
            and not self._holding_home
            and verdict is not None
            and (
                verdict.warning
                or verdict.action != NO_ACTION
                or verdict.remaining_s
                <= self._budget_s() + self.config.battery.return_slack_s
                or self._ego_landing_due(self._last_now)
                or self._no_plan_refused_since is not None
            )
        )

    @property
    def ego_down(self) -> bool:
        """EGO-Planner is down while the drone is airborne: nothing may
        plan a route or start exploring."""
        return self._ego_down_since is not None

    @property
    def budget_basis(self) -> str | None:
        """Which budget the return is held to, flying or returning:
        "landing_site" (the fallback site's landing costs more than the trip
        home), "home", or "home_no_site" (no fallback site known: the trip
        home only); None otherwise."""
        if self.state not in (FLYING, RETURNING) or self._verdict is None:
            return None
        if self._fallback_s is None:
            return "home_no_site"
        if self._fallback_s > self._verdict.needed_s:
            return "landing_site"
        return "home"

    @property
    def landing_site(self) -> tuple[float, float] | None:
        """Where a landing (not an emergency) is going, or None."""
        if self.state != LANDING or self._landing_site is None:
            return None
        return self._landing_site[0], self._landing_site[1]

    @property
    def takeoff_ground_z(self) -> float | None:
        """The ground the drone last took off from (or landed on), or None."""
        return self._ground_z

    def alerts(self) -> list[FlightAlert]:
        return list(self._alerts.values())

    def route_refusal(self, objective: str) -> str | None:
        """Why a route cannot be flown now, or None."""
        state = self.state
        if state == LANDED:
            return LANDED_REASON
        if state == TAKING_OFF:
            return "the drone is taking off"
        if state in (LANDING, EMERGENCY_LANDING):
            return "the drone is landing"
        if state == RETURNING and objective != "return_home":
            return "the drone is returning home"
        if self._ego_down_since is not None:
            return EGO_DOWN_REASON
        return None

    def telemetry(
        self,
        now: float,
        z: float | None = None,
        space_above_clear: bool | None = None,
    ) -> dict:
        verdict = self._verdict
        remaining = (
            verdict.remaining_s if verdict else self.battery.remaining_flight_s()
        )
        recharge = self.battery.recharge_remaining_s(now)
        check = takeoff_check(
            self.state,
            self.battery.charge,
            self.config.battery.takeoff_min,
            bool(space_above_clear),
            recharge,
        )
        return {
            "state": self.state,
            "battery_pct": round(self.battery.charge * 100.0, 1),
            "remaining_s": round(remaining, 1),
            "needed_home_s": round(verdict.needed_s, 1) if verdict else None,
            "margin_s": round(verdict.margin_s, 1) if verdict else None,
            "margin_warning": bool(
                verdict and verdict.warning and self.state in AIRBORNE
            ),
            "recharge_remaining_s": None if recharge is None else round(recharge, 1),
            "auto_relaunch": (
                self.config.battery.auto_relaunch and not self._relaunch_cancelled
            ),
            "operator_task": self.operator_task,
            "no_plan_s": (
                None
                if self._no_plan_since is None
                else round(max(0.0, now - self._no_plan_since), 1)
            ),
            "height_m": (
                round(z - self.config.base_height_m - self._ground_z, 2)
                if z is not None and self._ground_z is not None
                else None
            ),
            "alerts": [
                {"code": a.code, "level": a.level, "message": a.message}
                for a in self._alerts.values()
            ],
            "takeoff_ready": check.allowed,
            "takeoff_reason": check.reason,
            "fallback_needed_s": (
                None if self._fallback_s is None else round(self._fallback_s, 1)
            ),
            "budget_basis": self.budget_basis,
        }

    # ------------------------------------------------------------ commands

    def takeoff(self, inputs: FlightInputs, space_above_clear: bool):
        check = takeoff_check(
            self.state,
            self.battery.charge,
            self.config.battery.takeoff_min,
            space_above_clear,
            self.battery.recharge_remaining_s(inputs.now),
        )
        if not check.allowed:
            self._alert("takeoff_refused", "warn", f"Take-off refused: {check.reason}")
            return check.reason, []
        self._clear("takeoff_refused")
        self._clear("recharging")
        self._clear("no_recharge")
        self._holding_home = False
        x, y, z, yaw = inputs.pose
        self._ground_z = z - self.config.base_height_m
        self._landing_site = None
        self._target_z = z + self.config.takeoff_height_m
        self._hold_since = None
        self._relaunch_due = False
        self._relaunch_cancelled = False
        self._machine.go(TAKING_OFF, inputs.now)
        return None, [Arm(True), self._hold(x, y, z, yaw)]

    def land(
        self,
        inputs: FlightInputs,
        site: LandingCheck,
        qualified: bool = False,
        approach_checked: bool = False,
    ):
        """Land on `site`; `qualified`: it passed the home checks, so the
        touchdown recharges; `approach_checked`: the level flight to it was
        checked clear (the bridge's _approach_clear)."""
        state = self.state
        if state not in (TAKING_OFF, FLYING, RETURNING):
            return ("not flying" if state == LANDED else "already landing"), []
        x, y, z, yaw = inputs.pose
        if not site.safe:
            reason = site.reason or "no safe ground below"
            self._alert("no_safe_ground", "warn", f"Cannot land: {reason}; hovering")
            if state != FLYING:
                self._machine.go(FLYING, inputs.now)
            return reason, [CancelRoute(), StopExploration(), self._hold(x, y, z, yaw)]
        self._clear("no_safe_ground")
        self._clear("no_home_site")
        self._holding_home = False
        self._resume_exploration = self._resume_exploration or inputs.exploring
        self.operator_task = None
        self._landing_site = (site.x, site.y, site.ground_z)
        self._landing_return = None
        self._approach = None
        self._recharge_authorized = bool(qualified)
        self._approach_checked = bool(approach_checked)
        self._reset_descent()
        self._machine.go(LANDING, inputs.now)
        return None, [
            CancelRoute(),
            StopExploration(),
            LeaveFleet(),
            self._hold(site.x, site.y, z, yaw),
        ]

    def operator_return(self, inputs: FlightInputs):
        """Return Home from the operator; the bridge runs the MGG objective.
        Its landing is final: no automatic relaunch after the recharge (the
        drone landed on its pad in fleet6-integ6-r1, recharged and took off
        again 180 s later, ending the run hovering)."""
        if self.state in (FLYING, RETURNING):
            self._relaunch_cancelled = True
            self._relaunch_due = False
        if self.state == FLYING:
            self._resume_exploration = False
            self._holding_home = False
            self._begin_return()
            self.operator_task = None
            self._machine.go(RETURNING, inputs.now)
            return None, [StopExploration(), LeaveFleet()]
        if self.state == RETURNING:
            return None, []
        return self.route_refusal("return_home") or "not flying", []

    def blocked_return(self, inputs: FlightInputs, why: str):
        """Exploration stayed blocked after its retries (adapters/
        drone_blocked.py): fly home and land. Exploring resumes after the
        recharge and relaunch, from a fresh map."""
        if self.state != FLYING:
            return []
        self._resume_exploration = True
        self._holding_home = False
        self._begin_return()
        self.operator_task = None
        self._machine.go(RETURNING, inputs.now)
        self._alert(
            "blocked_return",
            "warn",
            f"Exploration blocked after its retries ({why}): returning home",
        )
        return [StopExploration(), LeaveFleet(), FlyHome(f"blocked exploration: {why}")]

    def stop(self, inputs: FlightInputs):
        """Hover in place. Never cuts the motors. Ends an operator task.

        Taking off, flying, returning, landing or landed, it cancels the
        automatic relaunch (a due one included) until the next operator
        take-off: after a stop the drone takes off only on a new operator
        command. Airborne, it hovers; a low-battery return and landing still
        follow. An emergency landing is left alone."""
        state = self.state
        if state not in (TAKING_OFF, FLYING, RETURNING, LANDING, LANDED):
            return []
        notice = []
        if self.config.battery.auto_relaunch and not self._relaunch_cancelled:
            notice = [Notice(RELAUNCH_CANCELLED)]
        self._relaunch_cancelled = True
        self._relaunch_due = False
        self._holding_home = False
        self._ego_resume = None
        self._no_plan_since = None
        self._no_plan_return = False
        self._no_plan_refused_since = None
        self._clear("no_plan")
        if state == LANDED:
            return notice
        self._resume_exploration = False
        self.operator_task = None
        return self._hover(inputs) + notice

    def start_operator_task(self, inputs: FlightInputs, task: str):
        """An operator task ("explore_region"): the drone leaves the fleet
        and its claims go while it is away (§3.5)."""
        refusal = self.route_refusal("navigate")
        if refusal is not None:
            return refusal, []
        self.operator_task = task
        return None, [LeaveFleet()]

    def end_operator_task(self, inputs: FlightInputs, resume_scouting: bool = True):
        """The task is done (or the operator ended it): back to scouting.
        Outside `flying` (a return or a landing took over) there is nothing
        to resume; without `resume_scouting` (the operator took the drone
        off its task: a goal, teleop) it hovers out of the fleet."""
        self.operator_task = None
        if self.state != FLYING or not resume_scouting:
            return []
        return [RejoinFleet(), StartExploration()]

    def route_finished(
        self,
        inputs: FlightInputs,
        objective: str,
        succeeded: bool,
        home_site: LandingCheck | None,
    ):
        if self.state != RETURNING or objective != "return_home":
            return []
        x, y, z, yaw = inputs.pose
        if not succeeded and self._ego_down_since is not None:
            # No planner ran it: no attempt; the return resumes when EGO
            # is back.
            return []
        if succeeded:
            self._begin_return()
            site = home_site or LandingCheck(False, x, y, None, "no check at home")
            if not site.safe:
                return self._hold_at_home(inputs, site.reason)
            # The bridge's home site is checked from the drone's pose,
            # approach included (_home_landing_site(approach_from=...)).
            return self._land_home(inputs, site)
        if self._no_plan_return and self._no_plan_refused_since is None:
            self._no_plan_refused_since = inputs.now
        self._return_attempts += 1
        distance = self._home_distance(inputs)
        progressed = (
            distance is not None
            and self._return_failed_m is not None
            and self._return_failed_m - distance >= RETURN_PROGRESS_M
        )
        self._return_failed_m = distance
        verdict = self._verdict
        margin = (
            f"; battery margin {verdict.margin_s:.0f} s over the trip home"
            if verdict is not None
            else ""
        )
        if self._return_attempts == 1 or progressed:
            self._return_retry_at = None
            when, actions = "retrying now", [
                FlyHome("route home failed; immediate retry")
            ]
        else:
            self._return_retry_at = inputs.now + RETURN_RETRY_BACKOFF_S
            when, actions = f"retrying in {RETURN_RETRY_BACKOFF_S:.0f} s", []
        self._alert(
            "return_retry",
            "warn",
            f"Route home failed (attempt {self._return_attempts}); {when}{margin}",
        )
        return actions

    # ---------------------------------------------------------------- tick

    def tick(self, inputs: FlightInputs, space_above_clear: bool = False):
        now = inputs.now
        dt = max(0.0, now - self._last_now)
        self._last_now = now
        self.battery.step(dt, inputs.armed, inputs.speed_mps, inputs.climb_mps or 0.0)
        self._verdict = battery_verdict(
            self.config.battery,
            self.battery.remaining_flight_s(),
            self._time_needed(inputs),
        )
        state = self.state
        fallback = inputs.fallback_site
        self._fallback_s = (
            self._away_needed_s(inputs, fallback)
            if state in (FLYING, RETURNING) and fallback is not None and fallback.safe
            else None
        )
        if state == LANDED:
            # On the pad nothing needs EGO: a generation moved here is no
            # change once airborne.
            if inputs.ego_generation is not None:
                self._ego_generation_seen = inputs.ego_generation
            if self.battery.update_recharge(now):
                self._clear("recharging")
                self._relaunch_due = (
                    self.config.battery.auto_relaunch and not self._relaunch_cancelled
                )
            if not self._relaunch_due:
                return []
            _reason, actions = self.takeoff(inputs, space_above_clear)
            return actions
        if inputs.colliding and state in (FLYING, RETURNING):
            self._collision_at = now
            self._alert("collision", "critical", "Collision while flying")
        elif inputs.colliding and self._collision_at is not None:
            # Still in contact (landing against something): not quiet yet.
            self._collision_at = now
        elif (
            self._collision_at is not None
            and now - self._collision_at >= COLLISION_CLEAR_S
        ):
            self._collision_at = None
            self._clear("collision")
        if inputs.setpoints_lost:
            self._alert("setpoints_lost", "warn", "Trajectory setpoints lost; hovering")
        else:
            self._clear("setpoints_lost")
        actions = self._ego_watch(inputs)
        if self.ego_down or inputs.path_active:
            self._no_plan_refused_since = None
        actions += self._airborne_tick(inputs, dt)
        actions += self._no_plan_watch(inputs)
        return self._ego_gate(actions)

    def _no_plan_watch(self, inputs: FlightInputs):
        """Bound airborne scouting without a usable path across MGG sessions.

        Battery/emergency and EGO health run first. Automatic blocked holds
        and restarts do not reset this clock; flight, an operator takeover,
        or an EGO outage do. The return uses the existing persistent retry.
        """
        if self._no_plan_epoch != inputs.operator_epoch:
            self._no_plan_since = None
            self._no_plan_epoch = inputs.operator_epoch
        if (
            self.state != FLYING
            or self.ego_down
            or not inputs.no_plan
            or inputs.path_active
        ):
            self._no_plan_since = None
            return []
        if self._no_plan_since is None:
            # An already blocked session has the existing retry ladder.
            # Start this clock only for active scouting, then keep it
            # through subsequent blocked holds/restarts until flight resumes.
            if not inputs.exploring:
                return []
            self._no_plan_since = inputs.now
        elapsed = inputs.now - self._no_plan_since
        from adapters.scouting_exclusions import SCOUTING_REPLAN_GRACE_S

        nominal = self._no_plan_since + self.config.no_plan_return_s
        # Only one bounded grace beyond the watchdog, never an endlessly
        # sliding deadline. Battery/emergency checks have already run.
        deadline = max(
            nominal,
            min(inputs.scouting_replan_until, nominal + SCOUTING_REPLAN_GRACE_S),
        )
        if inputs.now < deadline:
            return []
        actions = self.blocked_return(inputs, "no executable exploration path")
        self._no_plan_return = True
        self._alert(
            "no_plan",
            "warn",
            f"No executable exploration path for {elapsed:.0f} s: returning home",
        )
        return actions

    def _no_plan_landing_due(self, now: float) -> bool:
        return (
            self._no_plan_return
            and not self.ego_down
            and self._no_plan_refused_since is not None
            and now - self._no_plan_refused_since >= self.config.no_plan_land_s
        )

    def _airborne_tick(self, inputs: FlightInputs, dt: float):
        """Every state but landed: landing, the battery, the return."""
        now = inputs.now
        state = self.state
        verdict = self._verdict
        if state == LANDING and inputs.landing_blocked:
            return self._landing_site_taken(inputs, inputs.landing_blocked)
        if state == LANDING and verdict.action == LAND_NOW:
            site_x, site_y, ground = self._landing_site
            x, y, _z, _yaw = inputs.pose
            if math.hypot(x - site_x, y - site_y) > LANDING_SITE_TOLERANCE_M:
                if self._approach_checked:
                    # A checked level approach: kept, with its site and its
                    # qualification (review r1 I3).
                    return self._emergency(
                        inputs,
                        "battery critical during a checked landing approach",
                        site=LandingCheck(True, site_x, site_y, ground),
                        qualified=self._recharge_authorized,
                    )
                # Unchecked (review r2 I3): down where it is; a recharge
                # follows only if that site passes the home checks itself.
                here = inputs.here_site
                if inputs.here_home and here is not None and here.safe:
                    return self._emergency(
                        inputs,
                        "battery critical during landing approach",
                        site=here,
                        qualified=True,
                    )
                return self._emergency(
                    inputs, "battery critical during landing approach"
                )
        if state in (LANDING, EMERGENCY_LANDING):
            return self._descend(inputs, dt)
        if state == RETURNING and self._holding_home:
            return self._home_hold_tick(inputs, verdict)
        if verdict.action == LAND_NOW:
            return self._emergency(inputs, "battery critical")
        if state == TAKING_OFF:
            return self._climb(inputs, dt)
        if verdict.warning:
            self._alert(
                "battery_margin",
                "warn",
                f"Battery margin {verdict.margin_s:.0f} s over the trip home",
            )
        else:
            self._clear("battery_margin")
        landing = self._ego_land_if_due(inputs)
        if landing is not None:
            return landing
        if state == RETURNING:
            return self._returning_tick(inputs, verdict)
        site = inputs.away_site
        away_s = (
            self._away_needed_s(inputs, site)
            if state == FLYING and site is not None and site.safe
            else self._fallback_s
        )
        # The fallback landing costs more than the trip home (a site far
        # below, review r0 #3): the return starts within the slack of it.
        # Its site is the one the bridge found now, else the one it found
        # last (review r1: whatever the margin warning).
        by_site = (
            away_s is not None
            and away_s > verdict.needed_s
            and verdict.remaining_s <= away_s + self.config.battery.return_slack_s
        )
        if (verdict.action == RETURN or by_site) and state == FLYING:
            self._resume_exploration = self._resume_exploration or inputs.exploring
            self._begin_return()
            self._machine.go(RETURNING, now)
            abandoned = "; breaking off the operator task" if self.operator_task else ""
            self.operator_task = None
            if by_site:
                needed = (
                    f"the landing at the nearest safe site needs {away_s:.0f} s, "
                    f"the trip home {verdict.needed_s:.0f} s"
                )
            elif away_s is None:
                needed = (
                    f"{verdict.needed_s:.0f} s needed; no landing site known "
                    "nearby, home budget only"
                )
            else:
                needed = f"{verdict.needed_s:.0f} s needed"
            self._alert(
                "low_battery_return",
                "warn",
                f"Low battery: returning home ({verdict.remaining_s:.0f} s left, "
                f"{needed}, plus {self.config.battery.return_slack_s:.0f} s "
                f"slack){abandoned}",
            )
            return [
                StopExploration(),
                LeaveFleet(),
                FlyHome("low battery return budget"),
            ]
        return []

    # ------------------------------------------------------- EGO-Planner

    def _ego_watch(self, inputs: FlightInputs):
        """Airborne: EGO-Planner going down pauses what needs it, and its
        return resumes that (see the module docstring)."""
        now = inputs.now
        recovered = self._ego_recovered_at
        if recovered is not None and now - recovered >= EGO_STABLE_S:
            self._clear("ego_recovered")
            self._ego_recovered_at = None
        generation, seen = inputs.ego_generation, self._ego_generation_seen
        moved = generation is not None and seen is not None and generation != seen
        if generation is not None:
            self._ego_generation_seen = generation
        reason = inputs.ego_down
        if reason is None:
            if self._ego_down_since is not None:
                return self._ego_back(inputs)
            if not moved:
                return []
            # An outage or a restart, and EGO back, all between two ticks
            # (review r3 #2: ticks skip while a worker holds the goal
            # lock): consumed as any outage, its route dropped, and resumed
            # only by a fresh submission. The worker's own route, planned
            # before it, was refused at publication.
            actions = self._ego_lost(
                inputs, "an outage or a restart came and went between two ticks"
            )
            return actions + self._ego_back(inputs)
        if self._ego_down_since is None:
            return self._ego_lost(inputs, reason)
        if reason != self._ego_down_reason:
            self._ego_down_reason = reason
            self._alert_ego_down()
        return []

    def _ego_lost(self, inputs: FlightInputs, reason: str):
        if self._ego_recovered_at is None or self._ego_outage_start is None:
            self._ego_outage_start = inputs.now
        self._ego_down_since = inputs.now
        self._ego_down_reason = reason
        self._clear("ego_recovered")
        self._ego_recovered_at = None
        state = self.state
        actions = []
        if state == FLYING:
            if self.operator_task is not None:
                self._ego_paused = f"operator task {self.operator_task} broken off"
                self.operator_task = None
            elif inputs.exploring or inputs.exploration_held:
                self._ego_resume = "explore"
                self._ego_paused = "exploration paused"
            else:
                self._ego_paused = "hovering"
            actions = [CancelRoute(), StopExploration(), self._hold(*inputs.pose)]
        elif state == RETURNING and not self._holding_home:
            # The pending retry goes; the return resumes with a fresh route.
            self._return_retry_at = None
            self._ego_paused = "the return home paused"
            actions = [CancelRoute(), self._hold(*inputs.pose)]
        elif state == RETURNING:
            self._ego_paused = "holding over the pad for a home site"
        else:
            self._ego_paused = "not needed now"
        self._alert_ego_down()
        return actions

    def _alert_ego_down(self, then: str | None = None) -> None:
        if then is None:
            then = (
                f"landing at a safe site if it is not back within "
                f"{self.config.ego_down_land_s:.0f} s"
            )
        self._alert(
            "ego_down",
            "critical",
            f"Trajectory planner (EGO-Planner) down: {self._ego_down_reason}; "
            f"{self._ego_paused}; {then}",
        )

    def _ego_back(self, inputs: FlightInputs):
        down_s = inputs.now - self._ego_down_since
        self._ego_down_since = None
        self._ego_down_reason = None
        resume, self._ego_resume = self._ego_resume, None
        self._clear("ego_down")
        state = self.state
        if state == RETURNING and not self._holding_home:
            # EGO owns the outage, not the reason we were returning. A
            # recovered planner gets fresh attempts and a fresh refusal
            # grace, but must not erase the bounded no-plan escalation.
            no_plan_return = self._no_plan_return
            self._begin_return()
            self._no_plan_return = no_plan_return
            then, actions = "resuming the return home with a fresh route", [
                FlyHome("EGO recovered; resume return")
            ]
        elif state == FLYING and resume == "explore":
            then, actions = "resuming exploration with a fresh plan", [
                StartExploration()
            ]
        else:
            then, actions = "nothing to resume", []
        self._alert(
            "ego_recovered",
            "info",
            f"Trajectory planner (EGO-Planner) back after {down_s:.0f} s: {then}",
        )
        self._ego_recovered_at = inputs.now
        return actions

    def _ego_gate(self, actions):
        """While EGO-Planner is down nothing is asked to plan: a route home
        or an exploration start waits for it (a return resumes by itself)."""
        if self._ego_down_since is None:
            return actions
        kept = []
        for action in actions:
            if isinstance(action, StartExploration):
                self._ego_resume = "explore"
            elif not isinstance(action, FlyHome):
                kept.append(action)
        return kept

    def _ego_landing_due(self, now: float) -> bool:
        since = self._ego_outage_start
        return (
            self._ego_down_since is not None
            and since is not None
            and now - since >= self.config.ego_down_land_s
        )

    def _ego_land_if_due(self, inputs: FlightInputs):
        """Flying or returning with EGO-Planner down for `ego_down_land_s`:
        land at the nearest safe site the bridge found where the drone is
        (`away_site`), whose level approach it checked; no recharge follows.
        None when not due, or with no site: the drone holds, and the battery
        paths go on."""
        if not self._ego_landing_due(inputs.now):
            return None
        down_s = inputs.now - self._ego_outage_start
        site = inputs.away_site
        if site is None or not site.safe:
            why = "not looked up yet" if site is None else site.reason or "unknown"
            self._alert_ego_down(
                f"no safe landing site in reach ({why}): holding; emergency "
                "landing at the critical level"
            )
            return None
        home = inputs.home
        where = (
            f"{math.hypot(site.x - home[0], site.y - home[1]):.1f} m from home"
            if home is not None
            else "away from home"
        )
        _reason, actions = self.land(inputs, site, approach_checked=True)
        self._landing_return = "away"
        self._ego_resume = None
        self._clear("no_landing_site")
        self._clear("return_retry")
        self._alert_ego_down("landing at a safe site")
        self._alert(
            "landing_away",
            "warn",
            f"Trajectory planner down for {down_s:.0f} s: landing at a safe site "
            f"{where}; no recharge will follow",
        )
        return actions

    # ------------------------------------------------------------ internals

    def _alert(self, code: str, level: str, message: str) -> None:
        self._alerts[code] = FlightAlert(code, level, message)

    def _clear(self, code: str) -> None:
        self._alerts.pop(code, None)

    def _begin_return(self) -> None:
        self._no_plan_return = False
        self._no_plan_refused_since = None
        self._return_attempts = 0
        self._return_retry_at = None
        self._return_failed_m = None

    def _home_distance(self, inputs: FlightInputs) -> float | None:
        if inputs.home is None:
            return None
        x, y, z, _yaw = inputs.pose
        return math.dist((x, y, z), inputs.home)

    def _returning_tick(self, inputs: FlightInputs, verdict):
        """Returning, not holding over the pad (operator policy after
        diag-drone6 §5.1). While the battery covers the trip home and the
        reserve, a failed route home is asked for again once its backoff is
        over. The drone lands on the nearest safe site the bridge found
        where it is (`away_site`, given while `away_site_wanted`) once the
        time left no longer covers the costlier of the trip home and the
        landing there (review r0 #3), each with the reserve: so the landing
        away keeps the reserve even when its site costs more than the
        return's landing at home. With no site, once the trip home is not
        covered, it keeps returning, and the emergency landing at the
        critical level stays the last resort. A no-plan refusal deadline
        additionally allows controlled vertical landing on checked ground
        directly below, or a critical operator alert while holding.
        """
        site = inputs.away_site
        no_plan_due = self._no_plan_landing_due(inputs.now)
        if no_plan_due and (site is None or not site.safe):
            here = inputs.here_site
            x, y, z, _yaw = inputs.pose
            directly_below = (
                here is not None
                and here.safe
                and here.ground_z is not None
                and math.hypot(here.x - x, here.y - y) <= 1e-6
                and here.ground_z < z - self.config.base_height_m
            )
            if directly_below:
                _reason, actions = self.land(inputs, here)
                self._landing_return = "away"
                self._clear("return_retry")
                self._clear("no_landing_site")
                self._alert(
                    "landing_away", "warn", "no route and no site: vertical descent"
                )
                return actions
            why = (
                here.reason or "site is not directly below the drone's underside"
                if here is not None
                else "directly-under ground was not checked"
            )
            self._alert(
                "no_landing_site",
                "critical",
                f"No plan, no route and no site; vertical descent refused: {why}; "
                "holding between return retries; operator intervention required",
            )
            actions = [self._hold(*inputs.pose)]
            if (
                self._return_retry_at is not None
                and inputs.now >= self._return_retry_at
            ):
                self._return_retry_at = None
                actions.append(FlyHome("no safe landing site; return retry"))
            return actions
        if site is not None and site.safe:
            away_s = self._away_needed_s(inputs, site)
            if no_plan_due or verdict.remaining_s < max(verdict.needed_s, away_s):
                return self._land_away(
                    inputs, verdict, site, away_s, no_plan=no_plan_due
                )
            self._clear("no_landing_site")
        elif verdict.margin_s < 0.0 and site is not None:
            self._alert(
                "no_landing_site",
                "critical",
                f"Battery no longer covers the return ({verdict.remaining_s:.0f} s "
                f"left, {verdict.needed_s:.0f} s needed) and no safe landing site "
                f"in reach ({site.reason or 'unknown'}): still returning; "
                "emergency landing at the critical level",
            )
        elif verdict.margin_s >= 0.0 and not no_plan_due:
            self._clear("no_landing_site")
        if self._return_retry_at is not None and inputs.now >= self._return_retry_at:
            self._return_retry_at = None
            return [FlyHome("return retry backoff elapsed")]
        return []

    def _budget_s(self) -> float:
        """The costlier of the trip home and the fallback site's landing,
        each with the reserve (the home trip alone without a site)."""
        needed = self._verdict.needed_s if self._verdict is not None else 0.0
        return max(needed, self._fallback_s or 0.0)

    def _away_needed_s(self, inputs: FlightInputs, site: LandingCheck) -> float:
        """The time a landing on `site` needs, the reserve included: the
        approach, the descent to the site's ground and the settling
        (DroneConfig.landing_away_s)."""
        x, y, z, _yaw = inputs.pose
        ground = site.ground_z if site.ground_z is not None else z
        height = z - self.config.base_height_m - ground
        return (
            self.config.landing_away_s(math.hypot(site.x - x, site.y - y), height)
            + self.config.battery.reserve_s
        )

    def _land_home(self, inputs: FlightInputs, site: LandingCheck):
        _reason, actions = self.land(
            inputs, site, qualified=True, approach_checked=True
        )
        self._landing_return = "home"
        return actions

    def _landing_site_taken(self, inputs: FlightInputs, why: str):
        """The site of a landing under way (not an emergency) is no longer
        clear (review r0 #1): the descent stops where the drone is, which
        never climbs, and a site is chosen again. A landing away from home
        looks for another site where the drone is (or keeps returning), a
        landing at home holds for another home site, an operator landing
        hovers."""
        x, y, z, yaw = inputs.pose
        kind, self._landing_return = self._landing_return, None
        self._landing_site = None
        self._approach = None
        self._approach_checked = False
        self._recharge_authorized = False
        self._reset_descent()
        then = "hovering" if kind is None else "choosing another site"
        self._alert(
            "landing_site_taken",
            "warn",
            f"Landing site no longer clear ({why}): stopped the descent; {then}",
        )
        if kind is None:
            return self._hover(inputs)
        self._machine.go(RETURNING, inputs.now)
        self._holding_home = kind == "home"
        if kind == "home":
            return [self._hold(x, y, z, yaw)]
        # Back to the return: its route home is asked for again, and the
        # next tick lands at another site if one is still due.
        self._return_retry_at = None
        return [self._hold(x, y, z, yaw), FlyHome(f"landing site taken: {why}")]

    def _land_away(
        self,
        inputs: FlightInputs,
        verdict,
        site: LandingCheck,
        away_s: float,
        *,
        no_plan: bool = False,
    ):
        """Give up the return for a safe `site` where the drone is, while
        the reserve is intact. The bridge checked the level approach to it
        (_away_landing_site); no recharge follows."""
        home = inputs.home
        where = (
            f"{math.hypot(site.x - home[0], site.y - home[1]):.1f} m from home"
            if home is not None
            else "away from home"
        )
        _reason, actions = self.land(inputs, site, approach_checked=True)
        self._landing_return = "away"
        self._clear("no_landing_site")
        self._clear("return_retry")
        self._alert(
            "landing_away",
            "warn",
            (
                f"No plan and return refused for {self.config.no_plan_land_s:.0f} s"
                if no_plan
                else f"Battery no longer covers the return with a landing to spare "
                f"({verdict.remaining_s:.0f} s left; home needs "
                f"{verdict.needed_s:.0f} s, this site {away_s:.0f} s, reserve included)"
            )
            + f": landing at a safe site {where}; no recharge will follow",
        )
        return actions

    def _hold_at_home(self, inputs: FlightInputs, reason: str | None):
        """Arrived home with no site to land on: hold over the pad."""
        x, y, z, yaw = inputs.pose
        if inputs.home is not None:
            x, y = inputs.home[0], inputs.home[1]
        self._holding_home = True
        self._alert(
            "no_home_site",
            "warn",
            f"No safe landing site at home ({reason or 'unknown'}); "
            "holding over the pad",
        )
        return [CancelRoute(), StopExploration(), self._hold(x, y, z, yaw)]

    def _home_hold_tick(self, inputs: FlightInputs, verdict):
        """Holding over the pad: land on a home site once there is one. At
        the critical level, first (review r0 I2): an emergency landing on
        the home site if there is one, else on the nearest safe site the
        bridge found reachable level, else in place; the site chosen is
        kept through the approach (_emergency)."""
        site = inputs.home_site
        home_ok = site is not None and site.safe
        if verdict.action == LAND_NOW:
            self._holding_home = False
            if home_ok:
                return self._emergency(
                    inputs,
                    "battery critical; landing on the home site",
                    site=site,
                    qualified=True,
                )
            away = inputs.away_site
            if away is None or not away.safe:
                return self._emergency(
                    inputs, "battery critical with no safe landing site near home"
                )
            home = inputs.home or inputs.pose
            distance = math.hypot(away.x - home[0], away.y - home[1])
            self._alert(
                "no_recharge",
                "warn",
                f"Battery critical with no safe site at home: landing "
                f"{distance:.1f} m from home; no recharge will follow",
            )
            return self._emergency(
                inputs, "battery critical with no safe site at home", site=away
            )
        if home_ok:
            return self._land_home(inputs, site)
        # EGO-Planner down past its grace (review r1 #3): no route home
        # would come if the pad stays unusable; land at a safe site nearby.
        return self._ego_land_if_due(inputs) or []

    def _hover(self, inputs: FlightInputs):
        """An automatic hover preserves the intent to resume after recharge."""
        if self.state != FLYING:
            self._machine.go(FLYING, inputs.now)
        return [CancelRoute(), StopExploration(), self._hold(*inputs.pose)]

    def _hold(self, x, y, z, yaw) -> Hold:
        self._setpoint = (x, y, z, yaw)
        return Hold(x, y, z, yaw)

    def _time_needed(self, inputs: FlightInputs) -> float:
        if inputs.home is None:
            return self.config.battery.reserve_s
        x, y, z, _yaw = inputs.pose
        straight = math.dist((x, y, z), inputs.home)
        ground = self._ground_z if self._ground_z is not None else inputs.home[2]
        height = max(0.0, z - self.config.base_height_m - ground)
        return time_needed_home(
            self.config.battery,
            inputs.home_route_m,
            straight,
            self.config.cruise_mps,
            self.config.return_overhead_s(height),
        )

    def _climb(self, inputs: FlightInputs, dt: float):
        x0, y0, z_set, yaw0 = self._setpoint
        z_next = min(self._target_z, z_set + self.config.climb_mps * dt)
        actions = [self._hold(x0, y0, z_next, yaw0)]
        if inputs.pose[2] >= self._target_z - 0.1:
            if self._hold_since is None:
                self._hold_since = inputs.now
            elif inputs.now - self._hold_since >= self.config.takeoff_hold_s:
                self._machine.go(FLYING, inputs.now)
                actions.append(RejoinFleet())
                if self._resume_exploration:
                    self._resume_exploration = False
                    actions.append(StartExploration())
        else:
            self._hold_since = None
        return actions

    def _emergency(
        self, inputs: FlightInputs, why: str, site=None, qualified: bool = False
    ):
        """Land now: in place, or on `site` (a safe LandingCheck nearby).
        Only a `qualified` site (a home site, which passed the home checks)
        recharges; an emergency fallback never does, even by the pad."""
        x, y, z, yaw = inputs.pose
        ground = self._ground_z if self.state == TAKING_OFF else None
        if self._landing_site is not None:
            site_x, site_y, site_ground = self._landing_site
            if math.hypot(x - site_x, y - site_y) <= LANDING_SITE_TOLERANCE_M:
                ground = site_ground
        self._approach = None
        self._approach_checked = False
        self._recharge_authorized = bool(qualified and site is not None)
        if site is not None:
            if math.hypot(site.x - x, site.y - y) > LANDING_SITE_TOLERANCE_M:
                self._approach = (z, inputs.now + EMERGENCY_APPROACH_S)
            x, y, ground = site.x, site.y, site.ground_z
        self._holding_home = False
        self._clear("no_home_site")
        self._landing_site = (x, y, ground)
        self._reset_descent()
        self._machine.go(EMERGENCY_LANDING, inputs.now)
        self.operator_task = None
        self._alert("emergency_landing", "critical", f"Emergency landing: {why}")
        return [
            CancelRoute(),
            StopExploration(),
            LeaveFleet(),
            self._hold(x, y, z, yaw),
        ]

    def _reset_descent(self) -> None:
        self._touch_since = None
        self._descent_z = None
        self._descent_since = None
        self._landing_stalled = False

    def _descend(self, inputs: FlightInputs, dt: float):
        site_x, site_y, ground = self._landing_site
        x, y, z, _yaw = inputs.pose
        _sx, _sy, z_set, yaw_set = self._setpoint
        off_site = math.hypot(x - site_x, y - site_y) > LANDING_SITE_TOLERANCE_M
        if self._approach is not None:
            altitude, until = self._approach
            if off_site and inputs.now < until:
                # Level, at the altitude the approach was checked at.
                self._reset_descent()
                return [self._hold(site_x, site_y, altitude, yaw_set)]
            self._approach = None
            self._reset_descent()
            if off_site:
                self._alert(
                    "emergency_landing",
                    "critical",
                    "Emergency landing: the approach to the site did not "
                    "arrive in time; landing in place",
                )
                self._landing_site = (x, y, None)
                self._recharge_authorized = False
                site_x, site_y, ground = x, y, None
                off_site = False
        if self._descent_z is None or z <= self._descent_z - LANDING_PROGRESS_M:
            self._descent_z = z
            self._descent_since = inputs.now
            self._landing_stalled = False
        near_ground = ground is None or (
            abs(z - ground - self.config.base_height_m) <= TOUCHDOWN_HEIGHT_M
        )
        # A low vertical speed also occurs when the drone is blocked in midair.
        # Observed ground lets us distinguish that from a real touchdown.
        if (
            off_site or not near_ground
        ) and inputs.now - self._descent_since >= LANDING_STALL_S:
            if self.state == LANDING:
                self._alert(
                    "no_safe_ground",
                    "critical",
                    "Landing stalled away from observed ground; hovering",
                )
                if self._verdict.action == LAND_NOW:
                    return self._emergency(
                        inputs, "battery critical during stalled landing"
                    )
                return self._hover(inputs)
            if not self._landing_stalled:
                self._alert(
                    "no_safe_ground",
                    "critical",
                    "Emergency landing stalled away from observed ground",
                )
                self._landing_stalled = True
        if self.state == LANDING and (
            off_site or inputs.speed_mps > LANDING_SETTLE_MPS
        ):
            self._touch_since = None
            return [self._hold(site_x, site_y, z_set, yaw_set)]
        # Keep the target more than 0.2 m below every pose in the +/-0.15 m
        # touchdown band, including a pose below the observed ground.
        floor = (
            ground + self.config.base_height_m - 0.4
            if ground is not None
            else -math.inf
        )
        # Never an ascent, whatever ground the site claims (review r1 I2).
        floor = min(floor, z)
        z_next = max(floor, z_set - self.config.descent_mps * dt)
        actions = [self._hold(site_x, site_y, z_next, yaw_set)]
        touching = (
            near_ground
            and z_next < z - 0.2
            and inputs.climb_mps is not None
            and abs(inputs.climb_mps) < self.config.touchdown_speed_mps
        )
        if not touching:
            self._touch_since = None
        elif self._touch_since is None:
            self._touch_since = inputs.now
        elif inputs.now - self._touch_since >= TOUCHDOWN_SETTLE_S:
            actions += self._touchdown(inputs)
        return actions

    def _touchdown(self, inputs: FlightInputs):
        x, y, z, _yaw = inputs.pose
        self._ground_z = z - self.config.base_height_m
        self._machine.go(LANDED, inputs.now)
        self._landing_site = None
        self.operator_task = None
        self._collision_at = None
        self._ego_down_since = None
        self._ego_outage_start = None
        self._ego_down_reason = None
        self._ego_resume = None
        self._ego_recovered_at = None
        self._no_plan_since = None
        self._no_plan_return = False
        self._no_plan_refused_since = None
        for code in (
            "no_plan",
            "ego_down",
            "ego_recovered",
            "collision",
            "emergency_landing",
            "low_battery_return",
            "blocked_return",
            "exploration_blocked",
            "battery_margin",
            "setpoints_lost",
            "return_retry",
            "landing_away",
            "no_landing_site",
            "landing_site_taken",
            "retreat_stopped",
            "no_safe_ground",
            "no_home_site",
            "no_recharge",
        ):
            self._clear(code)
        home = inputs.home
        away = None if home is None else math.hypot(x - home[0], y - home[1])
        authorized, self._recharge_authorized = self._recharge_authorized, False
        if away is not None and away > self.config.home_tolerance_m:
            self._alert(
                "no_recharge",
                "warn",
                f"Landed {away:.1f} m from home (more than "
                f"{self.config.home_tolerance_m:g} m): no recharge",
            )
        elif away is not None and not authorized:
            self._alert(
                "no_recharge",
                "warn",
                f"Landed {away:.1f} m from home, but not on a qualified home "
                "site (clear for the next take-off): no recharge",
            )
        elif away is not None:
            self.battery.start_recharge(inputs.now)
            if self.battery.recharge_remaining_s(inputs.now) is not None:
                self._alert("recharging", "info", "Landed at home: recharging")
            else:
                self._relaunch_due = (
                    self.config.battery.auto_relaunch and not self._relaunch_cancelled
                )
        return [Arm(False)]
