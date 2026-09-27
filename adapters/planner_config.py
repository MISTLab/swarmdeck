"""MGG's configuration, reconciled against what MGG says it uses.

The drone adapter wants three things of MGG: an exploration region, an
exploration target, and whether the drone is out of the fleet auction.
MGG sets them through services (`set_exploration_region`,
`set_exploration_target`, `leave_fleet`) and publishes the configuration it
is actually using on `planner_config_state` (mgg_msgs/PlannerConfigState:
latched, republished after every applied change; contract:
planner-config-state-contract.md, drone scout Task 19 fix round 2).

The published state is the truth; a service reply is advisory. So each
setting is reconciled level-triggered (Reconciler):
- **Confirmed** means the latest state of the running planner holds the
  wanted value. Before MGG has published anything, nothing is known and
  nothing is confirmed.
- **The setter is called only while the state differs from the wanted
  value**, one call at a time. After its reply, or `timeout_s` without one,
  the state gets `settle_s` to show the change before another call. A call
  that runs late shows in the state and is simply corrected; calls
  overlapping at MGG are therefore harmless. Repeated mismatches back off
  (doubling from `backoff_s[0]` to `backoff_s[1]`), each distinct problem
  logged once.
- **A new incarnation** is a fresh planner at its initial configuration; it
  publishes it, and is brought to the wanted values like any mismatch.
  Nothing else is taken for a restart.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import threading
from typing import Any, Callable


class _Marker:
    def __init__(self, name: str) -> None:
        self.name = name

    def __repr__(self) -> str:
        return self.name


# No state published yet: nothing is known.
UNKNOWN = _Marker("UNKNOWN")
# The setting does not apply (no fleet to leave): any wanted value holds.
NOT_APPLICABLE = _Marker("NOT_APPLICABLE")
_UNSET = _Marker("UNSET")


def _point(p) -> tuple[float, float, float]:
    return (float(p.x), float(p.y), float(p.z))


def same(a, b, tol: float = 1e-6) -> bool:
    """Wanted and observed values compared, coordinates to `tol` metres."""
    if isinstance(a, tuple) and isinstance(b, tuple):
        return len(a) == len(b) and all(same(x, y, tol) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        try:
            return math.isclose(float(a), float(b), abs_tol=tol)
        except (TypeError, ValueError):
            return False
    return a == b


@dataclass(frozen=True)
class PlannerConfig:
    """One planner_config_state of the running planner, whole and immutable:
    whatever is judged from it (a setting confirmed, the generation a region
    was applied at, whether a plan used it) is judged from the same
    observation."""

    incarnation: int
    generation: int
    last_plan_generation: int
    region: tuple  # (active, low, high)
    target: tuple | None
    leaving: bool
    fleet_enabled: bool

    def setting(self, name: str):
        """A setting as reconciled: `leaving` is NOT_APPLICABLE without a
        fleet."""
        if name == "leaving" and not self.fleet_enabled:
            return NOT_APPLICABLE
        return getattr(self, name)


def _observed(snapshot: PlannerConfig | None, name: str):
    return UNKNOWN if snapshot is None else snapshot.setting(name)


class PlannerConfigObserver:
    """The latest planner_config_state of the running planner, as one
    immutable PlannerConfig (snapshot()).

    Incarnations are ordered (contract amendment A1: the planner process's
    start, wall-clock nanoseconds): a greater one is a restarted planner and
    is taken over; a smaller one is stale (a late message from an earlier
    planner, seen before or not) and is ignored and logged. Within one
    incarnation a lower generation is out of date and ignored (a republish
    keeps its generation). Stamps are not compared: a simulation reset
    restarts the clock with the planner."""

    def __init__(self, log: Callable[[str], None] | None = None) -> None:
        self._lock = threading.Lock()
        self._log = log
        self._snapshot: PlannerConfig | None = None
        self._stale_logged = None

    @property
    def incarnation(self):
        snapshot = self._snapshot
        return None if snapshot is None else snapshot.incarnation

    def on_state(self, message) -> None:
        try:
            observed = PlannerConfig(
                incarnation=int(message.incarnation),
                generation=int(message.generation),
                last_plan_generation=int(message.last_plan_generation),
                region=(
                    (True, _point(message.region_low), _point(message.region_high))
                    if message.region_active
                    else (False, None, None)
                ),
                target=_point(message.target) if message.target_active else None,
                leaving=bool(message.leaving_fleet),
                fleet_enabled=bool(message.fleet_enabled),
            )
        except (AttributeError, TypeError, ValueError):
            return
        stale_note = None
        with self._lock:
            current = self._snapshot
            if current is not None and observed.incarnation < current.incarnation:
                if observed.incarnation != self._stale_logged:
                    self._stale_logged = observed.incarnation
                    stale_note = (
                        "ignoring planner_config_state from planner "
                        f"{observed.incarnation}, older than the current planner "
                        f"{current.incarnation} (a late message, or a planner "
                        "restarted with its clock set back)"
                    )
            elif (
                current is not None
                and observed.incarnation == current.incarnation
                and observed.generation < current.generation
            ):
                return
            else:
                self._snapshot = observed
                return
        if stale_note is not None and self._log is not None:
            self._log(stale_note)

    def snapshot(self) -> PlannerConfig | None:
        """The running planner's configuration, or None before it has
        published anything."""
        with self._lock:
            return self._snapshot

    def region(self):
        """(active, low, high), or UNKNOWN."""
        return _observed(self.snapshot(), "region")

    def target(self):
        """The target point, None for none, or UNKNOWN."""
        return _observed(self.snapshot(), "target")

    def leaving(self):
        """Whether the drone is out of the auction; NOT_APPLICABLE without a
        fleet; UNKNOWN."""
        return _observed(self.snapshot(), "leaving")


class Reconciler:
    """One MGG setting (`field` of PlannerConfig) driven to the wanted value
    (see the module). `snapshot` reads the observer's current PlannerConfig;
    every judgement reads it once."""

    def __init__(
        self,
        name: str,
        client,
        build: Callable[[Any], Any],
        snapshot: Callable[[], PlannerConfig | None],
        field: str,
        log: Callable[[str], None],
        *,
        settle_s: float = 1.0,
        timeout_s: float = 5.0,
        backoff_s: tuple[float, float] = (0.5, 8.0),
    ) -> None:
        first, most = backoff_s
        if not 0.0 < first <= most:
            raise ValueError("backoff_s must be (first, most) with 0 < first <= most")
        self.name = name
        self.client = client
        self.build = build
        self.snapshot = snapshot
        self.field = field
        self.log = log
        self.settle_s = float(settle_s)
        self.timeout_s = float(timeout_s)
        self.backoff_s = (float(first), float(most))
        self._lock = threading.RLock()
        self._desired: Any = _UNSET
        self._in_flight = None  # (future, value, sent_at)
        self._next_call_at = 0.0
        self._delay = self.backoff_s[0]
        self._logged: str | None = None

    @property
    def desired(self):
        with self._lock:
            return None if self._desired is _UNSET else self._desired

    def _holds(self, observed, value) -> bool:
        if observed is UNKNOWN:
            return False
        return observed is NOT_APPLICABLE or same(observed, value)

    def is_confirmed(self, value, snapshot=_UNSET) -> bool:
        """MGG's published state (`snapshot`, or the current one) holds
        `value`, and it is the wanted one."""
        if snapshot is _UNSET:
            snapshot = self.snapshot()
        with self._lock:
            return (
                self._desired is not _UNSET
                and same(self._desired, value)
                and self._holds(_observed(snapshot, self.field), value)
            )

    def set(self, value, now: float) -> None:
        with self._lock:
            self._desired = value
            self.tick(now)

    def tick(self, now: float) -> None:
        with self._lock:
            if self._in_flight is not None:
                future, value, sent_at = self._in_flight
                if future.done():
                    self._in_flight = None
                    self._reply(future, value)
                elif now - sent_at >= self.timeout_s:
                    # Abandoned, not undone: if it runs later, the state
                    # shows it and it is corrected.
                    self._in_flight = None
                    self._note(f"no reply in {self.timeout_s:.0f} s")
                else:
                    return
                self._next_call_at = now + max(self.settle_s, self._delay)
                self._delay = min(self._delay * 2.0, self.backoff_s[1])
            if self._desired is _UNSET:
                return
            observed = _observed(self.snapshot(), self.field)
            if observed is UNKNOWN:
                return
            if self._holds(observed, self._desired):
                # Matched: a later mismatch (a restart) is acted on at once.
                self._delay = self.backoff_s[0]
                self._next_call_at = 0.0
                self._logged = None
                return
            if now < self._next_call_at or not self.client.service_is_ready():
                return
            value = self._desired
            try:
                future = self.client.call_async(self.build(value))
            except Exception as exc:
                self._note(str(exc) or type(exc).__name__)
                self._next_call_at = now + max(self.settle_s, self._delay)
                self._delay = min(self._delay * 2.0, self.backoff_s[1])
                return
            self._in_flight = (future, value, now)

    def _reply(self, future, value) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._note(str(exc) or type(exc).__name__)
            return
        if not getattr(result, "success", False):
            self._note(getattr(result, "message", "") or f"{value!r} refused")

    def _note(self, problem: str) -> None:
        """Log a problem once until the setting next holds."""
        if problem != self._logged:
            self._logged = problem
            self.log(
                f"{self.name}: {problem}; MGG does not hold the wanted value yet, "
                f"retrying with a backoff of up to {self.backoff_s[1]:.0f} s"
            )


def planner_config_for(bridge, namespace: str) -> PlannerConfigObserver:
    """The robot's one observer of MGG's planner_config_state, subscribed
    (reliable, transient local) by whichever feature needs it first."""
    existing = getattr(bridge, "planner_config", None)
    if isinstance(existing, PlannerConfigObserver):
        return existing
    from mgg_msgs.msg import PlannerConfigState
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    node = bridge.node

    def log(text):
        node.get_logger().warning(f"[{bridge.id}] MGG {text}")

    observer = PlannerConfigObserver(log)
    bridge.node.create_subscription(
        PlannerConfigState,
        f"{namespace.rstrip('/')}/planner_config_state",
        observer.on_state,
        QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        ),
    )
    bridge.planner_config = observer
    return observer
