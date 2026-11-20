"""Attitude guard: fail the active route when the chassis tips, on every bridge.

diag-nav (2026-09-23, SubT finals world): robots pushed into walls climbed
them and flipped. robot_0 went nose-up through -31 and -48 degrees and over
backwards; robot_1 reached -34.5 and then -58.6 degrees of pitch while the
controller kept commanding 0.05-0.13 m/s forward and the body moved about
1 mm per 0.1 s. Nothing watched attitude, so only the 20-30 s progress
checks ever stopped it.

Three rules, evaluated only while a controller goal is active:

``tilt_limit_deg`` (default 25) fails the route recoverably for bounded replans.
``tilt_terminal_deg`` (default 30) fails terminally, requiring the operator.
``tilt_rise_deg`` within ``tilt_rise_window_s`` with less than
``tilt_rise_min_progress_m`` of horizontal motion (10 degrees, 3 s, 0.1 m)
fails recoverably when the robot starts climbing without progress.
A zero limit disables the guard; a zero terminal disables only that rule.

Tilt is the angle between the body's up axis and the frame's up axis, so it
combines roll and pitch. Nothing here imports ROS. Each bridge supplies
``_attitude_sample()`` (the robot's x, y, roll and pitch, or ``None``) and
``_fail_route_progress(generation, reason)``; the shared runtime watchdog
calls ``tilt_guard_tick`` at 20 Hz under a non-blocking ``_goal_lock``. The
simulation and ROS 2 bridges supervise their accepted goal handle; ROS 1,
which has neither a handle nor a goal lock, names its active move_base or
topic goal through ``_tilt_guard_goal()`` and never waits in the tick.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import logging
import math
import time

_LOG = logging.getLogger(__name__)

DEFAULT_LIMIT_DEG = 25.0
DEFAULT_TERMINAL_DEG = 30.0
DEFAULT_RISE_DEG = 10.0
DEFAULT_RISE_WINDOW_S = 3.0
DEFAULT_RISE_MIN_PROGRESS_M = 0.1
# Rising form only; exploration.py also recognizes the recoverable limit form.
RISING_REASON_PATTERN = r"\btilt rising\b[^;]*\bwithout progress\b"
REASON_LIMIT = 160


def is_terminal_tilt(reason) -> bool:
    """A failure at or past the terminal limit, whoever found it: the guard,
    a controller failure met there, or a tilt retreat that reached it."""
    return isinstance(reason, str) and "terminal limit" in reason


@dataclass(frozen=True)
class AttitudeSample:
    """The robot's horizontal position and attitude, radians."""

    x: float
    y: float
    roll: float
    pitch: float

    @property
    def tilt(self) -> float:
        # The body up axis has a world-up component of cos(roll) * cos(pitch).
        up = math.cos(self.roll) * math.cos(self.pitch)
        return math.acos(max(-1.0, min(1.0, up)))


def roll_pitch_of(q) -> tuple[float, float]:
    """Roll and pitch (ZYX Euler) from a ROS quaternion-like object."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x**2 + q.y**2))
    sin_pitch = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    return roll, math.asin(sin_pitch)


def _bounded(value, default):
    try:
        parsed = float(value)
    except (TypeError, ValueError, OverflowError):
        return default
    return parsed if math.isfinite(parsed) and parsed >= 0.0 else default


def _limit_deg(value, key="tilt_limit_deg", default=DEFAULT_LIMIT_DEG) -> float:
    """A usable absolute limit: degrees in [0, 90], 0 disabling the guard.

    Anything else (above 90 the rule could never fire, or non-finite,
    negative, non-numeric) is logged and replaced by the default.
    """
    try:
        parsed = float(value)
    except (TypeError, ValueError, OverflowError):
        parsed = math.nan
    if isinstance(value, bool) or not (math.isfinite(parsed) and 0.0 <= parsed <= 90.0):
        _LOG.warning(
            "%s %r is not in [0, 90] degrees; using %s",
            key,
            value,
            default,
        )
        return default
    return parsed


def _attitude_text(sample: AttitudeSample) -> str:
    # Whole degrees as integers, so a level axis never reads "-0°".
    return (
        f"roll {round(math.degrees(sample.roll))}°, "
        f"pitch {round(math.degrees(sample.pitch))}°"
    )


class TiltGuard:
    """Fires once per controller goal when the chassis tips.

    ``observe`` is called periodically with the goal it supervises; any other
    goal, or none, restarts the history, so a rise can never be inherited by a
    later goal. A limit of zero disables the guard.
    """

    def __init__(
        self,
        limit_deg: float = DEFAULT_LIMIT_DEG,
        rise_deg: float = DEFAULT_RISE_DEG,
        rise_window_s: float = DEFAULT_RISE_WINDOW_S,
        rise_min_progress_m: float = DEFAULT_RISE_MIN_PROGRESS_M,
        *,
        terminal_deg: float = DEFAULT_TERMINAL_DEG,
    ):
        limit = _limit_deg(limit_deg)
        fallback = max(DEFAULT_TERMINAL_DEG, limit)
        terminal = _limit_deg(terminal_deg, "tilt_terminal_deg", fallback)
        if 0 < terminal < limit:
            _LOG.warning(
                "tilt_terminal_deg %s is below tilt_limit_deg %s; using %s",
                terminal,
                limit,
                fallback,
            )
            terminal = fallback
        self.limit = math.radians(limit)
        self.terminal = math.radians(terminal)
        self.rise = math.radians(_bounded(rise_deg, DEFAULT_RISE_DEG))
        self.window_s = _bounded(rise_window_s, DEFAULT_RISE_WINDOW_S)
        self.min_progress_m = _bounded(rise_min_progress_m, DEFAULT_RISE_MIN_PROGRESS_M)
        self.reset()

    @property
    def enabled(self) -> bool:
        return self.limit > 0.0

    def reset(self) -> None:
        self._goal = None
        self._history: deque[tuple[float, AttitudeSample]] = deque()
        self._fired = False

    def terminal_reason(self, sample: AttitudeSample | None) -> str | None:
        """The guard's terminal failure when ``sample`` stands past the
        terminal limit, whatever goal there is; otherwise None."""
        if sample is None or not self.enabled or self.terminal <= 0:
            return None
        tilt = sample.tilt
        if not (math.isfinite(tilt) and tilt > self.terminal):
            return None
        return (
            f"tilt {math.degrees(tilt):.0f}° exceeds the "
            f"{math.degrees(self.terminal):.0f}° terminal limit ({_attitude_text(sample)})"
        )[:REASON_LIMIT]

    def observe(self, now: float, sample: AttitudeSample | None, goal) -> str | None:
        """Record one sample for ``goal``; return the failure reason once."""
        if not self.enabled or goal is None:
            self.reset()
            return None
        if not _same_goal(goal, self._goal):
            self.reset()
            self._goal = goal
        if sample is None or self._fired:
            return None
        tilt = sample.tilt
        if not math.isfinite(tilt):
            return None
        history = self._history
        while history and now - history[0][0] > self.window_s:
            history.popleft()
        history.append((now, sample))
        terminal = self.terminal_reason(sample)
        if terminal is not None:
            self._fired = True
            return terminal
        if tilt > self.limit:
            self._fired = True
            text = (
                f"tilt {math.degrees(tilt):.0f}° past the "
                f"{math.degrees(self.limit):.0f}° limit ({_attitude_text(sample)}); replanning"
            )
            return text[:REASON_LIMIT]
        if self.rise <= 0.0:
            return None
        for then, earlier in history:
            rise = tilt - earlier.tilt
            moved = math.hypot(sample.x - earlier.x, sample.y - earlier.y)
            if rise > self.rise and moved < self.min_progress_m:
                self._fired = True
                text = (
                    f"tilt rising {math.degrees(rise):.0f}° in {now - then:.1f} s "
                    f"without progress ({moved:.2f} m; {_attitude_text(sample)})"
                )
                return text[:REASON_LIMIT]
        return None


def bridge_tilt_guard(bridge) -> TiltGuard:
    """The bridge's guard, built from its config on first use."""
    guard = getattr(bridge, "_tilt_guard", None)
    if guard is None:
        cfg = getattr(bridge, "cfg", None) or {}
        guard = TiltGuard(
            cfg.get("tilt_limit_deg", DEFAULT_LIMIT_DEG),
            cfg.get("tilt_rise_deg", DEFAULT_RISE_DEG),
            cfg.get("tilt_rise_window_s", DEFAULT_RISE_WINDOW_S),
            cfg.get("tilt_rise_min_progress_m", DEFAULT_RISE_MIN_PROGRESS_M),
            terminal_deg=cfg.get("tilt_terminal_deg", DEFAULT_TERMINAL_DEG),
        )
        bridge._tilt_guard = guard
    return guard


def _same_goal(goal, previous) -> bool:
    """Whether ``goal`` is the goal the guard already supervises.

    A goal is a controller goal handle (sim, ROS 2) or a ROS 1 goal
    generation. Handles compare by identity: rclpy's ``ClientGoalHandle``
    ``__eq__``/``__ne__`` read ``other.goal_id``, which raises on ``None`` and
    on generations. Generations are ints and compare by value.
    """
    if goal is previous:
        return True
    if type(goal) is int and type(previous) is int:
        return goal == previous
    return False


def tilt_guard_tick(bridge, now: float | None = None) -> bool:
    """One guard observation for ``bridge``; True when it failed the route.

    Supervises any accepted controller goal (``_goal_handle``) while
    ``nav_status`` is ``active``, or whatever the bridge's
    ``_tilt_guard_goal()`` names (ROS 1 has no goal handle). The caller holds
    ``_goal_lock`` where the bridge has one.
    """
    guard = bridge_tilt_guard(bridge)
    if not guard.enabled:
        return False
    if now is None:
        now = time.monotonic()
    supervised = getattr(bridge, "_tilt_guard_goal", None)
    if callable(supervised):
        # ROS 1 has no goal lock, and its supervised token IS the goal
        # generation: one read names the goal, and the failure can only reach
        # that goal. A replacement arriving while the attitude is read makes
        # _fail_route_progress reject it.
        goal = generation = supervised()
    elif getattr(bridge, "nav_status", None) == "active":
        # Sim and ROS 2: the caller holds _goal_lock, so neither can change.
        goal = getattr(bridge, "_goal_handle", None)
        generation = getattr(bridge, "_goal_generation", None)
    else:
        goal = None
    if goal is None:
        guard.observe(now, None, None)
        return False
    reason = guard.observe(now, bridge._attitude_sample(), goal)
    if reason is None:
        return False
    if not bridge._fail_route_progress(generation, reason):
        # The goal was replaced or finished meanwhile. Un-latch, so the next
        # tick judges whatever is active then instead of staying silent.
        guard.reset()
        return False
    return True
