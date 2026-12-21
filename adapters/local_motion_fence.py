"""Braking-aware velocity fence for spliced local paths (exploration v2).

A local path commits the robot to a prefix the planner will not change. The
robot must be able to stop before that prefix ends if no extension arrives in
time (§4.4 "Missed deadline"), whatever the controller asks for. The adapter
therefore caps Nav2's smoothed command at the final relay, and again from a
50 Hz watchdog between controller commands, to the largest speed ``v`` that
still stops in the remaining committed distance:

    v²/(2a) + v·tau ≤ remaining − margin

with ``a`` the deceleration the platform is trusted to reach, ``tau`` the
end-to-end latency from a pose to the driver and a .05 m margin. Angular
motion is scaled with linear motion and zeroed at the boundary. A path that
reaches the final goal is bounded by its commitment too: the planner
re-certifies only that, so the rest of the path may already be withdrawn
(v2-motionfix). Once its commitment reaches its end, stopping there is no
missed deadline. A path's own speed cap (MGG's 0.4 m/s over a crest) is
reached the same way by where it starts, ``v_cap`` in place of a stop:

    (v² − v_cap²)/(2a) + v·tau ≤ cap start − progress − margin

Platforms without measured bounds are unqualified: half their configured
speed and deceleration and at least .2 s of latency, logged once.

Nothing here imports ROS. Each bridge supplies:

``_local_motion_sample(frame)``
    ``((x, y), speed_mps | None, age_s)`` of the robot in ``frame``, or
    ``None`` when the pose is unavailable or stale. The age counts from the
    measurement, not its arrival (:func:`newer_sample`). A stale pose holds
    the relay at zero until a fresh one arrives.
``local_motion_fence_watchdog()``
    The 50 Hz timer callback, calling :func:`local_fence_tick` under the goal
    lock.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import time

from adapters.route_progress import (
    SEARCH_WINDOW_M,
    AmbiguousRouteProgress,
    RouteProgress,
    advance_route_progress,
)

MARGIN_M = 0.05
# Unqualified platforms: braking is trusted only to half the configured
# deceleration, and the latency is at least this.
UNQUALIFIED_LATENCY_S = 0.2
# For a bridge that declares no limit of its own. The simulated ground
# platforms declare theirs (adapter_sim RobotBridge.LOCAL_FENCE_LIMITS).
DEFAULT_MAX_SPEED_MPS = 0.6
# Conservative until a platform's braking is measured; peer_separation uses
# the same figure for a cancelled goal.
DEFAULT_DECELERATION_MPS2 = 0.5
DEFAULT_LATENCY_S = 0.2
# A pose older than this closes the relay (zero) until a fresh one arrives.
POSE_STALE_S = 0.5
WATCHDOG_PERIOD_S = 0.02


@dataclass(frozen=True)
class StampedSample:
    """A measurement and the monotonic time it was taken at."""

    value: tuple
    stamp_s: float
    measured_at: float


def newer_sample(previous, value, stamp_s, clock_now_s, received_at):
    """``value`` as a :class:`StampedSample`, or ``previous`` if unusable.

    The measurement time is the arrival time less the transport delay read
    on the ROS clock (``clock_now_s - stamp_s``, never negative), so a sample
    delivered late is as old as it really is. A sample without a readable
    stamp or clock, or stamped before ``previous``, is dropped.
    """
    if type(stamp_s) is not float or type(clock_now_s) is not float:
        return previous
    if not (math.isfinite(stamp_s) and math.isfinite(clock_now_s)):
        return previous
    if previous is not None and stamp_s < previous.stamp_s:
        return previous
    delay = max(0.0, clock_now_s - stamp_s)
    return StampedSample(tuple(value), stamp_s, received_at - delay)


def ros_clock_seconds(node) -> float | None:
    """The node clock now (simulation time under use_sim_time), or None."""
    try:
        nanoseconds = node.get_clock().now().nanoseconds
    except Exception:
        return None
    if type(nanoseconds) is not int:
        return None
    return nanoseconds * 1e-9


def _positive(value, default):
    try:
        parsed = float(value)
    except (TypeError, ValueError, OverflowError):
        return default
    if not math.isfinite(parsed) or parsed <= 0.0:
        return default
    return parsed


@dataclass(frozen=True)
class FenceBounds:
    """What the fence trusts about stopping this platform."""

    deceleration_mps2: float
    latency_s: float
    max_speed_mps: float
    qualified: bool
    margin_m: float = MARGIN_M

    def stopping_distance(self, speed_mps: float) -> float:
        """``v²/(2a) + v·tau + margin`` for the current speed ``v``."""
        v = abs(speed_mps)
        return (
            v * v / (2.0 * self.deceleration_mps2)
            + v * self.latency_s
            + (self.margin_m)
        )

    def braking_speed(self, remaining_m: float, end_mps: float = 0.0) -> float:
        """The positive root of ``(v² − end²)/(2a) + v·tau = remaining −
        margin``: the speed from which it is at ``end_mps`` there (stopped
        with 0); ``end_mps`` itself once there."""
        room = remaining_m - self.margin_m
        if not room > 0.0:
            return end_mps
        a, tau = self.deceleration_mps2, self.latency_s
        return math.sqrt((a * tau) ** 2 + end_mps * end_mps + 2.0 * a * room) - a * tau


def fence_bounds(
    max_speed_mps, deceleration_mps2, latency_s, *, qualified: bool
) -> FenceBounds:
    """Bounds from a platform's configured limits; unqualified ones are halved."""
    speed = _positive(max_speed_mps, DEFAULT_MAX_SPEED_MPS)
    decel = _positive(deceleration_mps2, DEFAULT_DECELERATION_MPS2)
    try:
        latency = max(0.0, float(latency_s))
    except (TypeError, ValueError, OverflowError):
        latency = DEFAULT_LATENCY_S
    if not math.isfinite(latency):
        latency = DEFAULT_LATENCY_S
    if qualified:
        return FenceBounds(decel, latency, speed, True)
    return FenceBounds(
        decel / 2.0, max(latency, UNQUALIFIED_LATENCY_S), speed / 2.0, False
    )


def _arcs(poses, *, planar):
    result = [0.0]
    for a, b in zip(poses, poses[1:]):
        if planar:
            result.append(result[-1] + math.hypot(b.x - a.x, b.y - a.y))
        else:
            result.append(
                result[-1]
                + math.sqrt((b.x - a.x) ** 2 + (b.y - a.y) ** 2 + (b.z - a.z) ** 2)
            )
    return result


def _components(cmd) -> tuple[float, ...]:
    values = []
    for part in ("linear", "angular"):
        vector = getattr(cmd, part)
        for axis in ("x", "y", "z"):
            value = float(getattr(vector, axis))
            values.append(value if math.isfinite(value) else 0.0)
    return tuple(values)


def _twist(template, values):
    out = type(template)()
    out.linear.x, out.linear.y, out.linear.z = values[:3]
    out.angular.x, out.angular.y, out.angular.z = values[3:]
    return out


class LocalMotionFence:
    """Caps relayed velocity so the robot stops within the committed prefix.

    ``arm`` follows the path the controller has accepted; ``invalidate``
    holds zero until the next ``arm``. ``observe`` measures progress along
    the armed path (monotone, 3D arc length, the unit of
    ``commit_length_m``). ``missed_count`` counts armed paths whose boundary
    forced braking; ``speed_cap_mps`` is the latest cap, for the planner's
    feedback.
    """

    def __init__(self, bounds: FenceBounds):
        self.bounds = bounds
        self.session_id: str | None = None
        self.path = None
        self.boundary_m = 0.0
        self.invalidated = True
        self.missed_count = 0
        self.missed_at: float | None = None
        self.speed_cap_mps = 0.0
        # The last command this fence let through, re-capped by the watchdog,
        # and when the controller sent it (time.monotonic()).
        self.last_output = None
        self.last_output_at = 0.0
        self._missed_counted = False
        self._arrival = False
        self._progress: RouteProgress | None = None
        self._points: tuple[tuple[float, float], ...] = ()
        self._planar: list[float] = [0.0]
        self._spatial: list[float] = [0.0]

    @property
    def armed(self) -> bool:
        return self.path is not None and not self.invalidated

    def _extension_progress(self, session_id, path):
        """Translate only the currently armed parent's exact retained branch."""
        from adapters.local_path import EXTEND

        old, progress = self.path, self._progress
        if (
            old is None
            or progress is None
            or self.invalidated
            or path.kind != EXTEND
            or session_id != self.session_id
            or path.session_id != old.session_id
            or path.epoch != old.epoch
            or path.extends_sequence_id != old.sequence_id
            or path.sequence_id <= old.sequence_id
            or path.plan.frame_id != old.plan.frame_id
        ):
            return None
        size = path.prefix_length
        matches = []
        for start in range(len(old.poses) - size + 1):
            end = start + size
            if (
                start <= progress.index < end - 1
                and old.poses[start:end] == path.poses[:size]
                and old.reverse[start:end] == path.reverse[:size]
                and self._spatial[end - 1] + 1e-9 >= self.boundary_m
            ):
                matches.append(
                    RouteProgress(
                        progress.index - start,
                        progress.distance_m - self._planar[start],
                        progress.offset_m,
                    )
                )
        return matches[0] if len(matches) == 1 else None

    def arm(self, session_id: str, path) -> None:
        """Bound motion by ``path``, the one the controller now executes."""
        if not session_id or getattr(path, "session_id", None) != session_id:
            raise ValueError("the path belongs to another session")
        transferred = self._extension_progress(session_id, path)
        if not self.armed or session_id != self.session_id:
            self.last_output = None
        poses = tuple(path.poses)
        self.session_id = session_id
        self.path = path
        self._points = tuple((p.x, p.y) for p in poses)
        self._planar = _arcs(poses, planar=True)
        self._spatial = _arcs(poses, planar=False)
        self.boundary_m = float(path.commit_length_m)
        # Stopping at the final goal is arrival, not a missed extension.
        self._arrival = (
            path.reaches_goal and self.boundary_m >= self._spatial[-1] - 1e-9
        )
        if path.reaches_goal:
            self.boundary_m = min(self.boundary_m, self._spatial[-1])
        self.invalidated = False
        self._missed_counted = False
        self._progress = transferred

    def invalidate(self) -> None:
        self.invalidated = True
        self.last_output = None

    def observe(self, robot_xy) -> float | None:
        """Progress of ``robot_xy`` along the armed path, or None."""
        if self.path is None:
            return None
        # The first sample of a path is joined anywhere along it: a later leg
        # only overstates progress, which brakes earlier, never later.
        window = SEARCH_WINDOW_M
        if self._progress is None:
            window = max(window, self._planar[-1])
        progress = advance_route_progress(
            self._points, robot_xy, self._progress, window, reject_ambiguous=True
        )
        if progress is None:
            return None
        self._progress = progress
        index = progress.index
        length = self._planar[index + 1] - self._planar[index]
        fraction = (progress.distance_m - self._planar[index]) / length if length else 0
        return self._spatial[index] + fraction * (
            self._spatial[index + 1] - self._spatial[index]
        )

    def limit(self, cmd, progress_m, speed_mps, now):
        """``cmd`` capped to stop before the boundary and to reach the path's
        own speed cap (MGG's over a crest) by where it starts, braking the
        same way; zero when not armed.

        ``progress_m`` is along the armed path (None: unknown, zero);
        ``speed_mps`` is the measured speed, if known: when it can no longer
        stop in time, every motion is zeroed.
        """
        values = _components(cmd)
        try:
            progress = float(progress_m)
        except (TypeError, ValueError, OverflowError):
            progress = math.nan
        if not self.armed or not math.isfinite(progress):
            self.speed_cap_mps = 0.0
            return _twist(cmd, (0.0,) * 6)
        # Hard direction invariant: never relay unauthorized reverse velocity on
        # a forward-only certified path, nor forward velocity on a pure reverse
        # escape path.
        reverse_flags = getattr(self.path, "reverse", ())
        if reverse_flags:
            if not any(reverse_flags) and values[0] < 0.0:
                values = (0.0, values[1], values[2], values[3], values[4], values[5])
            elif all(reverse_flags) and values[0] > 0.0:
                values = (0.0, values[1], values[2], values[3], values[4], values[5])
        remaining = self.boundary_m - progress
        root = self.bounds.braking_speed(remaining)
        cap = min(root, self.bounds.max_speed_mps)
        if self.path.speed_cap_mps > 0.0:
            cap = min(
                cap,
                self.bounds.braking_speed(
                    self.path.speed_cap_from_m - progress, self.path.speed_cap_mps
                ),
            )
        self.speed_cap_mps = cap
        try:
            speed = abs(float(speed_mps))
        except (TypeError, ValueError, OverflowError):
            speed = 0.0
        if not math.isfinite(speed):
            speed = 0.0
        commanded = math.hypot(values[0], values[1])
        overrun = root <= 0.0 or self.bounds.stopping_distance(speed) > remaining
        if (
            (overrun or commanded > root)
            and not self._arrival
            and not self._missed_counted
        ):
            self._missed_counted = True
            self.missed_count += 1
            self.missed_at = now
        if overrun:
            return _twist(cmd, (0.0,) * 6)
        if commanded > cap:
            scale = cap / commanded
            values = (
                values[0] * scale,
                values[1] * scale,
                values[2],
                values[3],
                values[4],
                values[5] * scale,
            )
        return _twist(cmd, values)


def bridge_local_fence(bridge) -> LocalMotionFence:
    """The bridge's fence, built from ``cfg["local_motion_fence"]`` on first use.

    Keys missing there come from the bridge class's ``LOCAL_FENCE_LIMITS``
    (its platforms' configured controller limits), then the module defaults.

    The first call also starts the bridge's 50 Hz fence watchdog.
    """
    fence = getattr(bridge, "_local_fence", None)
    if fence is None:
        cfg = {
            **(getattr(bridge, "LOCAL_FENCE_LIMITS", None) or {}),
            **((getattr(bridge, "cfg", None) or {}).get("local_motion_fence") or {}),
        }
        bounds = fence_bounds(
            cfg.get("max_speed_mps", DEFAULT_MAX_SPEED_MPS),
            cfg.get("deceleration_mps2", DEFAULT_DECELERATION_MPS2),
            cfg.get("latency_s", DEFAULT_LATENCY_S),
            qualified=bool(cfg.get("qualified", False)),
        )
        if not bounds.qualified:
            _warn(
                bridge,
                f"[{getattr(bridge, 'id', '?')}] local motion fence: unqualified "
                f"braking bounds; capped at {bounds.max_speed_mps:.2f} m/s, "
                f"{bounds.deceleration_mps2:.2f} m/s², {bounds.latency_s:.2f} s",
            )
        fence = LocalMotionFence(bounds)
        bridge._local_fence = fence
    if getattr(bridge, "_local_fence_timer", None) is None:
        create = getattr(getattr(bridge, "node", None), "create_timer", None)
        watchdog = getattr(bridge, "local_motion_fence_watchdog", None)
        if callable(create) and callable(watchdog):
            bridge._local_fence_timer = create(WATCHDOG_PERIOD_S, watchdog)
    return fence


def odometry_speed(msg) -> float | None:
    """Planar speed of an odometry message's twist, or None without one."""
    try:
        linear = msg.twist.twist.linear
        speed = math.hypot(float(linear.x), float(linear.y))
    except (AttributeError, TypeError, ValueError):
        return None
    return speed if math.isfinite(speed) else None


def _warn(bridge, message: str) -> None:
    try:
        bridge.node.get_logger().warn(message)
    except Exception:
        pass


def _fence_inputs(bridge, fence):
    if not fence.armed:
        return None, None
    sample = bridge._local_motion_sample(fence.path.plan.frame_id)
    if sample is None:
        return None, None
    xy, speed, age = sample
    try:
        progress = fence.observe(xy)
    except AmbiguousRouteProgress:
        # The caller owns the goal lock; cancel before any relay publication.
        fence.invalidate()
        executor = getattr(bridge, "local_executor", None)
        if executor is not None and executor.session_id == fence.session_id:
            executor.progress_ambiguous()
        elif executor is None:
            bridge.fence_local_motion("ambiguous route progress")
        return None, speed
    if progress is None:
        return None, speed
    if speed is not None:
        # The robot kept moving since the pose was taken.
        progress += abs(speed) * max(0.0, age)
    return progress, speed


def local_fence_command(bridge, cmd, now: float | None = None):
    """The command the relay may publish. Caller holds the goal lock.

    Without a fence (legacy routes, other platforms) ``cmd`` passes unchanged.
    """
    fence = getattr(bridge, "_local_fence", None)
    if fence is None or fence.path is None:
        return cmd
    if now is None:
        now = time.monotonic()
    out = fence.limit(cmd, *_fence_inputs(bridge, fence), now)
    # Only a command the shared relay will publish may be re-capped later.
    fence.last_output = out if _relay_open(bridge) else None
    fence.last_output_at = now
    return out


def _relay_open(bridge) -> bool:
    """The shared relay's own publication checks (adapters/runtime.py)."""
    return (
        bool(getattr(bridge, "_nav_execution_enabled", False))
        and getattr(bridge, "nav_status", None) == "active"
        and getattr(bridge, "pub_cmd", None) is not None
        and not getattr(bridge, "_nav_route_blocked", False)
    )


def local_fence_tick(bridge, now: float | None = None) -> bool:
    """Re-cap the last relayed command as the robot advances. Caller locks.

    Publishes only a reduction of what the relay last let through, so a
    controller that stops publishing is never kept alive here. True when it
    published.
    """
    fence = getattr(bridge, "_local_fence", None)
    last = getattr(fence, "last_output", None)
    if last is None or fence.path is None:
        return False
    if not _relay_open(bridge):
        # A held or closed relay waits for a fresh controller command.
        fence.last_output = None
        return False
    if now is None:
        now = time.monotonic()
    out = fence.limit(last, *_fence_inputs(bridge, fence), now)
    if _components(out) == _components(last):
        return False
    fence.last_output = out
    bridge.pub_cmd.publish(out)
    return True
