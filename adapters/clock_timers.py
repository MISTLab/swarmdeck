"""The simulation adapter's periodic callbacks, run as its clock moves.

Each /clock message runs every callback whose period has passed on the node's
clock since it last ran, once. They replace the executor's own timers:
rclpy's EventsExecutor calls a simulation-time timer before it is due while
its thread is overloaded, hundreds of times a second, and every early call
moves that timer's next due time one period on. After five seconds of that a
0.2 s timer is not due again for forty: no tick, no watchdog and no feedback
for as long, with the clock and every subscription running normally.

Measured (swarmdeck-sim:lane, rclpy 7.1.11, 2026-11-17): a 5 s burst of
callbacks worth 120 % of the thread called six robots' 0.2 s timers 46 times a
second each and left them silent for the next 40 simulated seconds; in
fleet6-integ3-r1 the adapter's timers did not fire for 968 of 1445 s.
"""

from __future__ import annotations

import threading

# A callback is due this much before its period is up (s): /clock steps are
# 0.1 s, and a period of 0.2 s must not wait for a third step.
EARLY_S = 1e-6


class ClockTimer:
    """What ``Node.create_timer`` returns, as far as the adapter uses it."""

    def __init__(self, period_s: float, callback, clock_s):
        self.timer_period_ns = int(period_s * 1e9)
        self.callback = callback
        self._clock_s = clock_s
        self._cancelled = False
        self.reset()

    def cancel(self) -> None:
        self._cancelled = True

    def is_canceled(self) -> bool:
        return self._cancelled

    def reset(self) -> None:
        """Due one period from now again, as a reset rclpy timer is."""
        self._cancelled = False
        self._last = self._clock_s() if self._clock_s is not None else None

    def due(self, now_s: float) -> bool:
        if self._cancelled:
            return False
        if self._last is None or now_s < self._last:  # First reading; clock reset.
            self._last = now_s
            return False
        if now_s - self._last < self.timer_period_ns * 1e-9 - EARLY_S:
            return False
        self._last = now_s
        return True


class ClockTimers:
    """``create_timer`` for a node on simulation time. ``run(now_s)`` is the
    /clock callback's whole work, exposed for tests."""

    def __init__(self, node=None, clock_s=None):
        self._timers: list[ClockTimer] = []
        self._lock = threading.Lock()
        self._clock_s = clock_s
        self._create_timer = getattr(node, "create_timer", None)
        if node is not None:
            from rclpy.qos import QoSProfile, QoSReliabilityPolicy
            from rosgraph_msgs.msg import Clock

            if clock_s is None:
                self._clock_s = lambda: node.get_clock().now().nanoseconds * 1e-9
            node.create_subscription(
                Clock,
                "/clock",
                lambda _msg: self.run(self._clock_s()),
                QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT),
            )

    def create_timer(self, timer_period_sec, callback, *args, **kwargs):
        if args or kwargs:
            # A timer on another clock, or in a callback group: the node's own.
            return self._create_timer(timer_period_sec, callback, *args, **kwargs)
        timer = ClockTimer(timer_period_sec, callback, self._clock_s)
        with self._lock:
            self._timers.append(timer)
        return timer

    def run(self, now_s: float) -> int:
        """Run each callback that is due at ``now_s``; how many ran."""
        with self._lock:
            timers = list(self._timers)
        ran = 0
        for timer in timers:
            if timer.due(now_s):
                timer.callback()
                ran += 1
        return ran
