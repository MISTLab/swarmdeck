"""The simulated time the adapter itself saw advance.

Every timer that judges a robot's behaviour (it stood idle, it did not move
as commanded, it made no progress along its route) counts these seconds, so
a stall of the adapter or a jump of the clock is never mistaken for a robot
standing or not moving. Nothing here imports ROS.

Measured, six robots driving (fleet6-integ3-r1, 2026-11-17): the executor
ticks of single robots did not run for 5 to 313 simulated seconds while the
clock ran on; the first tick afterwards judged the whole gap at once (161 m
"commanded in 2 s", five robots "idle for 120 s" at the same instant).
"""

from __future__ import annotations

# The longest step between two readings that counts as seen (s): five of the
# 0.2 s ticks that read the clock.
MAX_STEP_S = 1.0


class SeenClock:
    """Seconds accumulated over consecutive readings of a clock, each step
    counted up to ``MAX_STEP_S``: what passed unseen beyond that (a stalled
    process, a clock that jumped) and a clock that went back add nothing."""

    def __init__(self) -> None:
        self.seconds = 0.0
        # The step the last reading made, whole (0 for the first one).
        self.step = 0.0
        self._last: float | None = None

    def read(self, now: float) -> float:
        """Take one reading of the clock; the seconds seen so far."""
        self.step = 0.0 if self._last is None else now - self._last
        if self.step > 0.0:
            self.seconds += min(self.step, MAX_STEP_S)
        self._last = now
        return self.seconds
