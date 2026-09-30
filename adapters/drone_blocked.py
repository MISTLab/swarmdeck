"""An airborne drone whose exploration is blocked: retry, then return.

Run drone-3mps (diag-drone3 §1.5): exploration blocked 27 s after release,
and `blocked` was the end of it: the drone hovered by the gate for 546 s
until the low-battery return, although the Spot had crossed the gate
before the block (190-193 s; the block came at 219 s) and both ground
robots near it had left the hangar by about 300 s. The operator's
ruling: while flying, and while the battery allows, hold BLOCKED_HOLD_S,
then ask MGG for a fresh plan; up to BLOCKED_RETRIES times; then, at the
next block, return home at once and land (three holds in all, review r0 M2). Every step is logged and alerted by the bridge; an operator
command always wins.

BLOCKED_HOLD_S, 45 s: long enough for what blocked the drone to move on. The
ground fleet departs through the 3.3 m gate one robot every 30 s
(`fleet.departure.interval_s`), and in the run the Spot crossing the drone's
way was through the gate in 3 s. It is also long enough for the maps MGG
plans on to take in what the drone and the fleet have seen since. Three
holds are 135 s, 15 % of the scenario's 900 s battery, and each retry waits
for the battery verdict.

An automatic restart that has not started exploration within
BLOCKED_RESTART_S has failed: its retry stays spent and the next hold
begins. Operator starts are not bounded.

The retries are counted since the last scouting route that succeeded
(`progressed`): a drone that blocks again after real progress starts over.

Pure logic: `step` says what to do; the bridge acts.
"""

from __future__ import annotations

BLOCKED_HOLD_S = 45.0
# Each automatic restart must start exploration within this, or it counts as
# a failed retry (review r0 I6: with MGG away, a restart retried for ever
# and hid the block). The bridge's start retries back off 0.5 to 4 s, so
# this gives it about seven tries; an MGG plan takes 0.6 s (median).
BLOCKED_RESTART_S = 20.0
BLOCKED_RETRIES = 3
HOLD = "hold"
RETRY = "retry"
RETURN = "return"


class BlockedExplorationRetry:
    def __init__(
        self, hold_s: float = BLOCKED_HOLD_S, max_retries: int = BLOCKED_RETRIES
    ) -> None:
        self.hold_s = hold_s
        self.max_retries = max_retries
        self.retries = 0
        # The block being held for, and since when; the last block handled
        # (retried, returned from, or taken over by something else).
        self._block = None
        self._since: float | None = None
        self._handled = None

    def taken_over(self) -> None:
        """Something else has the drone: the block being held for is
        handled; nothing more is done for it."""
        if self._block is not None:
            self._handled = self._block
        self._block = self._since = None

    def progressed(self) -> None:
        """A scouting route succeeded: the retries are restored."""
        self.retries = 0

    def step(self, now: float, *, blocked: bool, block, may_act: bool) -> str | None:
        """HOLD when a block starts being held for, RETRY or RETURN when its
        hold ends, None otherwise. `block` identifies the blocked session;
        `may_act`: flying, no operator task or goal, the battery allows."""
        if not blocked or block == self._handled:
            self._block = self._since = None
            return None
        if not may_act:
            if self._block == block:
                self._handled = block
            self._block = self._since = None
            return None
        if self._block != block:
            if self.retries >= self.max_retries:
                # Retries spent: return now, not after a fourth hold.
                self._handled = block
                self._block = self._since = None
                return RETURN
            self._block, self._since = block, now
            return HOLD
        if now - self._since < self.hold_s:
            return None
        self._handled = block
        self._block = self._since = None
        if self.retries < self.max_retries:
            self.retries += 1
            return RETRY
        return RETURN
