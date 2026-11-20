"""Continuous v2 ground exploration, without reservation-driven stops."""

import time

from adapters.exploration import ExplorationEnds
from adapters.local_execution import local_executor
from adapters.tilt_guard import is_terminal_tilt

# A failed local session (120 s without motion, an exhausted controller
# recovery budget) is not exploration's end: only global guidance declares
# that. Exploration begins a fresh local session this long after one fails.
RESUME_DELAY_S = 5.0
# Except past the terminal tilt, which needs the operator: the guard's own
# failure there (is_terminal_tilt), and this, a retreat that ended there. A
# Scout Mini at 55 degrees was given a fresh session every 5 s for 250 s;
# each one's first path was cancelled at the guard's first look and logged
# as a trip, 58 in all (SubT, fleet6-integ4-r1 robot_3, 2026-11-17).
TERMINAL_TILT = "terminal tilt during local controller recovery"


class ContinuousExploration:
    """MggExploration's adapter protocol, backed by one local execution session."""

    def __init__(self, bridge, config):
        self.bridge = bridge
        self.executor = local_executor(bridge)
        self.executor.on_status_changed = self.on_status
        self.executor.on_guidance_changed = self.on_guidance
        self.executor.on_end = self._executor_ended
        self.active = False
        self.awaiting_terminal = False
        self.ended = 0
        self.end = None
        self.end_fresh = True
        self.status = "idle"
        self.reason = None
        self.teleop_paused = False
        # (monotonic time, goal generation) of a pending resume, else None.
        self._resume = None
        self.coordinator = None
        if config.get("peer_coordination", False):
            from adapters.peer_coordination import PeerCoordinator

            self.coordinator = PeerCoordinator(bridge, config)
        self.timer = bridge.node.create_timer(0.2, self.tick)

    @property
    def executing_plan(self):
        return self.executor.path.plan if self.active and self.executor.path else None

    @property
    def pending_plan(self):
        return None

    def start(self):
        with self.bridge._goal_lock:
            if self.active:
                return None
            # This is an operator takeover, not a lease stop. Use the bridge's
            # full cleanup (latched drive, escape, retreat and route display).
            self.bridge.cancel_goal()
            self.bridge.set_goal_pending_if_current(self.bridge._goal_generation)
            self.active, self.status, self.reason = True, "starting", None
            self.teleop_paused = False
            self._resume = None
            session = self.executor.begin("EXPLORE", self.bridge._goal_generation)
            if session is None:
                self.active = False
                self.status = "blocked"
                return self.executor.reason or "local execution unavailable"
            return None

    def stop(
        self,
        *,
        notify_planner=True,
        status="stopped",
        cancel_navigation=True,
        end=None,
        fresh=True,
    ):
        with self.bridge._goal_lock:
            if not self.active:
                return
            self.active = False
            self._resume = None
            self.status = status
            self.reason = end[1] if end is not None else status
            self.ended += 1
            self.end = end or (status, self.reason, False)
            self.end_fresh = fresh
            self.executor.end(self.reason)
            if (
                cancel_navigation
                and self.bridge._goal_generation == self.executor.generation
            ):
                self.bridge.cancel_goal()

    def _executor_ended(self, reason):
        if not (self.active and self.executor.mode == "EXPLORE"):
            return
        terminal = reason == TERMINAL_TILT or is_terminal_tilt(reason)
        if reason not in ("cancelled", "superseded") and not terminal:
            # A local failure: wait, then resume, unless anything else takes
            # the robot meanwhile (every such command moves the generation).
            self.status, self.reason = "waiting", reason
            self._resume = (
                time.monotonic() + RESUME_DELAY_S,
                self.bridge._goal_generation,
            )
            return
        self._ended("blocked" if terminal else "stopped", reason)

    def _ended(self, status, reason):
        self.active, self._resume = False, None
        self.status, self.reason = status, reason
        self.ended += 1
        self.end = (status, reason, False)

    def _resume_due(self):
        with self.bridge._goal_lock:
            if not self.active or self._resume is None:
                return
            due, generation = self._resume
            if generation != self.bridge._goal_generation:
                self._ended("stopped", "superseded")
                return
            if time.monotonic() < due:
                return
            # As an operator's Explore: the bridge's full cleanup, then a
            # fresh session with its own recovery budgets.
            self._resume = None
            self.bridge.cancel_goal()
            self.bridge.set_goal_pending_if_current(self.bridge._goal_generation)
            if self.executor.begin("EXPLORE", self.bridge._goal_generation) is None:
                self.status = "waiting"
                self.reason = self.executor.reason or "local execution unavailable"
                self._resume = (
                    time.monotonic() + RESUME_DELAY_S,
                    self.bridge._goal_generation,
                )

    def on_guidance(self, msg):
        if not self.active:
            return
        # The executor has already fenced session identity and sequence.
        # Global guidance alone owns exploration exhaustion; the local grid
        # only routes toward its target and cannot prove exhaustion itself.
        if msg.kind == 2:
            terminal = (
                "locally_exhausted" if self.coordinator is not None else "complete"
            )
            self.stop(
                status=terminal,
                end=(terminal, "global exploration complete", True),
            )

    def on_status(self, msg):
        if not self.active:
            return
        # Local planner states are not the adapter's exploration-status wire.
        # A blocked local cycle is a wait, not a terminal exploration failure.
        self.status = "exploring" if msg.status == "moving" else "waiting"
        self.reason = msg.reason

    def tick(self):
        # The executor owns the feedback timer, including ordinary objectives.
        self._resume_due()
        if self.coordinator is not None:
            self.coordinator.tick()

    def end_state(self):
        with self.bridge._goal_lock:
            return ExplorationEnds(
                self.active,
                self.awaiting_terminal,
                self.ended,
                self.end,
                self.end_fresh,
            )

    def drop_awaited_terminal(self):
        return False

    def pause_for_teleop(self):
        self.stop(status="stopped", end=("stopped", "teleop", False))
        self.teleop_paused = True

    def note_teleop_packet(self):
        # No automatic session revival after operator takeover.
        if self.active:
            self.pause_for_teleop()

    def controller_accepted(self, goal_generation):
        pass  # Physical acceptance/arming is owned by the bridge, not a lease.

    def controller_finished(self):
        pass  # Local splice results carry identity through the bridge instead.

    def recovery_remaining(self, goal_generation):
        if self.active:
            return self.executor.recovery_remaining(goal_generation)
        return None

    def wake(self, delay_s=0.0):
        self.tick()
