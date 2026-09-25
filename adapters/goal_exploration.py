"""Explore toward a waypoint the planner cannot route to yet, then go there.

A navigate objective sent with ``explore_if_unknown`` that MGG refuses for a
reason exploring can fix is handed here instead of failing: the goal is not
linked to the explored map or has no mapped ground under it, the graph is
still empty, or the robot's own pose cannot be linked to it yet. This sets
the goal as MGG's exploration target, which biases exploration toward it
softly, and runs ordinary exploration. Every few seconds it asks MGG, without
driving, whether a route exists yet; once one does, exploration stops and the
goal is navigated to like any other. The probe route is reused only for that
handoff while its goal and map identity still match; otherwise it is replanned.
Exploration running out first fails the goal with that reason; any operator
command ends it quietly.
"""

from __future__ import annotations

from contextlib import nullcontext
from copy import deepcopy
import threading
import time

# MGG refusals that mean "the planner cannot route the robot there yet, and
# exploring may fix it", as opposed to a planner, map or robot fault (stale
# odometry, an unavailable map) that exploring would not fix.
EXPLORABLE_REFUSAL_PHRASES = (
    "goal cannot be linked",
    "no mapped ground under the goal",
    "no route over the global graph reaches the goal",
    "current pose cannot be linked",
    "the global graph is empty",
    "the local lattice holds no admissible cell",
)


def is_explorable_refusal(reason) -> bool:
    text = str(reason or "").lower()
    return any(phrase in text for phrase in EXPLORABLE_REFUSAL_PHRASES)


class GoalExploration:
    def __init__(self, bridge, planner, exploration, config):
        from mgg_msgs.srv import PlannerSetExplorationTarget

        self.bridge = bridge
        self.planner = planner
        self.exploration = exploration
        self.service_type = PlannerSetExplorationTarget
        namespace = str(config.get("namespace") or f"/{bridge.id}/mgg").rstrip("/")
        self.client = bridge.node.create_client(
            PlannerSetExplorationTarget, f"{namespace}/set_exploration_target"
        )
        self.probe_period_s = max(
            0.5, float(config.get("explore_to_goal_probe_period_s", 5.0))
        )
        self._lock = threading.RLock()
        self.active = False
        # The goal as the operator sent it, and in the planning frame.
        self.requested_goal = None
        self.goal = None
        self._run = 0
        self._next_probe = 0.0
        self._probe = None
        self.timer = bridge.node.create_timer(0.5, self.tick)

    @property
    def display_goal(self):
        with self._lock:
            return deepcopy(self.requested_goal) if self.active else None

    def begin(self, requested_goal, goal) -> bool:
        """Take over a navigate objective MGG refused for an explorable reason.

        `goal` is in the planning frame. Returns False, leaving the objective
        to fail as usual, when exploration cannot start.
        """
        if self.exploration is None or not self.client.service_is_ready():
            return False
        with self._lock:
            self._run += 1
            run = self._run
            self.active = True
            self.requested_goal = deepcopy(requested_goal)
            self.goal = deepcopy(goal)
            self._next_probe = time.monotonic() + self.probe_period_s
        self._send_target(goal)
        self.exploration.start()
        if not self.exploration.active:
            self._end(run)
            return False
        self._log("the planner cannot route to the goal yet; exploring toward it")
        return True

    def cancel(self):
        """An operator command superseded the goal: stop quietly."""
        with self._lock:
            run = self._run if self.active else None
        if run is not None:
            self._end(run)

    def tick(self):
        with self._lock:
            if not self.active:
                return
            run = self._run
            probing = self._probe is not None and self._probe.is_alive()
            due = time.monotonic() >= self._next_probe
            requested = deepcopy(self.requested_goal)
        if not self.exploration.active:
            status = getattr(self.exploration, "status", "stopped")
            why = getattr(self.exploration, "reason", None)
            ended = self._end(run)
            if ended and status in ("complete", "locally_exhausted", "blocked"):
                detail = f": {why}" if why else ""
                self.planner._fail_if_current(
                    "the planner could not route to the goal, and exploring "
                    f"toward it ended ({status}{detail})",
                    self.bridge._goal_generation,
                )
            return
        if probing or not due:
            return
        with self._lock:
            self._next_probe = time.monotonic() + self.probe_period_s
            self._probe = threading.Thread(
                target=self._probe_route, args=(run, requested), daemon=True
            )
            self._probe.start()

    def _probe_route(self, run, requested):
        # Not tied to a goal generation: exploration's own paths advance it.
        outcome, _reason, probe = self.planner.probe_route(requested)
        if outcome == "ready":
            self._navigate(run, requested, probe)

    def _navigate(self, run, requested, probe):
        with getattr(self.bridge, "_goal_lock", nullcontext()):
            with self._lock:
                if not self.active or self._run != run:
                    return
                self._end(run)
                self.exploration.stop()
                self._log("a route to the goal is known now; navigating to it")
                claim = self.planner.claim_objective("navigate", requested, probe=probe)
        threading.Thread(
            target=self.planner.execute_claimed, args=(claim,), daemon=True
        ).start()

    def _end(self, run) -> bool:
        with self._lock:
            if self._run != run or not self.active:
                return False
            self.active = False
            self.goal = None
            self.requested_goal = None
        self._send_target(None)
        return True

    def _send_target(self, goal):
        request = self.service_type.Request()
        request.active = goal is not None
        if goal is not None:
            request.target.x = float(goal["x"])
            request.target.y = float(goal["y"])
            request.target.z = float(goal.get("z", 0.0))
        try:
            self.client.call_async(request)
        except Exception as exc:
            self._log(f"exploration target request failed: {exc}")

    def _log(self, text):
        self.bridge.node.get_logger().info(f"[{self.bridge.id}] {text}")
