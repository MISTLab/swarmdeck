"""Explore toward a waypoint the planner cannot route to yet, then go there.

A navigate objective sent with ``explore_if_unknown`` that MGG refuses for a
reason exploring can fix is handed here instead of failing: the goal is not
linked to the explored map or has no mapped ground under it, the graph is
still empty, or the robot's own pose cannot be linked to it yet. This sets
the goal as MGG's exploration target, which biases exploration toward it
softly, and runs ordinary exploration. The target is the robot's one
adapters.exploration_target, shared with a drone's "Explore here": it is
replayed to a restarted MGG, and ending here clears it only while this
feature still holds it.
Every few seconds it asks MGG, without driving, whether a route exists yet;
once one does, exploration stops and the goal is navigated to like any other. The probe route is reused only for that
handoff while its goal and map identity still match; otherwise it is replanned.
Exploration running out first fails the goal with that reason; any operator
command ends it quietly. A robot the planner still cannot place after several
probes, while it has barely moved, is taken to be wedged: the goal fails with
the planner's own reason rather than waiting on exploration indefinitely.
"""

from __future__ import annotations

from contextlib import nullcontext
from copy import deepcopy
import math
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


# The explorable refusals about the robot's own position rather than the goal.
# Repeated while the robot stays put, they mean it is wedged, not unexplored.
POSE_REFUSAL_PHRASES = (
    "current pose cannot be linked",
    "the local lattice holds no admissible cell",
    "the global graph is empty",
)
# A pose refusal repeated this many probes in a row, or for
# explore_to_goal_stuck_s, while the robot moves less than STUCK_MOVE_M, fails
# the goal.
STUCK_PROBES = 6
STUCK_MOVE_M = 0.5
# This feature's name as the exploration target's owner.
TARGET_OWNER = "explore_to_goal"


def exploration_ended_reason(status, why=None) -> str:
    """The goal's failure reason when exploring toward it ends first.

    swarmdeck_server's navigation alerts explain it by its status.
    """
    detail = f": {why}" if why else ""
    return (
        "the planner could not route to the goal, and exploring toward it "
        f"ended ({status}{detail})"
    )


def wedged_reason(reason) -> str:
    """The goal's failure reason when the robot stays wedged on a pose refusal.

    An empty global graph after exploring for a while is a wedged robot, not
    one that just needs to explore: say so, for the navigation alert.
    """
    if "the global graph is empty" in str(reason or "").lower():
        return (
            "explored toward the goal without getting onto the route map: " f"{reason}"
        )
    return str(reason)


def is_explorable_refusal(reason) -> bool:
    text = str(reason or "").lower()
    return any(phrase in text for phrase in EXPLORABLE_REFUSAL_PHRASES)


def is_pose_refusal(reason) -> bool:
    text = str(reason or "").lower()
    return any(phrase in text for phrase in POSE_REFUSAL_PHRASES)


class GoalExploration:
    def __init__(self, bridge, planner, exploration, config):
        from adapters.exploration_target import exploration_target_for

        self.bridge = bridge
        self.planner = planner
        self.exploration = exploration
        namespace = str(config.get("namespace") or f"/{bridge.id}/mgg").rstrip("/")
        self.target = exploration_target_for(bridge, namespace)
        self.client = self.target.client
        self.probe_period_s = max(
            0.5, float(config.get("explore_to_goal_probe_period_s", 5.0))
        )
        self.stuck_s = max(0.0, float(config.get("explore_to_goal_stuck_s", 60.0)))
        self._lock = threading.RLock()
        self.active = False
        # The goal as the operator sent it, and in the planning frame.
        self.requested_goal = None
        self.goal = None
        self._run = 0
        self._next_probe = 0.0
        self._probe = None
        # The latest probe's refusal, and where and when the robot was first
        # refused with a pose refusal without moving since: (x, y, t, probes).
        self.last_probe_reason = None
        self._stuck = None
        self.timer = bridge.node.create_timer(0.5, self.tick)

    @property
    def display_goal(self):
        with self._lock:
            return deepcopy(self.requested_goal) if self.active else None

    def begin(self, requested_goal, goal, *, expected_generation=None) -> bool:
        """Take over a navigate objective MGG refused for an explorable reason.

        `goal` is in the planning frame. Returns False, leaving the objective
        to fail as usual, when exploration cannot start, or when the goal
        generation is no longer `expected_generation` (a newer command
        superseded the objective).
        """
        # The goal lock spans the generation check and the start: no claim
        # (which advances the generation under it) lands between them. Goal
        # lock, then this lock; the caller holds no planner lock.
        with getattr(self.bridge, "_goal_lock", nullcontext()):
            if (
                expected_generation is not None
                and expected_generation != self.bridge._goal_generation
            ):
                return False
            refusal = getattr(self.bridge, "exploration_refusal", None)
            if callable(refusal) and refusal() is not None:
                return False
            if self.exploration is None or not self.client.service_is_ready():
                return False
            with self._lock:
                self._run += 1
                run = self._run
                self.active = True
                self.requested_goal = deepcopy(requested_goal)
                self.goal = deepcopy(goal)
                self._next_probe = time.monotonic() + self.probe_period_s
                self.last_probe_reason = None
                self._stuck = None
                self._send_target(goal)
            self.exploration.start()
            if not self.exploration.active:
                self._end(run)
                return False
        self._log("the planner cannot route to the goal yet; exploring toward it")
        return True

    def cancel(self):
        """An operator command superseded the goal: stop quietly.

        Ends the run only; the exploration it started keeps running, for the
        dispatch to stop or keep (an enabled Explore). The goal lock, which
        begin holds throughout, keeps a cancel from ending a run begin has
        published but not yet started exploring for. Goal lock, then this
        lock; callers hold neither this lock nor the planner lock.
        """
        with getattr(self.bridge, "_goal_lock", nullcontext()):
            with self._lock:
                run = self._run if self.active else None
            if run is not None:
                self._end(run)

    def stop_for_claim(self):
        """A new objective was claimed: end the running goal exploration and
        stop the exploration it started. The caller holds the goal lock, which
        begin holds too, so no run starts meanwhile. Takes no planner lock."""
        with self._lock:
            run = self._run if self.active else None
        if run is not None and self._end(run):
            self.exploration.stop()

    def tick(self):
        # Replays the target to a restarted planner, and retries it.
        self.target.tick(time.monotonic())
        if getattr(self.exploration, "teleop_paused", False) is True:
            return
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
                self.planner._fail_if_current(
                    exploration_ended_reason(status, why),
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
        outcome, reason, probe = self.planner.probe_route(requested)
        if outcome == "ready":
            self._navigate(run, requested, probe)
            return
        with self._lock:
            if (
                not self.active
                or self._run != run
                or getattr(self.exploration, "teleop_paused", False) is True
            ):
                return
            self.last_probe_reason = reason
            wedged = self._still_wedged(reason)
        if wedged:
            self._fail_wedged(run, reason)

    def _still_wedged(self, reason) -> bool:
        """Count a failed probe toward the stuck limit; True once it is hit.

        A goal-side refusal or real movement starts the count over; any other
        failure (stale map identity, timeout, planner not ready) leaves it.
        """
        if not is_pose_refusal(reason):
            if is_explorable_refusal(reason):
                self._stuck = None
            return False
        x, y = self._robot_xy()
        if x is None:
            # Without a pose, movement cannot be ruled out: do not count it.
            return False
        now = time.monotonic()
        if self._stuck is not None:
            x0, y0, since, probes = self._stuck
            if math.hypot(x - x0, y - y0) < STUCK_MOVE_M:
                self._stuck = (x0, y0, since, probes + 1)
                return probes + 1 >= STUCK_PROBES or now - since >= self.stuck_s
        self._stuck = (x, y, now, 1)
        return False

    def _robot_xy(self):
        """The robot's position from the adapter's map_pose(), else odometry."""
        read = getattr(self.bridge, "map_pose", None)
        try:
            pose = read() if callable(read) else None
        except Exception:
            pose = None
        if not isinstance(pose, dict):
            pose = getattr(self.bridge, "_odom_pose", None)
        if not isinstance(pose, dict):
            return None, None
        try:
            x, y = float(pose["x"]), float(pose["y"])
        except (KeyError, TypeError, ValueError):
            return None, None
        if not (math.isfinite(x) and math.isfinite(y)):
            return None, None
        return x, y

    def _fail_wedged(self, run, reason):
        with getattr(self.bridge, "_goal_lock", nullcontext()):
            with self._lock:
                if (
                    not self.active
                    or self._run != run
                    or getattr(self.exploration, "teleop_paused", False) is True
                ):
                    return
                self._end(run)
                self.exploration.stop()
                self._log("the robot has not moved off its planner refusal; giving up")
                self.planner._fail_if_current(
                    wedged_reason(reason), self.bridge._goal_generation
                )

    def _navigate(self, run, requested, probe):
        with getattr(self.bridge, "_goal_lock", nullcontext()):
            with self._lock:
                if (
                    not self.active
                    or self._run != run
                    or getattr(self.exploration, "teleop_paused", False) is True
                ):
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
        """Take the robot's exploration target for `goal`, or give it up
        (None) if this feature still holds it."""
        now = time.monotonic()
        if goal is None:
            self.target.clear(TARGET_OWNER, now)
            return
        point = (float(goal["x"]), float(goal["y"]), float(goal.get("z", 0.0)))
        self.target.set(TARGET_OWNER, point, now)

    def _log(self, text):
        self.bridge.node.get_logger().info(f"[{self.bridge.id}] {text}")
