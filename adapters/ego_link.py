"""The drone adapter's link to EGO-Planner: goals and cancels out, and
whether EGO's state is about the goal a route last sent (diag-drone3 §1.2).

Two implementations of one small interface (`send_goal`, `cancel`,
`on_fsm_state`, `state`, `current`), chosen by `fleet.drone.ego_commands`
(adapters/drone_config.py):

- `LegacyEgoLink` ("legacy", the default): today's EGO, a PoseStamped on
  `ego/goal`, an Empty on `ego/cancel` and a String `planning/fsm_state`,
  with nothing that says which goal a state is about, and no order between
  the two command topics. A goal sent while EGO was idle or executing
  (WAIT_TARGET, EXEC_TRAJ, ...) is current at once: what EGO plans next is
  for it. One sent while EGO was still planning (GEN_NEW_TRAJ, REPLAN_TRAJ,
  EMERGENCY_STOP) becomes current only when EGO's state changes: until then
  that planning may be the previous goal's (run drone-3mps: route 3 was
  failed on the 10 s EGO spent on route 2's goal).
- `OrderedEgoLink` ("ordered"): lane ego-exec's ordered commands, a
  `traj_utils/PlannerCommand` (sequence, GOAL or CANCEL, goal) on `ego/command`
  and an atomic `planning/command_state` (the applied command sequence, the
  goal sequence, the FSM state). A state is a goal's only when its goal
  sequence is the goal's own, and no cancel sent after the goal has been
  applied; a cancel counts once the applied sequence has reached it.

No ROS here: the bridge passes publishing callables and message types in.
"""

from __future__ import annotations

from dataclasses import dataclass

from adapters.drone_config import EGO_COMMANDS as EGO_COMMANDS

# EGO's planning states (adapters/ego_route.EGO_PLANNING_STATES).
_PLANNING = frozenset({"GEN_NEW_TRAJ", "REPLAN_TRAJ", "EMERGENCY_STOP"})


@dataclass
class LegacyGoal:
    # EGO's state when the goal was sent, and whether EGO has visibly
    # switched to the goal since.
    baseline: str | None
    switched: bool


class LegacyEgoLink:
    def __init__(self, publish_goal, publish_cancel) -> None:
        self._publish_goal = publish_goal
        self._publish_cancel = publish_cancel
        self.state: str | None = None

    def on_fsm_state(self, text) -> None:
        self.state = str(text)

    def send_goal(self, pose) -> LegacyGoal:
        goal = LegacyGoal(self.state, self.state not in _PLANNING)
        self._publish_goal(pose)
        return goal

    def cancel(self) -> None:
        self._publish_cancel()

    def current(self, goal: LegacyGoal | None) -> bool:
        if goal is None:
            return True
        if not goal.switched and self.state != goal.baseline:
            goal.switched = True
        return goal.switched


@dataclass(frozen=True)
class OrderedGoal:
    sequence: int


def command_state_fields(msg) -> tuple[int, int, str]:
    """(applied command sequence, goal sequence, FSM state) of a
    `planning/command_state` message; its field names in one place."""
    return (int(msg.applied_sequence), int(msg.goal_sequence), str(msg.fsm_state))


class OrderedEgoLink:
    def __init__(self, publish_command, command_type) -> None:
        self._publish = publish_command
        self._command_type = command_type
        self._sequence = 0
        self._last_cancel = 0
        self.state: str | None = None
        self.applied_sequence: int | None = None
        self.goal_sequence: int | None = None

    def on_fsm_state(self, _text) -> None:
        """The legacy String state carries no sequence: not read."""

    def on_command_state(self, msg) -> None:
        applied, goal, state = command_state_fields(msg)
        self.applied_sequence, self.goal_sequence, self.state = applied, goal, state

    def _command(self, kind, pose=None) -> int:
        self._sequence += 1
        msg = self._command_type()
        msg.sequence = self._sequence
        msg.type = kind
        if pose is not None:
            msg.goal = pose
        self._publish(msg)
        return self._sequence

    def send_goal(self, pose) -> OrderedGoal:
        return OrderedGoal(self._command(self._command_type.GOAL, pose))

    def cancel(self) -> int:
        self._last_cancel = self._command(self._command_type.CANCEL)
        return self._last_cancel

    def cancel_applied(self, sequence: int) -> bool:
        return self.applied_sequence is not None and self.applied_sequence >= sequence

    def current(self, goal: OrderedGoal | None) -> bool:
        if goal is None:
            return True
        if self.goal_sequence != goal.sequence:
            return False
        return not (
            self._last_cancel > goal.sequence and self.cancel_applied(self._last_cancel)
        )
