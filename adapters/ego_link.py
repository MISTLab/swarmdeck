"""The drone adapter's link to EGO-Planner: goals and cancels out, and
whether EGO's state is about the goal a route last sent (diag-drone3 §1.2).

Two implementations of one small interface (`send_goal`, `cancel`,
`on_fsm_state`, `state`, `current`, `take_session_reset`), chosen by `fleet.drone.ego_commands`
(adapters/drone_config.py):

- `LegacyEgoLink` ("legacy"): EGO without `fsm/ordered_commands`, a
  PoseStamped on `ego/goal`, an Empty on `ego/cancel` and a String
  `planning/fsm_state`, with nothing that says which goal a state is
  about, and no order between
  the two command topics. A goal sent while EGO was idle or executing
  (WAIT_TARGET, EXEC_TRAJ, ...) is current at once: what EGO plans next is
  for it. One sent while EGO was still planning (GEN_NEW_TRAJ, REPLAN_TRAJ,
  EMERGENCY_STOP) becomes current only when EGO's state changes: until then
  that planning may be the previous goal's (run drone-3mps: route 3 was
  failed on the 10 s EGO spent on route 2's goal).
- `OrderedEgoLink` ("ordered", the default): lane ego-exec's ordered commands
  (the fork's src/planner/plan_manage/test/README.commands.md). One
  `traj_utils/PlannerCommand` (`sequence`, `command` GOAL=1 or CANCEL=2,
  `goal`) on `ego/command` for goals and cancels alike, from one strictly
  increasing sequence; and `traj_utils/CommandState` on
  `planning/command_state` (`command_sequence`, the last command applied;
  `goal_sequence`, the last goal applied, kept after a cancel; `state`). A
  state is a goal's only when its goal sequence is the goal's, the state is
  not INIT (waiting for odometry), and no cancel sent after the goal has
  been applied; a cancel counts once `command_sequence` has reached it.
  Sequences come from a `SequenceStore`: a high-watermark persisted in the
  adapter's state directory, reserved a block ahead of use, and seeded from
  the larger of it and the wall clock in nanoseconds. So an adapter restart
  never reuses a sequence a surviving EGO has seen, even after a crash or
  a clock rollback (review r0 I4). A command sequence that falls
  (to 0: EGO restarted) is a new planner session: `take_session_reset`
  tells the bridge, once, to send the current goal again.

No ROS here: the bridge passes publishing callables and message types in.
"""

from __future__ import annotations

from dataclasses import dataclass
import os
import json
from pathlib import Path
import time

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
        return self.publish_goal(self.prepare_goal(pose))

    def prepare_goal(self, pose):
        """A goal ready to publish (send_goal's first half; see
        OrderedEgoLink.prepare_goal)."""
        return pose

    def publish_goal(self, prepared) -> LegacyGoal:
        goal = LegacyGoal(self.state, self.state not in _PLANNING)
        self._publish_goal(prepared)
        return goal

    def cancel(self) -> None:
        self._publish_cancel()

    def take_session_reset(self) -> bool:
        """Today's EGO reports no sessions."""
        return False

    def current(self, goal: LegacyGoal | None) -> bool:
        if goal is None:
            return True
        if not goal.switched and self.state != goal.baseline:
            goal.switched = True
        return goal.switched


@dataclass(frozen=True)
class OrderedGoal:
    sequence: int


def _write_atomically(path: Path, text: str) -> None:
    """Replace `path` with `text`, durably: a crash leaves the old or the
    new content, never a torn one, and the new content is on disk."""
    temporary = path.with_name(path.name + ".tmp")
    with open(temporary, "w") as stream:
        stream.write(text)
        stream.flush()
        os.fsync(stream.fileno())
    if os.name == "nt":
        # Windows cannot open the parent directory with os.open for fsync.
        # Keep the same-directory replacement and request write-through.
        import ctypes
        from ctypes import wintypes

        move = ctypes.WinDLL("kernel32", use_last_error=True).MoveFileExW
        move.argtypes = (wintypes.LPCWSTR, wintypes.LPCWSTR, wintypes.DWORD)
        move.restype = wintypes.BOOL
        replace_existing, write_through = 0x1, 0x8
        if not move(str(temporary), str(path), replace_existing | write_through):
            raise ctypes.WinError(ctypes.get_last_error())
        return
    os.replace(temporary, path)
    directory = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


class SequenceStore:
    """Ordered EGO command sequences that survive adapter restarts.

    `path` holds a high-watermark: every sequence ever issued is below it.
    Sequences are taken from blocks of `block`; a block's end is written to
    `path` (durably) before its first sequence is used, so a crash at any
    point leaves the watermark above everything issued. A new store starts
    at the larger of the watermark and `clock()` (nanoseconds): above every
    earlier adapter's sequences whatever the clock did since. A block of
    10^6 at the few commands a second a drone sends is written about once
    a day of flight."""

    def __init__(self, path, block: int = 10**6, clock=time.time_ns) -> None:
        self.path = Path(path)
        self.block = int(block)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        persisted = 0
        if self.path.exists():
            # Unreadable means the watermark is unknown: refuse to guess.
            persisted = int(self.path.read_text().strip())
        self._next = max(persisted, int(clock()))
        self._limit = self._next

    def take(self) -> int:
        if self._next >= self._limit:
            limit = self._next + self.block
            # Reserved only once durably written (review r1 M2): a failed
            # write raises and reserves nothing.
            _write_atomically(self.path, str(limit))
            self._limit = limit
        sequence = self._next
        self._next += 1
        return sequence


def command_state_fields(msg) -> tuple[int, int, str]:
    """(command sequence applied, goal sequence applied, FSM state) of a
    `traj_utils/CommandState`; its field names in one place."""
    return (int(msg.command_sequence), int(msg.goal_sequence), str(msg.state))


class OrderedEgoLink:
    def __init__(self, publish_command, command_type, sequences) -> None:
        """`sequences`: where command sequences come from (`take()`), a
        SequenceStore in the bridge."""
        self._publish = publish_command
        self._command_type = command_type
        self._sequences = sequences
        self._last_cancel = 0
        self._reset = False
        self._attempt_outcome = None
        self._consumed_attempt = None
        self.state: str | None = None
        self.command_sequence: int | None = None
        self.goal_sequence: int | None = None

    def on_fsm_state(self, _text) -> None:
        """The legacy String state carries no sequence: not read."""

    def on_command_state(self, msg) -> None:
        command, goal, state = command_state_fields(msg)
        if self.command_sequence is not None and command < self.command_sequence:
            self._reset = True
            self._attempt_outcome = None
        self.command_sequence, self.goal_sequence, self.state = command, goal, state

    def take_session_reset(self) -> bool:
        reset, self._reset = self._reset, False
        return reset

    def _message(self, kind, pose=None):
        msg = self._command_type()
        msg.sequence = self._sequences.take()
        msg.command = kind
        if pose is not None:
            msg.goal = pose
        return msg

    def _command(self, kind, pose=None) -> int:
        msg = self._message(kind, pose)
        self._publish(msg)
        return msg.sequence

    def send_goal(self, pose) -> OrderedGoal:
        return self.publish_goal(self.prepare_goal(pose))

    def prepare_goal(self, pose):
        """The goal's command with its sequence taken (which may write the
        SequenceStore's watermark durably, fsync included), not published.
        The drone bridge prepares outside its publication fence and
        publishes inside it, both under its goal lock, so goals and cancels
        still go out in sequence order; a prepared goal never published
        leaves a gap, which EGO allows."""
        return self._message(self._command_type.GOAL, pose)

    def publish_goal(self, prepared) -> OrderedGoal:
        self._attempt_outcome = None
        self._publish(prepared)
        return OrderedGoal(prepared.sequence)

    def cancel(self) -> int:
        self._last_cancel = self._command(self._command_type.CANCEL)
        return self._last_cancel

    def cancel_applied(self, sequence: int) -> bool:
        return self.command_sequence is not None and self.command_sequence >= sequence

    def current(self, goal: OrderedGoal | None) -> bool:
        if goal is None:
            return True
        if self.goal_sequence != goal.sequence or self.state == "INIT":
            return False
        return not (
            self._last_cancel > goal.sequence and self.cancel_applied(self._last_cancel)
        )

    def on_attempt_outcome(self, msg) -> None:
        """Store one explicit exhausted initial batch; state and event may arrive in either order."""
        try:
            event = json.loads(msg.data)
        except (ValueError, TypeError, AttributeError):
            return
        if not isinstance(event, dict) or event.get("terminal") is not True:
            return
        if (
            event.get("outcome") != "geometric_failure"
            or event.get("reason") != "ego_initial_geometric_exhaustion"
        ):
            return
        fields = (
            "planner_epoch",
            "attempt_sequence",
            "command_sequence",
            "goal_sequence",
        )
        if any(type(event.get(key)) is not int or event[key] <= 0 for key in fields):
            return
        if event["command_sequence"] != event["goal_sequence"]:
            return
        key = tuple(event[name] for name in fields)
        if key != self._consumed_attempt:
            self._attempt_outcome = event

    def take_attempt_outcome(self, goal: OrderedGoal | None):
        event = self._attempt_outcome
        if event is None or goal is None:
            return None
        if event["goal_sequence"] != goal.sequence:
            if event["goal_sequence"] < goal.sequence:
                self._attempt_outcome = None
            return None
        if self.state != "PLANNING_FAILED" or not self.current(goal):
            return None
        if self.command_sequence != goal.sequence or self._last_cancel > goal.sequence:
            return None
        self._attempt_outcome = None
        self._consumed_attempt = tuple(
            event[name]
            for name in (
                "planner_epoch",
                "attempt_sequence",
                "command_sequence",
                "goal_sequence",
            )
        )
        return event
