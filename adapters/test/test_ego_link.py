"""The adapter's link to EGO-Planner: whose goal EGO's state is about."""

from types import SimpleNamespace as NS

import pytest

from adapters.ego_link import (
    EGO_COMMANDS,
    LegacyEgoLink,
    OrderedEgoLink,
    command_state_fields,
)


def legacy():
    sent = []
    link = LegacyEgoLink(sent.append, lambda: sent.append("cancel"))
    return link, sent


def test_legacy_goal_after_an_idle_ego_is_current_at_once():
    link, sent = legacy()
    link.on_fsm_state("WAIT_TARGET")
    goal = link.send_goal("pose")
    assert sent == ["pose"]
    assert link.current(goal)


def test_legacy_goal_sent_while_ego_plans_its_previous_one_is_not_current():
    """diag-drone3 §1.2: EGO kept planning route 2's goal for 10 s; route 3
    must not be charged with that GEN_NEW_TRAJ."""
    link, _sent = legacy()
    link.on_fsm_state("GEN_NEW_TRAJ")
    goal = link.send_goal("pose")
    assert not link.current(goal)
    link.on_fsm_state("GEN_NEW_TRAJ")
    assert not link.current(goal)
    # EGO visibly switched (here: a cancel took it to WAIT_TARGET).
    link.on_fsm_state("WAIT_TARGET")
    assert link.current(goal)
    # Once switched, its planning states are this goal's.
    link.on_fsm_state("GEN_NEW_TRAJ")
    assert link.current(goal)


def test_legacy_cancel_and_state_pass_through():
    link, sent = legacy()
    link.cancel()
    assert sent == ["cancel"]
    link.on_fsm_state("OCCUPIED_START")
    assert link.state == "OCCUPIED_START"
    assert link.current(None)


class Command:
    """traj_utils/PlannerCommand as lane ego-exec defines it."""

    GOAL = 1
    CANCEL = 2

    def __init__(self):
        self.sequence = 0
        self.command = 0
        self.goal = None


def ordered(start=100):
    sent = []
    link = OrderedEgoLink(sent.append, Command, first_sequence=start)
    return link, sent


def state(command, goal, fsm):
    return NS(command_sequence=command, goal_sequence=goal, state=fsm)


def test_ordered_goals_and_cancels_share_one_increasing_sequence():
    link, sent = ordered()
    goal = link.send_goal("pose-a")
    cancel = link.cancel()
    second = link.send_goal("pose-b")
    assert [(m.sequence, m.command) for m in sent] == [
        (100, Command.GOAL),
        (101, Command.CANCEL),
        (102, Command.GOAL),
    ]
    assert sent[0].goal == "pose-a" and sent[2].goal == "pose-b"
    assert (goal.sequence, cancel, second.sequence) == (100, 101, 102)


def test_the_first_sequence_is_above_any_an_earlier_adapter_issued():
    """An adapter restart must not reuse a sequence the running EGO has
    seen: the counter starts at the wall clock in nanoseconds."""
    import time

    before = time.time_ns()
    link = OrderedEgoLink(lambda _msg: None, Command)
    assert link.send_goal("a").sequence >= before


def test_ordered_state_counts_only_for_its_own_goal_and_an_active_state():
    link, _sent = ordered()
    first = link.send_goal("a")
    second = link.send_goal("b")
    link.on_command_state(state(100, 100, "GEN_NEW_TRAJ"))
    assert link.state == "GEN_NEW_TRAJ"
    assert link.current(first) and not link.current(second)
    link.on_command_state(state(101, 101, "EXEC_TRAJ"))
    assert link.current(second) and not link.current(first)
    # INIT, waiting for odometry, is not the goal's progress.
    link.on_command_state(state(101, 101, "INIT"))
    assert not link.current(second)


def test_ordered_cancel_counts_once_applied():
    link, _sent = ordered()
    goal = link.send_goal("a")
    link.on_command_state(state(100, 100, "EXEC_TRAJ"))
    cancel = link.cancel()
    assert not link.cancel_applied(cancel)
    # Still the goal's state until EGO has applied the cancel.
    assert link.current(goal)
    link.on_command_state(state(101, 100, "WAIT_TARGET"))
    assert link.cancel_applied(cancel)
    assert not link.current(goal)


def test_an_ego_restart_is_a_new_session_taken_once():
    link, _sent = ordered()
    goal = link.send_goal("a")
    link.on_command_state(state(100, 100, "EXEC_TRAJ"))
    assert not link.take_session_reset()
    link.on_command_state(state(0, 0, "WAIT_TARGET"))
    assert not link.current(goal)
    assert link.take_session_reset()
    assert not link.take_session_reset()


def test_ordered_link_ignores_the_legacy_string_state():
    link, _sent = ordered()
    link.on_fsm_state("GEN_NEW_TRAJ")
    assert link.state is None


def test_command_state_fields_are_read_in_one_place():
    assert command_state_fields(state(7, 5, "WAIT_TARGET")) == (7, 5, "WAIT_TARGET")


def test_legacy_links_have_no_sessions():
    link, _sent = legacy()
    assert not link.take_session_reset()


def test_the_modes():
    assert EGO_COMMANDS == ("legacy", "ordered")


@pytest.mark.parametrize("state", ["GEN_NEW_TRAJ", "REPLAN_TRAJ", "EMERGENCY_STOP"])
def test_legacy_planning_baselines_wait_for_a_change(state):
    link, _sent = legacy()
    link.on_fsm_state(state)
    goal = link.send_goal("pose")
    assert not link.current(goal)
    link.on_fsm_state("EXEC_TRAJ")
    assert link.current(goal)
