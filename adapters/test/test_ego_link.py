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
    GOAL = 0
    CANCEL = 1

    def __init__(self):
        self.sequence = None
        self.type = None
        self.goal = None


def ordered():
    sent = []
    link = OrderedEgoLink(sent.append, Command)
    return link, sent


def test_ordered_goals_and_cancels_carry_increasing_sequences():
    link, sent = ordered()
    goal = link.send_goal("pose-a")
    link.cancel()
    second = link.send_goal("pose-b")
    assert [(m.sequence, m.type) for m in sent] == [
        (1, Command.GOAL),
        (2, Command.CANCEL),
        (3, Command.GOAL),
    ]
    assert sent[0].goal == "pose-a" and sent[2].goal == "pose-b"
    assert (goal.sequence, second.sequence) == (1, 3)


def test_ordered_state_counts_only_for_its_own_goal_sequence():
    link, _sent = ordered()
    first = link.send_goal("a")
    second = link.send_goal("b")
    link.on_command_state(
        NS(applied_sequence=1, goal_sequence=1, fsm_state="GEN_NEW_TRAJ")
    )
    assert link.state == "GEN_NEW_TRAJ"
    assert link.current(first) and not link.current(second)
    link.on_command_state(
        NS(applied_sequence=2, goal_sequence=2, fsm_state="EXEC_TRAJ")
    )
    assert link.current(second) and not link.current(first)


def test_ordered_cancel_counts_once_applied():
    link, _sent = ordered()
    goal = link.send_goal("a")
    link.on_command_state(
        NS(applied_sequence=1, goal_sequence=1, fsm_state="EXEC_TRAJ")
    )
    cancel = link.cancel()
    assert not link.cancel_applied(cancel)
    # Still the goal's state until EGO has applied the cancel.
    assert link.current(goal)
    link.on_command_state(
        NS(applied_sequence=2, goal_sequence=1, fsm_state="WAIT_TARGET")
    )
    assert link.cancel_applied(cancel)
    assert not link.current(goal)


def test_ordered_link_ignores_the_legacy_string_state():
    link, _sent = ordered()
    link.on_fsm_state("GEN_NEW_TRAJ")
    assert link.state is None


def test_command_state_fields_are_read_in_one_place():
    msg = NS(applied_sequence=7, goal_sequence=5, fsm_state="WAIT_TARGET")
    assert command_state_fields(msg) == (7, 5, "WAIT_TARGET")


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
