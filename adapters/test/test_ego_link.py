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


class Counter:
    """An in-memory sequence source, for these tests."""

    def __init__(self, start):
        self.next = start

    def take(self):
        self.next += 1
        return self.next - 1


def ordered(start=100):
    sent = []
    link = OrderedEgoLink(sent.append, Command, Counter(start))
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


def test_an_adapter_restart_after_a_clock_rollback_never_reuses_a_sequence(
    tmp_path,
):
    """Review r0 I4: sequences seeded from the wall clock fell below those
    a surviving EGO had applied once the clock went back. The issued
    high-watermark persists, reserved a block ahead of use."""
    from adapters.ego_link import SequenceStore

    path = tmp_path / "robot_4-ego-sequence"
    first = SequenceStore(path, block=1000, clock=lambda: 5_000_000)
    issued = [first.take() for _ in range(1500)]
    # The clock is corrected backwards; the adapter restarts, EGO does not.
    second = SequenceStore(path, block=1000, clock=lambda: 1_000)
    assert second.take() > max(issued)


def test_a_crash_right_after_a_use_never_reuses_it(tmp_path):
    """The block is written to disk before its first sequence is used."""
    from adapters.ego_link import SequenceStore

    path = tmp_path / "seq"
    store = SequenceStore(path, block=10**6, clock=lambda: 7)
    used = store.take()
    assert int(path.read_text()) > used  # on disk before it was returned
    # A crash now: nothing else was written.
    assert SequenceStore(path, block=10**6, clock=lambda: 0).take() > used


def test_the_store_writes_once_per_block(tmp_path, monkeypatch):
    from adapters import ego_link

    writes = []
    real = ego_link._write_atomically
    monkeypatch.setattr(
        ego_link,
        "_write_atomically",
        lambda path, text: writes.append(text) or real(path, text),
    )
    store = ego_link.SequenceStore(tmp_path / "seq", block=3, clock=lambda: 100)
    assert [store.take() for _ in range(7)] == list(range(100, 107))
    assert writes == ["103", "106", "109"]


def test_a_new_store_starts_at_the_clock_when_it_is_ahead(tmp_path):
    from adapters.ego_link import SequenceStore

    path = tmp_path / "seq"
    SequenceStore(path, block=10, clock=lambda: 50).take()
    assert SequenceStore(path, block=10, clock=lambda: 10**12).take() == 10**12


def test_the_bridge_links_the_ordered_commands_to_a_persistent_store():
    from adapters.ego_link import SequenceStore

    link, _sent = ordered()
    assert hasattr(link._sequences, "take")
    assert SequenceStore.__init__.__defaults__[0] == 10**6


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


def test_a_failed_watermark_write_reserves_nothing(tmp_path, monkeypatch):
    """Review r1 M2: the limit moved before the write; after a failed write
    (ENOSPC, say) the next take used an unreserved sequence."""
    from adapters import ego_link

    real = ego_link._write_atomically
    calls = []

    def failing_once(path, text):
        calls.append(text)
        if len(calls) == 1:
            raise OSError(28, "No space left on device")
        real(path, text)

    monkeypatch.setattr(ego_link, "_write_atomically", failing_once)
    path = tmp_path / "seq"
    store = ego_link.SequenceStore(path, block=10, clock=lambda: 100)
    with pytest.raises(OSError):
        store.take()
    assert not path.exists()
    assert store.take() == 100  # reserved now, by a write that succeeded
    assert calls == ["110", "110"] and path.read_text() == "110"


@pytest.mark.parametrize("event_first", [False, True])
def test_explicit_terminal_attempt_requires_failed_state_and_exact_goal(event_first):
    import json

    link, _ = ordered()
    goal = link.send_goal("admitted")
    event = dict(
        planner_epoch=9,
        attempt_sequence=1,
        command_sequence=goal.sequence,
        goal_sequence=goal.sequence,
        terminal=True,
        outcome="geometric_failure",
        reason="ego_initial_geometric_exhaustion",
    )
    if event_first:
        link.on_attempt_outcome(NS(data=json.dumps(event)))
        assert link.take_attempt_outcome(goal) is None
    link.on_command_state(state(goal.sequence, goal.sequence, "PLANNING_FAILED"))
    if not event_first:
        assert link.take_attempt_outcome(goal) is None
        link.on_attempt_outcome(NS(data=json.dumps(event)))
    assert link.take_attempt_outcome(goal) == event
    link.on_attempt_outcome(NS(data=json.dumps(event)))
    assert link.take_attempt_outcome(goal) is None
    newer = link.send_goal("new admission")
    link.on_attempt_outcome(NS(data=json.dumps(event)))
    link.on_command_state(state(newer.sequence, newer.sequence, "PLANNING_FAILED"))
    assert link.take_attempt_outcome(newer) is None


@pytest.mark.parametrize(
    "change",
    [
        dict(terminal=False),
        dict(outcome="budget"),
        dict(outcome="unknown"),
        dict(planner_epoch=True),
        dict(attempt_sequence=0),
        dict(command_sequence=99),
        dict(reason="timeout"),
    ],
)
def test_incomplete_or_malformed_outcome_never_retires_goal(change):
    import json

    link, _ = ordered()
    goal = link.send_goal("admitted")
    event = dict(
        planner_epoch=9,
        attempt_sequence=1,
        command_sequence=goal.sequence,
        goal_sequence=goal.sequence,
        terminal=True,
        outcome="geometric_failure",
        reason="ego_initial_geometric_exhaustion",
    )
    event.update(change)
    link.on_command_state(state(goal.sequence, goal.sequence, "PLANNING_FAILED"))
    link.on_attempt_outcome(NS(data=json.dumps(event)))
    assert link.take_attempt_outcome(goal) is None
