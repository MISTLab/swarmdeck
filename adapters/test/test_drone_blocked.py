"""An airborne drone whose exploration is blocked: retry, then return."""

from adapters.drone_blocked import (
    BLOCKED_HOLD_S,
    BLOCKED_RETRIES,
    HOLD,
    RETRY,
    RETURN,
    BlockedExplorationRetry,
)


def test_the_hold_and_retries_are_the_ruled_ones():
    assert 30.0 <= BLOCKED_HOLD_S <= 60.0
    assert BLOCKED_RETRIES == 3


def test_a_block_is_held_then_retried_three_times_then_returned_from():
    policy = BlockedExplorationRetry()
    assert policy.step(0.0, blocked=True, block=1, may_act=True) == HOLD
    assert (
        policy.step(BLOCKED_HOLD_S - 0.1, blocked=True, block=1, may_act=True) is None
    )
    assert policy.step(BLOCKED_HOLD_S, blocked=True, block=1, may_act=True) == RETRY
    for n in (2, 3):
        now = 100.0 * n
        # The retry ran, and blocked again.
        assert policy.step(now, blocked=False, block=n - 1, may_act=True) is None
        assert policy.step(now + 1, blocked=True, block=n, may_act=True) == HOLD
        assert policy.step(
            now + 1 + BLOCKED_HOLD_S, blocked=True, block=n, may_act=True
        ) == (RETRY)
    assert policy.retries == 3
    assert policy.step(400.0, blocked=True, block=4, may_act=True) == HOLD
    assert policy.step(400.0 + BLOCKED_HOLD_S, blocked=True, block=4, may_act=True) == (
        RETURN
    )
    # Once.
    assert (
        policy.step(401.0 + BLOCKED_HOLD_S, blocked=True, block=4, may_act=True) is None
    )


def test_anything_that_takes_the_drone_over_ends_the_hold():
    """An operator command, a return or a battery verdict: the hold starts
    again, from nothing, only at the next block."""
    policy = BlockedExplorationRetry()
    assert policy.step(0.0, blocked=True, block=1, may_act=True) == HOLD
    assert policy.step(10.0, blocked=True, block=1, may_act=False) is None
    # The same block, even allowed again, is not retried: someone else acts.
    assert policy.step(60.0, blocked=True, block=1, may_act=True) is None
    assert policy.step(70.0, blocked=True, block=2, may_act=True) == HOLD


def test_progress_restores_the_retries():
    policy = BlockedExplorationRetry()
    policy.step(0.0, blocked=True, block=1, may_act=True)
    policy.step(BLOCKED_HOLD_S, blocked=True, block=1, may_act=True)
    assert policy.retries == 1
    policy.progressed()
    assert policy.retries == 0
