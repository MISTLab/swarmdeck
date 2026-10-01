"""EGO-Planner's health as the drone adapter sees it (adapters/ego_health.py):
its 1 Hz state heartbeat, a new session, and its node in the ROS graph."""

from adapters.ego_health import (
    EGO_HEARTBEAT_TIMEOUT_S,
    EGO_RECOVERED_S,
    EgoHealth,
)


def beats(health, start, end, period=1.0, state="WAIT_TARGET"):
    """EGO's heartbeat every `period` from `start` to `end`; the time after."""
    t = start
    while t <= end + 1e-9:
        health.beat(t, state)
        t += period
    return t


def test_an_idle_ego_waiting_for_a_target_is_never_down():
    """EGO publishes its state at least once a second, idle too (EGO_REV
    3e5a5e3, swarmdeck_fsm_check.py `heartbeat`): an FSM that stays in
    WAIT_TARGET with no goal is not a stall."""
    health = EgoHealth(0.0)
    t = 0.0
    while t < 300.0:
        health.beat(t, "WAIT_TARGET")
        assert health.down(t + 0.99) is None
        t += 1.0
    assert health.outages == 0


def test_a_silent_heartbeat_with_its_node_gone_is_down():
    health = EgoHealth(0.0)
    beats(health, 0.0, 10.0)
    health.node_listed(False)
    assert health.down(10.0 + EGO_HEARTBEAT_TIMEOUT_S - 0.1) is None
    reason = health.down(10.0 + EGO_HEARTBEAT_TIMEOUT_S)
    assert reason is not None and "left the ROS graph" in reason
    assert health.outages == 1


def test_a_silent_heartbeat_with_its_node_still_listed_is_a_stall():
    """Run drone-r5: EGO hung in replan 8399 for 32 s before the OOM kill;
    its heartbeat comes from its planning thread, so a hung planner is
    silent while its node is still listed."""
    health = EgoHealth(0.0)
    beats(health, 0.0, 10.0, state="REPLAN_TRAJ")
    health.node_listed(True)
    reason = health.down(16.0)
    assert reason is not None and "stalled" in reason
    health.node_listed(False)
    assert "left the ROS graph" in health.down(30.0)
    assert health.outages == 1


def test_recovery_needs_a_steady_heartbeat():
    health = EgoHealth(0.0)
    beats(health, 0.0, 10.0)
    assert health.down(20.0) is not None
    health.beat(20.5, "WAIT_TARGET")
    assert health.down(20.6) is not None
    health.beat(21.5, "WAIT_TARGET")
    assert health.down(20.5 + EGO_RECOVERED_S - 0.1) is not None
    health.beat(22.5, "WAIT_TARGET")
    assert health.down(20.5 + EGO_RECOVERED_S) is None
    assert health.outages == 1


def test_a_heartbeat_gap_during_recovery_starts_it_again():
    health = EgoHealth(0.0)
    beats(health, 0.0, 10.0)
    health.down(20.0)
    health.beat(20.5)
    health.beat(24.0)  # 3.5 s without a beat: not steady
    assert health.down(25.0) is not None
    health.beat(25.0)
    health.beat(26.0)
    assert health.down(26.0) is None


def test_a_new_session_is_an_outage_even_when_the_respawn_beat_the_timeout():
    """A respawn quicker than the heartbeat timeout leaves no silence to
    see; the new session (the ordered link's command sequence falling to 0)
    says EGO restarted, and holds none of the adapter's goals."""
    health = EgoHealth(0.0)
    beats(health, 0.0, 10.0)
    health.restarted(11.0)
    reason = health.down(11.0)
    assert reason is not None and "restarted" in reason
    beats(health, 11.0, 13.0)
    assert health.down(11.0 + EGO_RECOVERED_S) is None
    assert health.outages == 1 and health.restarts == 1


def test_a_state_back_to_init_after_running_is_a_restart():
    """EGO is in INIT only before its first odometry: back in INIT after
    another state is a new process (the legacy link's only evidence)."""
    health = EgoHealth(0.0)
    health.beat(0.0, "INIT")
    assert health.down(0.5) is None
    beats(health, 1.0, 10.0, state="EXEC_TRAJ")
    health.beat(10.5, "INIT")
    assert "restarted" in health.down(10.5)
    assert health.restarts == 1


def test_never_heard_counts_from_the_monitor_start():
    health = EgoHealth(100.0)
    assert health.down(100.0 + EGO_HEARTBEAT_TIMEOUT_S - 0.1) is None
    assert health.down(100.0 + EGO_HEARTBEAT_TIMEOUT_S) is not None


def test_silence_is_measured_against_the_last_beat():
    health = EgoHealth(0.0)
    health.beat(3.0)
    assert health.silent_s(4.5) == 1.5
