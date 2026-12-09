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


# Review r1 #2: recovery is judged on the heartbeats received, not on the
# time that passed since the first one.


def test_a_single_beat_then_silence_is_no_recovery():
    health = EgoHealth(0.0)
    assert health.down(5.0) is not None
    health.beat(6.0, "WAIT_TARGET")
    assert health.down(8.0) is not None
    assert health.down(8.5) is not None


def test_short_lived_respawns_never_count_as_back():
    """Each respawn beats for a second, then dies: never steady for 2 s."""
    health = EgoHealth(0.0)
    beats(health, 0.0, 10.0)
    t = 13.0
    while t < 60.0:
        health.restarted(t)
        health.beat(t, "WAIT_TARGET")
        health.beat(t + 1.0, "WAIT_TARGET")
        for poll in (t + 1.5, t + 2.0, t + 2.9):
            assert health.down(poll) is not None
        t += 3.0
    assert health.outages == 1


# Review r1 #4: commanded and not progressing, while the heartbeat lives.


def commanded(health, start, end, position=(0.0, 0.0, 1.2), state="REPLAN_TRAJ"):
    """EGO beating `state` once a second while a route is commanded and the
    drone stays at `position`, polled at 10 Hz like the bridge's EGO tick;
    the first reason seen, or None."""
    t = start
    next_beat = start
    while t <= end + 1e-9:
        if t >= next_beat - 1e-9:
            health.beat(t, state)
            next_beat += 1.0
        health.observe_command(t, True, position)
        reason = health.down(t)
        if reason is not None:
            return t, reason
        t = round(t + 0.1, 6)
    return None


def test_a_commanded_planner_that_never_moves_the_drone_is_stalled():
    """Heartbeat alive, stuck replanning with no motion: stalled after
    EGO_STALL_S, longer than any commanded stretch without progress of a
    healthy EGO in runs drone-r3 to r5 (34 s at most)."""
    from adapters.ego_health import EGO_STALL_S

    health = EgoHealth(0.0)
    seen = commanded(health, 0.0, EGO_STALL_S + 5.0)
    assert seen is not None
    t, reason = seen
    assert EGO_STALL_S - 0.2 <= t <= EGO_STALL_S + 0.2
    assert "without progress" in reason and "REPLAN_TRAJ" in reason
    assert EGO_STALL_S >= 45.0


def test_motion_is_progress():
    from adapters.ego_health import EGO_STALL_S

    health = EgoHealth(0.0)
    t = 0.0
    x = 0.0
    while t < 3 * EGO_STALL_S:
        health.beat(t, "EXEC_TRAJ")
        health.observe_command(t, True, (x, 0.0, 1.2))
        assert health.down(t) is None
        x += 0.5  # 0.5 m/s
        t += 1.0


def test_an_idle_planner_without_a_goal_is_never_stalled():
    health = EgoHealth(0.0)
    t = 0.0
    while t < 600.0:
        health.beat(t, "WAIT_TARGET")
        health.observe_command(t, False, (0.0, 0.0, 1.2))
        assert health.down(t) is None
        t += 0.5


def test_short_breaks_between_routes_do_not_reset_the_stall_but_long_ones_do():
    from adapters.ego_health import EGO_STALL_GAP_S, EGO_STALL_S

    health = EgoHealth(0.0)
    half = EGO_STALL_S / 2
    assert commanded(health, 0.0, half) is None
    # A failed route replanned: a short break, not commanded.
    t = half
    while t < half + EGO_STALL_GAP_S - 1.0:
        health.beat(t, "WAIT_TARGET")
        health.observe_command(t, False, (0.0, 0.0, 1.2))
        t += 0.5
    assert commanded(health, t, t + half + 1.0) is not None
    other = EgoHealth(0.0)
    assert commanded(other, 0.0, half) is None
    t = half
    while t < half + EGO_STALL_GAP_S + 1.0:  # a blocked hold
        other.beat(t, "WAIT_TARGET")
        other.observe_command(t, False, (0.0, 0.0, 1.2))
        t += 0.5
    assert commanded(other, t, t + half + 1.0) is None


def test_a_stall_ends_only_with_a_new_session_and_its_steady_heartbeat():
    from adapters.ego_health import EGO_STALL_S

    health = EgoHealth(0.0)
    t, _reason = commanded(health, 0.0, EGO_STALL_S + 5.0)
    # The route is dropped; the same session beats on, idle: still down.
    end = beats(health, t, t + 10.0, state="WAIT_TARGET")
    for _ in range(3):
        health.observe_command(end, False, (0.0, 0.0, 1.2))
    assert health.down(end) is not None
    health.restarted(end + 1.0)
    beats(health, end + 1.0, end + 4.0)
    assert health.down(end + 4.0) is None


# Review r3: the invalidation generation.


def test_every_invalidating_event_bumps_the_generation_and_nothing_resets_it():
    from adapters.ego_health import EGO_STALL_S

    health = EgoHealth(0.0)
    seen = [health.capture()]

    def bumped():
        seen.append(health.capture())
        return seen[-1] > seen[-2]

    beats(health, 0.0, 10.0)
    assert health.down(10.0) is None and not bumped()  # steady: nothing
    assert health.down(15.5) is not None and bumped()  # a timeout, found by a read
    assert health.down(16.0) is not None and not bumped()
    beats(health, 16.0, 19.0)
    assert health.down(19.0) is None and bumped()  # recovered: bumped, not reset
    health.restarted(20.0)
    assert bumped()  # a new session
    beats(health, 20.0, 23.0)
    assert health.down(23.0) is None and bumped()
    health.beat(24.0, "EXEC_TRAJ")
    health.beat(24.5, "INIT")
    assert bumped()  # an INIT restart
    beats(health, 25.0, 28.0)
    assert health.down(28.0) is None and bumped()
    assert commanded(health, 28.0, 28.0 + EGO_STALL_S + 2.0) is not None
    assert bumped()  # a stall
    assert seen == sorted(seen)


def test_a_capture_from_before_any_event_is_never_admitted_again():
    health = EgoHealth(0.0)
    beats(health, 0.0, 5.0)
    captured = health.capture()
    with health.fence:
        assert health.admit_fenced(5.0, captured) is None
    health.restarted(5.5)
    beats(health, 5.5, 9.0)
    assert health.down(9.0) is None  # back
    with health.fence:
        assert "generation" in health.admit_fenced(9.0, captured)
        assert health.admit_fenced(9.0, health.generation) is None


def test_randomized_events_admit_exactly_the_captures_nothing_invalidated():
    """Property, over random interleavings: a capture is admitted if and
    only if EGO is up and no invalidating event came after it, as an oracle
    counting the events itself sees them (a restart, an INIT after another
    state, an outage starting or ending)."""
    import random

    for seed in range(300):
        rng = random.Random(seed)
        health = EgoHealth(0.0)
        t = 0.0
        events = 0
        running = False

        def poll():
            nonlocal events, was_down
            down = health.down(t) is not None
            if down != was_down:
                events += 1
            was_down = down
            return down

        was_down = False
        poll()
        captures = []
        for _step in range(100):
            t += rng.choice((0.1, 0.5, 1.0, 1.0, 2.0, 6.0))
            kind = rng.random()
            if kind < 0.5:
                state = rng.choice(("WAIT_TARGET", "EXEC_TRAJ", "INIT"))
                if state == "INIT" and running:
                    events += 1
                running = state != "INIT"
                health.beat(t, state)
            elif kind < 0.58:
                events += 1
                running = False
                health.restarted(t)
            elif kind < 0.75:
                poll()
                captures.append((health.capture(), events))
            elif captures:
                captured, at = rng.choice(captures)
                down = poll()
                with health.fence:
                    admitted = health.admit_fenced(t, captured) is None
                assert admitted == (not down and events == at), (seed, _step)
            poll()
