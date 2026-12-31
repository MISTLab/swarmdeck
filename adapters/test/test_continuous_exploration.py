"""Continuous ground exploration uses completion reports, never path leases."""

from types import SimpleNamespace as NS
from unittest.mock import Mock

from adapters.continuous_exploration import ContinuousExploration
from adapters.test.test_local_execution import local_rig, accept, status, wire


def guidance(executor, sequence=1, kind=2):
    return NS(
        session_id=executor.session_id,
        sequence_id=sequence,
        kind=kind,
        target=NS(x=8.0, y=0.0, z=0.0),
        route=[],
        header=NS(frame_id="odom"),
    )


def test_no_reservation_or_lease_stop(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.coordinator = Mock()
    explorer.start()
    bridge.cancel_goal.reset_mock()  # Operator start is not a lease-driven stop.
    accept(clients)
    executor.on_local_path(wire(executor))
    explorer.tick()
    explorer.coordinator.reserve.assert_not_called()
    bridge.cancel_goal.assert_not_called()


def test_global_complete_stops_motion_without_local_exhaustion(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    executor.on_local_path(wire(executor))
    assert executor.path is not None
    bridge.fence_local_motion.reset_mock()
    executor.on_guidance(guidance(executor))
    assert not explorer.active and not executor.active
    assert explorer.end == ("complete", "global exploration complete", True)
    assert executor.path is None and executor.session_id is None
    bridge.fence_local_motion.assert_called_once_with("global exploration complete")
    assert bridge.nav_status == "cancelled"
    assert all(client.requests[-1].mode == 0 for client in clients)


def test_coordinated_completion_reports_local_exhaustion(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.coordinator = Mock()
    explorer.start()
    accept(clients)
    executor.on_guidance(guidance(executor))
    assert not explorer.active
    assert explorer.end == ("locally_exhausted", "global exploration complete", True)
    explorer.tick()
    explorer.coordinator.tick.assert_called_once()


def test_none_and_local_status_never_claim_completion(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    executor.on_guidance(guidance(executor, kind=0))
    for cycle, value in enumerate(
        ("no_local_target", "blocked", "waiting_for_map") * 3, 1
    ):
        executor.on_status(status(executor, cycle, value))
    assert explorer.active and explorer.end is None
    executor.on_guidance(guidance(executor, 2, 1))
    old_route = executor.route_id
    executor.on_guidance(guidance(executor, 3, 1))
    assert executor.route_id == old_route
    changed = guidance(executor, 4, 1)
    changed.target.x = 9.0
    executor.on_guidance(changed)
    assert executor.route_id != old_route and explorer.active


def test_complete_requires_current_session_sequence_and_mode_ack(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    old_complete = guidance(executor, 99)
    executor.on_guidance(old_complete)  # Before both mode acknowledgements.
    assert explorer.active
    accept(clients)
    executor.on_guidance(guidance(executor, 2, 1))
    executor.on_guidance(guidance(executor, 1))  # Reordered COMPLETE.
    executor.on_guidance(guidance(executor, 2))  # Duplicate sequence.
    assert explorer.active
    explorer.stop()
    explorer.start()
    accept(clients)
    executor.on_guidance(old_complete)  # Previous session.
    assert explorer.active
    executor.on_guidance(guidance(executor))
    assert explorer.status == "complete" and explorer.ended == 2


def test_local_failure_resumes_exploration_with_a_fresh_session(local_rig, monkeypatch):
    import adapters.continuous_exploration as module

    clock = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    failed = executor.session_id
    executor._fail("local execution idle for 120 s")
    # Only global guidance ends exploration: a local failure is a wait.
    assert explorer.active and explorer.end is None and explorer.ended == 0
    assert explorer.status == "waiting"
    assert explorer.reason == "local execution idle for 120 s"
    assert not executor.active
    clock[0] += module.RESUME_DELAY_S - 0.1
    explorer.tick()
    assert not executor.active
    clock[0] += 0.2
    explorer.tick()
    assert executor.active and executor.mode == "EXPLORE"
    assert executor.session_id not in (None, failed)
    assert executor.generation == bridge._goal_generation
    accept(clients)
    executor.on_guidance(guidance(executor))
    assert explorer.end == ("complete", "global exploration complete", True)


def test_no_resume_once_anything_else_has_taken_the_robot(local_rig, monkeypatch):
    import adapters.continuous_exploration as module

    clock = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    executor._fail("controller recovery exhausted: Failed to make progress")
    bridge.cancel_goal()  # An operator command, without exploration.stop().
    clock[0] += module.RESUME_DELAY_S
    explorer.tick()
    assert not explorer.active and not executor.active
    assert explorer.end == ("stopped", "superseded", False) and explorer.ended == 1


def test_no_resume_after_stop_teleop_or_a_terminal_tilt(local_rig, monkeypatch):
    import adapters.continuous_exploration as module

    clock = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    bridge, executor, clients = local_rig
    for end in ("stop", "teleop", "tilt"):
        explorer = ContinuousExploration(bridge, {})
        explorer.start()
        accept(clients)
        if end == "tilt":
            executor._fail("terminal tilt during local controller recovery")
            assert explorer.end == (
                "blocked",
                "terminal tilt during local controller recovery",
                False,
            )
        else:
            executor._fail("local execution idle for 120 s")
            explorer.stop() if end == "stop" else explorer.pause_for_teleop()
        assert not explorer.active
        clock[0] += module.RESUME_DELAY_S
        explorer.tick()
        assert not explorer.active and not executor.active


def test_the_guards_terminal_tilt_ends_exploration_and_is_not_resumed(
    local_rig, monkeypatch
):
    """fleet6-integ4-r1 robot_3 (2026-11-17), a Scout Mini at 55 degrees: the
    guard's terminal failure was taken for a local failure, so a fresh
    session began every 5 s for 250 s, 58 trips in all."""
    import adapters.continuous_exploration as module

    clock = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    reason = "tilt 55° exceeds the 30° terminal limit (roll 0°, pitch -55°)"
    # As the bridge's watchdog fails the route (tilt_guard_tick).
    executor.controller_finished("failed", reason)
    assert explorer.end == ("blocked", reason, False)
    assert not explorer.active and not executor.active
    for _ in range(3):
        clock[0] += module.RESUME_DELAY_S
        explorer.tick()
        assert not explorer.active and not executor.active
    assert explorer.ended == 1


def test_configure_ground_and_mgg_planned_drones(monkeypatch):
    from adapters.exploration import configure_exploration
    import adapters.exploration as module

    monkeypatch.setattr(module, "MggExploration", Mock(return_value="legacy"))
    import adapters.continuous_exploration as continuous

    monkeypatch.setattr(
        continuous, "ContinuousExploration", Mock(return_value="continuous")
    )
    for kind, planner, expected in (
        ("bunker", None, "continuous"),
        ("drone", "ego", "legacy"),
        ("drone", "mgg", "continuous"),
    ):
        bridge = NS(
            robot_type=kind,
            cfg={"exploration": {"enabled": True}},
            path_client=Mock(),
            flight_config=NS(planner=planner),
        )
        configure_exploration(bridge)
        assert bridge.exploration == expected


def test_repeated_complete_guidance_finishes_only_once(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    complete = guidance(executor)
    executor.on_guidance(complete)
    executor.on_guidance(complete)
    complete.sequence_id += 1
    executor.on_guidance(complete)
    assert explorer.status == "complete" and explorer.ended == 1


def test_start_uses_operator_cancel_path_and_stop_clears_navigation(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    bridge.cancel_goal.assert_called_once()
    accept(clients)
    executor.on_local_path(wire(executor))
    bridge.goal, bridge.planned_path = {"x": 8.0}, [{"x": 8.0}]
    explorer.stop()
    assert bridge.nav_status != "active"
    assert bridge.goal is None and bridge.planned_path == []
    assert bridge.cancel_goal.call_count == 2


def test_stop_honours_no_cancel_and_does_not_cancel_a_newer_goal(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    bridge.cancel_goal.reset_mock()
    explorer.stop(cancel_navigation=False)
    bridge.cancel_goal.assert_not_called()
    explorer.start()
    accept(clients)
    bridge.cancel_goal.reset_mock()
    bridge._goal_generation += 1
    explorer.stop()
    bridge.cancel_goal.assert_not_called()


def test_external_cancel_is_stopped_not_blocked(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    bridge.cancel_goal()
    assert not explorer.active
    assert explorer.end == ("stopped", "cancelled", False)


def test_teleop_requires_explicit_fresh_exploration_start(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    old_session = executor.session_id
    explorer.pause_for_teleop()
    explorer.note_teleop_packet()
    explorer.tick()
    assert not explorer.active and executor.session_id is None
    explorer.start()
    accept(clients)
    assert executor.session_id != old_session


def test_status_protocol_and_stop_confirmation_after_teleop(local_rig):
    from swarmdeck_server.fleet.registry import Registry

    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    registry = Registry()
    robot = registry.hello({"robot_id": bridge.id}, None)
    accepted = {
        "idle",
        "starting",
        "exploring",
        "waiting",
        "locally_exhausted",
        "complete",
        "blocked",
        "stopped",
    }

    def report(mode="nav"):
        assert explorer.status in accepted
        registry.update_state(
            {
                "robot_id": bridge.id,
                "mode": mode,
                "nav_status": bridge.nav_status,
                "exploration_status": explorer.status,
                "exploration_reason": explorer.reason,
            }
        )
        assert robot.exploration_status == explorer.status

    report("idle")
    explorer.start()
    accept(clients)
    report()
    assert robot.exploration_status == "starting"
    for cycle, local_status in enumerate(
        ("moving", "waiting_for_map", "no_local_target", "blocked"), 1
    ):
        executor.on_status(status(executor, cycle, local_status))
        report()
        assert robot.exploration_status == (
            "exploring" if local_status == "moving" else "waiting"
        )
        assert explorer.reason == "checked" and explorer.active
    explorer.pause_for_teleop()
    report("teleop")
    assert (
        robot.exploration_status == "stopped" and robot.exploration_reason == "teleop"
    )
    explorer.stop()  # Already inactive: the earlier terminal state must still confirm Stop.
    report("estop")
    assert robot.reports_stopped
