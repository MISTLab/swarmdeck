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


def test_exploration_done_requires_complete_and_three_cycles(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    for i in range(1, 5):
        executor.on_status(status(executor, i))
    assert explorer.active
    executor.on_guidance(guidance(executor))
    for i in (5, 6):
        executor.on_status(status(executor, i))
    assert explorer.active
    executor.on_status(status(executor, 6))  # latched duplicate is not a cycle
    assert explorer.active
    executor.on_status(status(executor, 7))
    assert not explorer.active and explorer.end[0] == "locally_exhausted"


def test_pending_cycle_and_new_target_reset_exhaustion(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    explorer.start()
    accept(clients)
    executor.on_guidance(guidance(executor))
    executor.on_status(status(executor, 1))
    executor.on_status(status(executor, 2, "waiting_for_map"))
    executor.on_status(status(executor, 3))
    executor.on_status(status(executor, 4))
    assert explorer.active
    executor.on_guidance(guidance(executor, 2, 1))
    old_route = executor.route_id
    executor.on_guidance(guidance(executor, 3, 1))
    assert executor.route_id == old_route
    changed = guidance(executor, 4, 1)
    changed.target.x = 9.0
    executor.on_guidance(changed)
    assert executor.route_id != old_route
    executor.on_status(status(executor, 5))
    assert explorer.active


def test_configure_ground_only(monkeypatch):
    from adapters.exploration import configure_exploration
    import adapters.exploration as module

    monkeypatch.setattr(module, "MggExploration", Mock(return_value="legacy"))
    import adapters.continuous_exploration as continuous

    monkeypatch.setattr(
        continuous, "ContinuousExploration", Mock(return_value="continuous")
    )
    for kind, architecture, expected in (
        ("bunker", "v2", "continuous"),
        ("drone", "v2", "legacy"),
        ("bunker", "legacy", "legacy"),
    ):
        bridge = NS(
            robot_type=kind,
            cfg={
                "exploration_architecture": architecture,
                "exploration": {"enabled": True},
            },
            path_client=Mock(),
        )
        configure_exploration(bridge)
        assert bridge.exploration == expected


def test_sim_fleet_passes_architecture_to_both_adapter_consumers(
    sim_module, monkeypatch
):
    robot = Mock()
    monkeypatch.setattr(sim_module, "RobotBridge", robot)
    sim_module.build_bridges(
        Mock(), "http://unused", "r", ["bunker"], {}, {}, architecture="v2"
    )
    kwargs = robot.call_args.kwargs
    assert kwargs["exploration_config"]["exploration_architecture"] == "v2"
    assert kwargs["planning_config"]["exploration_architecture"] == "v2"


def test_repeated_complete_guidance_does_not_starve_three_cycles(local_rig):
    bridge, executor, clients = local_rig
    explorer = ContinuousExploration(bridge, {})
    old_generation = bridge._goal_generation
    explorer.start()
    assert bridge._goal_generation > old_generation
    accept(clients)
    for cycle in range(1, 4):
        executor.on_guidance(guidance(executor, cycle))
        executor.on_status(status(executor, cycle))
    assert explorer.end[0] == "locally_exhausted"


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
