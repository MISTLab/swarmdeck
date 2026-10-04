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
