"""MGG's one exploration target, shared by explore-to-goal and "Explore here".

Against a simulated MGG (test_planner_config.SimulatedMgg): requests change
its target as delivered, it publishes its configuration after each change,
and a restart is a fresh planner without a target.
"""

import sys
import threading
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import Mock

from adapters.exploration_target import (
    ExplorationTarget,
    exploration_target_for,
)
from adapters.goal_exploration import GoalExploration
from adapters.planner_config import PlannerConfigObserver
from adapters.test.test_planner_config import SimulatedMgg, run

GOAL = "explore_to_goal"
REGION = "explore_region"
A = (38.0, 2.0, 0.0)
B = (10.0, 0.0, 1.3)


def writer(mgg):
    observer = PlannerConfigObserver()
    mgg.subscribe(observer.on_state)
    return ExplorationTarget(
        mgg.target_client, lambda point: point, observer.snapshot, lambda _t: None
    )


def settle(mgg, target, start, end):
    return run(target, start, end, mgg)


def test_the_latest_set_wins_and_only_the_owner_clears():
    mgg = SimulatedMgg()
    target = writer(mgg)
    target.set(REGION, B, 0.0)
    target.set(GOAL, A, 0.1)  # explore-to-goal takes over
    assert target.clear(REGION, 0.2) is False  # the region task ends later
    settle(mgg, target, 0.3, 3.0)
    assert mgg.state["target"] == A and target.owner == GOAL
    assert target.is_confirmed(GOAL, A)
    assert target.clear(GOAL, 3.1) is True
    settle(mgg, target, 3.2, 6.0)
    assert mgg.state["target"] is None and target.owner is None
    assert target.is_confirmed(None, None)


def test_goal_to_region_handoff_ends_on_the_region_target():
    """Cancelling explore-to-goal and starting "Explore here" at once: the
    goal's clear cannot land after the region's target."""
    mgg = SimulatedMgg(auto=False)
    target = writer(mgg)
    target.set(GOAL, A, 0.0)
    mgg.deliver()
    settle(mgg, target, 0.1, 2.0)
    target.clear(GOAL, 2.1)  # the session cancels explore-to-goal
    target.set(REGION, B, 2.1)  # then "Explore here" starts
    settle(mgg, target, 2.2, 6.0)
    assert mgg.state["target"] == B and target.is_confirmed(REGION, B)
    assert mgg.most_outstanding == 1


def test_region_to_goal_handoff_keeps_the_goal_target():
    mgg = SimulatedMgg(auto=False)
    target = writer(mgg)
    target.set(REGION, B, 0.0)
    target.set(GOAL, A, 0.1)  # an operator goal while the region's is in flight
    target.clear(REGION, 0.2)  # the region task ends
    settle(mgg, target, 0.3, 6.0)
    assert mgg.state["target"] == A and target.is_confirmed(GOAL, A)
    assert not target.is_confirmed(REGION, B)


def test_a_restart_during_goal_exploration_after_a_region_task_replays_the_goal():
    mgg = SimulatedMgg()
    target = writer(mgg)
    target.set(REGION, B, 0.0)
    settle(mgg, target, 0.1, 2.0)
    target.clear(REGION, 2.1)
    settle(mgg, target, 2.2, 4.0)
    target.set(GOAL, A, 4.1)
    settle(mgg, target, 4.2, 6.0)
    sent = len(mgg.sent["target"])
    mgg.restart()
    settle(mgg, target, 6.1, 9.0)
    assert mgg.sent["target"][sent:] == [A]  # only the current owner's value
    assert mgg.state["target"] == A


def test_explore_to_goal_and_the_region_share_one_writer_per_robot(monkeypatch):
    mgg = SimulatedMgg()
    package = ModuleType("mgg_msgs")
    services = ModuleType("mgg_msgs.srv")
    messages = ModuleType("mgg_msgs.msg")

    class Request:
        def __init__(self):
            self.active = False
            self.target = NS(x=0.0, y=0.0, z=0.0)

    services.PlannerSetExplorationTarget = NS(Request=Request)
    messages.PlannerConfigState = object
    monkeypatch.setitem(sys.modules, "mgg_msgs", package)
    monkeypatch.setitem(sys.modules, "mgg_msgs.srv", services)
    monkeypatch.setitem(sys.modules, "mgg_msgs.msg", messages)
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(
            QoSProfile=lambda **kwargs: NS(**kwargs),
            DurabilityPolicy=NS(TRANSIENT_LOCAL="transient_local"),
            ReliabilityPolicy=NS(RELIABLE="reliable"),
        ),
    )

    def call_async(request):
        point = (
            (request.target.x, request.target.y, request.target.z)
            if request.active
            else None
        )
        return mgg.request("target", point)

    client = NS(service_is_ready=lambda: mgg.ready, call_async=call_async)
    bridge = Mock()
    bridge.id = "robot_4"
    bridge._goal_lock = threading.RLock()
    bridge.node.create_client.return_value = client
    subscriptions = []
    bridge.node.create_subscription.side_effect = (
        lambda _type, topic, callback, qos: subscriptions.append((topic, callback))
    )
    del bridge.exploration_target
    del bridge.planner_config
    del bridge.exploration_refusal
    exploration = NS(active=False, status="idle", reason=None)

    def start():
        exploration.active = True

    exploration.start = start
    explorer = GoalExploration(bridge, Mock(), exploration, {})
    assert exploration_target_for(bridge, "/robot_4/mgg") is explorer.target
    bridge.node.create_client.assert_called_once()
    [(topic, on_state)] = subscriptions
    assert topic == "/robot_4/mgg/planner_config_state"
    mgg.subscribe(on_state)
    # A region task came and went, then explore-to-goal; then MGG restarts.
    now = [0.0]

    def clock():
        return now[0]

    monkeypatch.setattr("adapters.goal_exploration.time.monotonic", clock)
    explorer.target.set(REGION, B, 0.0)
    explorer.target.clear(REGION, 0.1)
    now[0] = 2.0
    assert explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    explorer._next_probe = float("inf")
    for _ in range(20):
        now[0] += 0.5
        explorer.tick()
    assert mgg.state["target"] == A
    mgg.restart()
    for _ in range(6):
        now[0] += 0.5
        explorer.tick()
    assert mgg.state["target"] == A
    # An operator command ends explore-to-goal: its target goes.
    explorer.cancel()
    for _ in range(6):
        now[0] += 0.5
        explorer.tick()
    assert mgg.state["target"] is None
