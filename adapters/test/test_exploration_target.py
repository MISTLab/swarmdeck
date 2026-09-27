"""MGG's one exploration target, shared by explore-to-goal and "Explore here".

Against a simulated target service: requests change its state as delivered,
and a restart forgets it.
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
from adapters.test.test_latest_request import Server

GOAL = "explore_to_goal"
REGION = "explore_region"
A = (38.0, 2.0, 0.0)
B = (10.0, 0.0, 1.3)


def writer(server):
    return ExplorationTarget(
        server, lambda point: point, lambda _text: None, restart_key=server.key
    )


def deliver_all(server, target, now):
    while server.pending:
        server.deliver()
        target.tick(now)


def test_the_latest_set_wins_and_only_the_owner_clears():
    server = Server(initial=None)
    target = writer(server)
    target.set(REGION, B, 0.0)
    target.set(GOAL, A, 0.1)  # explore-to-goal takes over
    assert target.clear(REGION, 0.2) is False  # the region task ends later
    target.tick(0.3)
    assert server.state == A and target.owner == GOAL
    assert target.clear(GOAL, 0.4) is True
    target.tick(0.5)
    assert server.state is None and target.owner is None


def test_goal_to_region_handoff_ends_on_the_region_target():
    """Cancelling explore-to-goal and starting "Explore here" at once: the
    goal's clear cannot land after the region's target."""
    server = Server(initial=None, auto=False)
    target = writer(server)
    target.set(GOAL, A, 0.0)
    server.deliver()
    target.tick(0.1)
    target.clear(GOAL, 0.2)  # the session cancels explore-to-goal
    target.set(REGION, B, 0.2)  # then "Explore here" starts
    for now in (0.3, 0.4, 0.5):
        target.tick(now)
        if server.pending:
            server.deliver()
    assert server.state == B and target.is_confirmed(REGION, B)
    assert server.sent[-1] == B and server.most_outstanding == 1


def test_region_to_goal_handoff_keeps_the_goal_target():
    server = Server(initial=None, auto=False)
    target = writer(server)
    target.set(REGION, B, 0.0)
    target.set(GOAL, A, 0.1)  # an operator goal while the region's is in flight
    target.clear(REGION, 0.2)  # the region task ends
    for now in (0.3, 0.4, 0.5):
        target.tick(now)
        if server.pending:
            server.deliver()
    assert server.state == A and target.is_confirmed(GOAL, A)
    assert not target.is_confirmed(REGION, B)


def test_a_restart_during_goal_exploration_after_a_region_task_replays_the_goal():
    server = Server(initial=None)
    target = writer(server)
    target.set(REGION, B, 0.0)
    target.clear(REGION, 0.1)
    target.set(GOAL, A, 0.2)
    target.tick(0.3)
    sent = len(server.sent)
    server.restart()
    target.tick(0.5)
    target.tick(0.7)
    assert server.sent[sent:] == [A]  # only the current owner's value
    assert server.state == A


def test_explore_to_goal_and_the_region_share_one_writer_per_robot(monkeypatch):
    package = ModuleType("mgg_msgs")
    services = ModuleType("mgg_msgs.srv")

    class Request:
        def __init__(self):
            self.active = False
            self.target = NS(x=0.0, y=0.0, z=0.0)

    services.PlannerSetExplorationTarget = NS(Request=Request)
    monkeypatch.setitem(sys.modules, "mgg_msgs", package)
    monkeypatch.setitem(sys.modules, "mgg_msgs.srv", services)
    server = Server(initial=None)
    states = []

    def call_async(request):
        point = (
            (request.target.x, request.target.y, request.target.z)
            if request.active
            else None
        )
        states.append(point)
        return server.call_async(point)

    client = NS(service_is_ready=server.service_is_ready, call_async=call_async)
    bridge = Mock()
    bridge.id = "robot_4"
    bridge._goal_lock = threading.RLock()
    bridge.node.create_client.return_value = client
    bridge.node.get_publishers_info_by_topic = lambda _topic: [
        NS(endpoint_gid=[server.incarnation])
    ]
    del bridge.exploration_target
    exploration = NS(active=False, status="idle", reason=None)

    def start():
        exploration.active = True

    exploration.start = start
    explorer = GoalExploration(bridge, Mock(), exploration, {})
    assert exploration_target_for(bridge, "/robot_4/mgg") is explorer.target
    bridge.node.create_client.assert_called_once()
    # A region task came and went, then explore-to-goal; then MGG restarts.
    explorer.target.set(REGION, B, 0.0)
    explorer.target.clear(REGION, 0.1)
    assert explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    explorer._next_probe = float("inf")
    explorer.tick()
    server.restart()
    explorer.tick()
    explorer.tick()
    assert server.state == A and states[-1] == A
    # An operator command ends explore-to-goal: its target goes.
    explorer.cancel()
    explorer.tick()
    assert server.state is None
