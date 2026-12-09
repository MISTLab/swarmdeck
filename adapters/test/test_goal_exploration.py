"""Exploring toward a goal the planner cannot route to yet, without ROS."""

import sys
import threading
import time
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from adapters.test.test_objective_planning import (
    authority,
    response_for,
    rig as planning_rig,
)
from adapters import goal_exploration
from adapters.goal_exploration import GoalExploration, is_explorable_refusal


class TargetRequest:
    def __init__(self):
        self.active = False
        self.target = NS(x=0.0, y=0.0, z=0.0)


class Exploration:
    def __init__(self):
        self.active = False
        self.status = "idle"
        self.reason = None
        self.stopped = 0

    def start(self):
        self.active = True
        self.status = "exploring"

    def stop(self, **_):
        self.active = False
        self.status = "stopped"
        self.stopped += 1


def stub_planner_config(monkeypatch):
    """mgg_msgs' PlannerConfigState and rclpy's QoS, without ROS."""
    messages = ModuleType("mgg_msgs.msg")
    messages.PlannerConfigState = object
    monkeypatch.setitem(sys.modules, "mgg_msgs.msg", messages)
    if "rclpy" not in sys.modules:
        monkeypatch.setitem(sys.modules, "rclpy", ModuleType("rclpy"))
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(
            QoSProfile=lambda **kwargs: NS(**kwargs),
            DurabilityPolicy=NS(TRANSIENT_LOCAL="transient_local"),
            ReliabilityPolicy=NS(RELIABLE="reliable"),
        ),
    )


def rig(monkeypatch, probe_outcome="failed"):
    """GoalExploration against a simulated MGG (test_planner_config), which
    applies each target request and publishes its configuration."""
    from adapters.test.test_planner_config import SimulatedMgg

    package = ModuleType("mgg_msgs")
    services = ModuleType("mgg_msgs.srv")
    services.PlannerSetExplorationTarget = NS(Request=TargetRequest)
    monkeypatch.setitem(sys.modules, "mgg_msgs", package)
    monkeypatch.setitem(sys.modules, "mgg_msgs.srv", services)
    stub_planner_config(monkeypatch)
    mgg = SimulatedMgg()
    targets = []
    client = Mock()
    client.service_is_ready.side_effect = lambda: mgg.ready

    def call_async(request):
        targets.append((request.active, request.target.x, request.target.y))
        point = (
            (request.target.x, request.target.y, request.target.z)
            if request.active
            else None
        )
        return mgg.request("target", point)

    client.call_async.side_effect = call_async
    bridge = Mock()
    bridge.id = "robot_1"
    bridge.robot_type = "iridia_drone"  # goal exploration is the drone's
    bridge._goal_generation = 9
    bridge._goal_lock = threading.RLock()
    bridge.exploration_refusal = None
    bridge._odom_pose = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
    bridge.node.create_client.return_value = client
    planner = Mock()
    planner.probe_route.return_value = (probe_outcome, "", None)
    planner.claim_objective.return_value = "claim"
    exploration = Exploration()
    explorer = GoalExploration(
        bridge, planner, exploration, {"explore_to_goal_probe_period_s": 0.5}
    )
    mgg.subscribe(bridge.planner_config.on_state)
    explorer.mgg = mgg
    explorer._next_probe = 0.0
    return explorer, planner, exploration, targets


def target_cleared(explorer):
    """Let the target reconcile (its settle windows pass), then whether MGG
    holds no exploration target."""
    later = time.monotonic() + 1000.0
    for step in range(40):
        explorer.target.tick(later + 0.5 * step)
    return explorer.mgg.state["target"] is None


def settle(explorer):
    probe = explorer._probe
    if probe is not None:
        probe.join(2.0)


def test_only_refusals_exploring_can_fix_are_explorable():
    assert is_explorable_refusal("goal cannot be linked to the global graph; ...")
    assert is_explorable_refusal("no mapped ground under the goal")
    assert is_explorable_refusal("no route over the global graph reaches the goal")
    assert not is_explorable_refusal("odometry is stale")
    assert not is_explorable_refusal("map unavailable")
    assert not is_explorable_refusal(None)


def test_an_unlinkable_current_pose_is_explorable():
    assert is_explorable_refusal("current pose cannot be linked to the global graph")


def test_an_empty_global_graph_is_explorable():
    assert is_explorable_refusal("the global graph is empty")


def test_a_local_lattice_without_admissible_cells_is_explorable():
    assert is_explorable_refusal("the local lattice holds no admissible cell")


def test_explores_toward_the_goal_then_navigates_once_a_route_exists(monkeypatch):
    explorer, planner, exploration, targets = rig(monkeypatch, "ready")
    requested = {"x": 40.0, "y": 3.0}
    assert explorer.begin(requested, {"x": 38.0, "y": 2.0})
    assert exploration.active
    assert targets == [(True, 38.0, 2.0)]
    assert explorer.display_goal == requested
    explorer._next_probe = 0.0
    explorer.tick()
    settle(explorer)
    # Probed without a goal generation, so exploration's own paths cannot
    # supersede it.
    assert planner.probe_route.call_args.args == (requested,)
    explorer.tick()
    assert not exploration.active and exploration.stopped == 1
    assert target_cleared(explorer)
    planner.claim_objective.assert_called_once_with("navigate", requested, probe=None)
    assert explorer.display_goal is None


def test_exploration_running_out_fails_the_goal_with_that_reason(monkeypatch):
    explorer, planner, exploration, targets = rig(monkeypatch, "failed")
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    exploration.active = False
    exploration.status = "complete"
    exploration.reason = "no frontier left"
    explorer.tick()
    message, generation = planner._fail_if_current.call_args.args
    assert message == (
        "the planner could not route to the goal, and exploring toward it "
        "ended (complete: no frontier left)"
    )
    assert generation == 9
    assert target_cleared(explorer) and not explorer.active


UNLINKED_POSE = "current pose cannot be linked to the global graph"


def probe_unlinked(explorer, planner, times):
    planner.probe_route.return_value = ("failed", UNLINKED_POSE, None)
    for _ in range(times):
        explorer._probe_route(explorer._run, explorer.requested_goal)


def test_a_wedged_robot_fails_the_goal_after_six_probes(monkeypatch):
    explorer, planner, exploration, targets = rig(monkeypatch)
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    exploration.status = "waiting"
    probe_unlinked(explorer, planner, 5)
    assert explorer.active and exploration.active
    assert explorer.last_probe_reason == UNLINKED_POSE
    planner._fail_if_current.assert_not_called()
    probe_unlinked(explorer, planner, 1)
    planner._fail_if_current.assert_called_once_with(UNLINKED_POSE, 9)
    assert not explorer.active and not exploration.active
    assert target_cleared(explorer)
    explorer.tick()
    planner._fail_if_current.assert_called_once()


def test_a_wedged_robot_fails_the_goal_after_the_stuck_time(monkeypatch):
    explorer, planner, exploration, _targets = rig(monkeypatch)
    explorer.stuck_s = 60.0
    clock = [1000.0]
    monkeypatch.setattr(goal_exploration.time, "monotonic", lambda: clock[0])
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    probe_unlinked(explorer, planner, 1)
    clock[0] += 59.0
    probe_unlinked(explorer, planner, 1)
    planner._fail_if_current.assert_not_called()
    clock[0] += 1.0
    probe_unlinked(explorer, planner, 1)
    planner._fail_if_current.assert_called_once_with(UNLINKED_POSE, 9)
    assert not exploration.active


def test_a_robot_that_moves_resets_the_stuck_limit(monkeypatch):
    explorer, planner, exploration, _targets = rig(monkeypatch)
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    probe_unlinked(explorer, planner, 5)
    explorer.bridge._odom_pose = {"x": 0.6, "y": 0.0}
    probe_unlinked(explorer, planner, 5)
    assert explorer.active and exploration.active
    planner._fail_if_current.assert_not_called()
    probe_unlinked(explorer, planner, 1)
    planner._fail_if_current.assert_called_once_with(UNLINKED_POSE, 9)


def test_map_pose_movement_resets_the_stuck_limit_without_odom_pose(monkeypatch):
    explorer, planner, exploration, _targets = rig(monkeypatch)
    # As in adapter_sim: no _odom_pose, only map_pose().
    del explorer.bridge._odom_pose
    pose = {"x": 0.0, "y": 0.0}
    explorer.bridge.map_pose = lambda: dict(pose)
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    probe_unlinked(explorer, planner, 5)
    pose["x"] = 0.6
    probe_unlinked(explorer, planner, 5)
    assert explorer.active and exploration.active
    planner._fail_if_current.assert_not_called()
    probe_unlinked(explorer, planner, 1)
    planner._fail_if_current.assert_called_once_with(UNLINKED_POSE, 9)


def test_probes_without_a_robot_pose_do_not_count_toward_the_stuck_limit(
    monkeypatch,
):
    explorer, planner, exploration, _targets = rig(monkeypatch)
    del explorer.bridge._odom_pose
    explorer.bridge.map_pose = Mock(side_effect=RuntimeError("no pose"))
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    probe_unlinked(explorer, planner, 20)
    assert explorer.active and exploration.active
    assert explorer.last_probe_reason == UNLINKED_POSE
    planner._fail_if_current.assert_not_called()


def test_transient_planner_errors_neither_advance_nor_reset_the_stuck_count(
    monkeypatch,
):
    explorer, planner, exploration, _targets = rig(monkeypatch)
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    transient = (
        "MGG returned a stale map identity",
        "MGG objective request timed out",
        "MGG is not ready",
    )
    for error in transient:
        probe_unlinked(explorer, planner, 1)
        planner.probe_route.return_value = ("failed", error, None)
        explorer._probe_route(explorer._run, explorer.requested_goal)
        assert explorer.last_probe_reason == error
    probe_unlinked(explorer, planner, 2)
    assert explorer.active and exploration.active
    planner._fail_if_current.assert_not_called()
    probe_unlinked(explorer, planner, 1)
    planner._fail_if_current.assert_called_once_with(UNLINKED_POSE, 9)


def test_a_wedged_robot_on_an_empty_graph_says_it_explored_first(monkeypatch):
    explorer, planner, _exploration, _targets = rig(monkeypatch)
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    planner.probe_route.return_value = ("failed", "the global graph is empty", None)
    for _ in range(6):
        explorer._probe_route(explorer._run, explorer.requested_goal)
    planner._fail_if_current.assert_called_once_with(
        "explored toward the goal without getting onto the route map: "
        "the global graph is empty",
        9,
    )


def test_goal_side_refusals_do_not_count_toward_the_stuck_limit(monkeypatch):
    explorer, planner, exploration, _targets = rig(monkeypatch)
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    planner.probe_route.return_value = ("failed", "goal cannot be linked", None)
    for _ in range(10):
        explorer._probe_route(explorer._run, explorer.requested_goal)
    assert explorer.active and exploration.active
    planner._fail_if_current.assert_not_called()


def test_operator_command_ends_it_quietly(monkeypatch):
    explorer, planner, exploration, targets = rig(monkeypatch, "failed")
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    explorer.cancel()
    assert not explorer.active and target_cleared(explorer)
    explorer.tick()
    planner._fail_if_current.assert_not_called()
    planner.claim_objective.assert_not_called()


def test_the_target_is_sent_again_to_a_restarted_planner(monkeypatch):
    explorer, _planner, exploration, targets = rig(monkeypatch, "failed")
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    explorer._next_probe = float("inf")
    explorer.tick()
    assert targets == [(True, 38.0, 2.0)]
    # The service going away and coming back says nothing of the target.
    explorer.mgg.ready = False
    explorer.tick()
    explorer.mgg.ready = True
    explorer.tick()
    assert targets == [(True, 38.0, 2.0)]
    # MGG restarts: a fresh planner publishes its state, without the target.
    explorer.mgg.restart()
    explorer.tick()
    assert targets == [(True, 38.0, 2.0), (True, 38.0, 2.0)]
    explorer.tick()
    assert len(targets) == 2 and exploration.active
    assert explorer.mgg.state["target"] == (38.0, 2.0, 0.0)


def test_a_planner_restarting_after_the_goal_ended_is_sent_nothing(monkeypatch):
    explorer, _planner, _exploration, targets = rig(monkeypatch, "failed")
    explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    explorer.cancel()
    assert target_cleared(explorer)
    sent = len(targets)
    explorer.mgg.restart()
    explorer.tick()
    assert len(targets) == sent and targets[-1][0] is False


def test_no_handoff_when_exploration_cannot_start(monkeypatch):
    explorer, _planner, exploration, targets = rig(monkeypatch)
    exploration.start = lambda: None
    assert not explorer.begin({"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0})
    assert not explorer.active and target_cleared(explorer)


def test_a_superseded_goal_generation_starts_no_exploration(monkeypatch):
    explorer, _planner, exploration, targets = rig(monkeypatch)
    stale = explorer.bridge._goal_generation - 1
    assert not explorer.begin(
        {"x": 40.0, "y": 3.0}, {"x": 38.0, "y": 2.0}, expected_generation=stale
    )
    assert not explorer.active and not exploration.active
    assert targets == [] and explorer.display_goal is None
    assert explorer.begin(
        {"x": 40.0, "y": 3.0},
        {"x": 38.0, "y": 2.0},
        expected_generation=explorer.bridge._goal_generation,
    )
    assert exploration.active and targets == [(True, 38.0, 2.0)]


def refused_then_routed_rig(monkeypatch):
    """A real planner whose first objective is refused for an explorable
    reason (later ones are routed), with a real GoalExploration installed."""
    from adapters.test.test_objective_planning import NO_ROUTE, Response
    from adapters.test.test_planner_config import SimulatedMgg

    bridge, planner, client = planning_rig(
        monkeypatch,
        lambda request: (
            response_for(request, status=Response.UNREACHABLE, reason=NO_ROUTE)
            if client.call_async.call_count == 1
            else response_for(request)
        ),
    )
    services = sys.modules["mgg_msgs.srv"]
    services.PlannerSetExplorationTarget = NS(Request=TargetRequest)
    stub_planner_config(monkeypatch)
    mgg = SimulatedMgg()
    target_client = Mock()
    target_client.service_is_ready.return_value = True
    target_client.call_async.side_effect = lambda request: mgg.request(
        "target",
        (
            (request.target.x, request.target.y, request.target.z)
            if request.active
            else None
        ),
    )
    bridge.node.create_client.return_value = target_client
    exploration = Exploration()
    explorer = GoalExploration(bridge, planner, exploration, {})
    explorer.mgg = mgg
    mgg.subscribe(bridge.planner_config.on_state)
    bridge.goal_exploration = explorer
    return bridge, planner, explorer, exploration, target_client


def explore_toward_unrouted_goal(planner):
    claim = planner.claim_objective(
        "navigate", {"x": 40.0, "y": 3.0}, explore_if_unknown=True
    )
    assert planner.execute_claimed(claim) is False
    return claim


def test_a_claim_superseded_before_its_exploration_begins_explores_nothing(
    monkeypatch,
):
    """Review r0 M1 follow-up: claim A's handoff passed the planner's
    ownership check; claim B is made before exploration begins. A must not
    start exploring, and B then executes."""
    bridge, planner, explorer, exploration, target_client = refused_then_routed_rig(
        monkeypatch
    )
    begin, claims = explorer.begin, []

    def superseded_then_begin(*args, **kwargs):
        claims.append(planner.claim_objective("navigate", {"x": 2.0, "y": 1.0}))
        return begin(*args, **kwargs)

    monkeypatch.setattr(explorer, "begin", superseded_then_begin)
    explore_toward_unrouted_goal(planner)

    assert not explorer.active and not exploration.active
    target_client.call_async.assert_not_called()
    assert planner._nav_failure_reason is None
    assert planner.execute_claimed(claims[0]), "B executes"
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        claims[0].generation
    )


def test_an_operator_claim_after_its_early_cancel_stops_goal_exploration(
    monkeypatch,
):
    """sd-claims item 4: operator objective B's dispatch cancels goal
    exploration outside the goal lock (adapters/session.py), then A's handoff
    begins exploring, then B claims. B's claim stops that exploration."""
    bridge, planner, explorer, exploration, target_client = refused_then_routed_rig(
        monkeypatch
    )
    claim_a = planner.claim_objective(
        "navigate", {"x": 40.0, "y": 3.0}, explore_if_unknown=True
    )
    explorer.cancel()  # B's dispatch: nothing to cancel yet
    exploration.stop()
    assert planner.execute_claimed(claim_a) is False  # A begins exploring
    assert explorer.active and exploration.active

    with bridge._goal_lock:  # B's dispatch claims under the goal lock
        claim_b = planner.claim_objective("navigate", {"x": 2.0, "y": 1.0})

    assert not explorer.active and not exploration.active
    assert explorer.display_goal is None
    assert target_cleared(explorer)
    assert planner.execute_claimed(claim_b), "B executes"
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        claim_b.generation
    )
    assert bridge.nav_status == "active"


class WatchedLock:
    """The bridge goal lock, reporting when the watched thread first tries
    to take it."""

    def __init__(self):
        self.lock = threading.RLock()
        self.watched = None
        self.attempted = threading.Event()

    def __enter__(self):
        if threading.current_thread() is self.watched:
            self.attempted.set()
        self.lock.acquire()
        return self

    def __exit__(self, *_exc):
        self.lock.release()


def test_an_operator_cancel_during_begin_waits_for_the_started_exploration(
    monkeypatch,
):
    """Review sd-claims r0 P1: A's begin has published its run (active) and
    not yet started exploring when B's dispatch cancels goal exploration,
    stops exploration and claims. The cancel must not clear A's run before
    A starts exploring, or B's claim finds nothing to stop."""
    bridge, planner, explorer, exploration, target_client = refused_then_routed_rig(
        monkeypatch
    )
    goal_lock = WatchedLock()
    bridge._goal_lock = goal_lock
    published, release = threading.Event(), threading.Event()
    publish = target_client.call_async.side_effect

    def publish_then_pause(request):
        if request.active and not published.is_set():
            published.set()  # A: active, exploration not started yet
            assert release.wait(timeout=5.0)
        return publish(request)

    target_client.call_async.side_effect = publish_then_pause
    claim_a = planner.claim_objective(
        "navigate", {"x": 40.0, "y": 3.0}, explore_if_unknown=True
    )
    first = threading.Thread(
        target=planner.execute_claimed, args=(claim_a,), daemon=True
    )
    first.start()
    assert published.wait(timeout=5.0), "A is inside begin"
    assert explorer.active and not exploration.active
    claims = []

    def dispatch():  # adapters/session.py dispatch_command, plan_objective
        explorer.cancel()
        exploration.stop()
        with bridge._goal_lock:
            claims.append(planner.claim_objective("navigate", {"x": 2.0, "y": 1.0}))

    operator = threading.Thread(target=dispatch, daemon=True)
    goal_lock.watched = operator
    operator.start()
    assert goal_lock.attempted.wait(timeout=5.0), "B waits for the goal lock"
    release.set()
    first.join(timeout=5.0)
    operator.join(timeout=5.0)
    assert not first.is_alive() and not operator.is_alive()

    assert not explorer.active and not exploration.active
    assert explorer.display_goal is None
    assert planner.execute_claimed(claims[0]), "B executes"
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        claims[0].generation
    )
    assert bridge.nav_status == "active"


def test_a_battery_return_claim_stops_goal_exploration(monkeypatch):
    """sd-claims item 4: a claim made outside session dispatch, as the
    drone's battery return claims return_home, stops goal exploration."""
    bridge, planner, explorer, exploration, target_client = refused_then_routed_rig(
        monkeypatch
    )
    current = authority()
    current["home"] = {
        "keyframe_id": "home",
        "T_navigation_home": [
            [1.0, 0.0, 0.0, -3.0],
            [0.0, 1.0, 0.0, 2.0],
            [0.0, 0.0, 1.0, 0.4],
            [0.0, 0.0, 0.0, 1.0],
        ],
    }
    planner.authority_reader = NS(current=lambda: current)
    explore_toward_unrouted_goal(planner)
    assert explorer.active and exploration.active

    claim = planner.claim_objective("return_home")

    assert not explorer.active and not exploration.active
    assert target_cleared(explorer)
    assert planner.execute_claimed(claim), "the return home executes"
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        claim.generation
    )
    assert bridge.nav_status == "active"


def real_planner_rig(monkeypatch, requested=None):
    bridge, planner, client = planning_rig(monkeypatch, response_for)
    services = sys.modules["mgg_msgs.srv"]
    services.PlannerSetExplorationTarget = NS(Request=TargetRequest)
    stub_planner_config(monkeypatch)
    target_client = Mock()
    target_client.service_is_ready.return_value = True
    bridge.node.create_client.return_value = target_client
    exploration = Exploration()
    explorer = GoalExploration(bridge, planner, exploration, {})
    current = authority()
    planner.authority_reader = NS(current=lambda: current)
    if requested is None:
        requested = {"x": 2.0, "y": 1.0, "z": 0.0}
    goal = planner._goal_in_frame(requested, current)
    explorer.begin(requested, goal)
    done = threading.Event()
    execute = planner.execute_claimed

    def execute_and_signal(claim):
        try:
            return execute(claim)
        finally:
            done.set()

    monkeypatch.setattr(planner, "execute_claimed", execute_and_signal)
    return explorer, planner, bridge, client, current, done


def handoff(explorer, done):
    explorer.tick()
    assert done.wait(2.0), "objective handoff did not finish"


def test_the_handoff_claim_leaves_its_own_navigation_alone(monkeypatch):
    """sd-claims item 4: every claim stops goal exploration; _navigate's own
    claim finds its run already ended, so it neither stops exploration again
    nor disturbs the navigation it hands off to."""
    explorer, planner, bridge, client, _, done = real_planner_rig(monkeypatch)
    bridge.goal_exploration = explorer
    explorer._probe_route(explorer._run, explorer.requested_goal)
    handoff(explorer, done)
    assert not explorer.active and explorer.exploration.stopped == 1
    assert client.call_async.call_count == 1
    assert bridge.follow_path.call_count == 1
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        bridge._goal_generation
    )
    assert bridge.nav_status == "active"


def test_same_identity_follows_probe_path_without_second_mgg_call(monkeypatch):
    explorer, planner, bridge, client, _, done = real_planner_rig(monkeypatch)
    original_call = client.call_async.side_effect

    def exploration_moves_during_probe(request):
        result = original_call(request)
        bridge.cancel_goal()
        return result

    client.call_async.side_effect = exploration_moves_during_probe
    explorer._probe_route(explorer._run, explorer.requested_goal)
    handoff(explorer, done)
    assert client.call_async.call_count == 1
    plan = bridge.follow_path.call_args.args[0]
    assert [(p.x, p.y) for p in plan.poses] == [(0.0, 0.0), (2.0, 1.0)]
    assert planner.global_display_plan() is plan


@pytest.mark.parametrize(
    "field, value",
    [
        ("mission_id", "mission-2"),
        ("component_id", "component-b"),
        ("map_epoch", 8),
        ("mapping_graph_revision", 4),
        ("geometry_revision", "b" * 64),
        ("map_source_stamp", {"sec": 4, "nanosec": 6}),
        ("navigation_frame", "robot_1/new_frame"),
    ],
)
def test_changed_probe_identity_replans(monkeypatch, field, value):
    explorer, planner, bridge, client, current, done = real_planner_rig(monkeypatch)
    claim_objective = planner.claim_objective

    def claim_after_identity_change(*args, **kwargs):
        current[field] = value
        if field == "navigation_frame":
            planner.frame = value
        return claim_objective(*args, **kwargs)

    monkeypatch.setattr(planner, "claim_objective", claim_after_identity_change)
    explorer._probe_route(explorer._run, explorer.requested_goal)
    handoff(explorer, done)
    assert client.call_async.call_count == 2
    assert bridge.nav_status == "active"
    assert bridge.follow_path.call_args.args[0].frame_id == planner.frame


def test_map_change_during_probe_replans_instead_of_relabelling_probe(monkeypatch):
    explorer, _, bridge, client, current, done = real_planner_rig(monkeypatch)
    original_call = client.call_async.side_effect

    def change_after_request(request):
        result = original_call(request)
        current["mapping_graph_revision"] += 1
        return result

    client.call_async.side_effect = change_after_request
    explorer._probe_route(explorer._run, explorer.requested_goal)
    handoff(explorer, done)
    assert client.call_async.call_count == 2
    assert bridge.nav_status == "active"


@pytest.mark.parametrize("same_goal", [False, True])
def test_late_probe_cannot_handoff_to_another_exploration_run(monkeypatch, same_goal):
    explorer, planner, bridge, client, current, _ = real_planner_rig(monkeypatch)
    original_call = client.call_async.side_effect

    def supersede_during_probe(request):
        result = original_call(request)
        explorer.cancel()
        requested = {"x": 2.0 if same_goal else 8.0, "y": 1.0}
        explorer.begin(requested, planner._goal_in_frame(requested, current))
        return result

    client.call_async.side_effect = supersede_during_probe
    explorer._probe_route(explorer._run, explorer.requested_goal)
    explorer.tick()
    assert explorer.active
    assert client.call_async.call_count == 1
    bridge.follow_path.assert_not_called()


def test_operator_generation_after_handoff_cannot_execute_probe(monkeypatch):
    explorer, planner, bridge, client, _, done = real_planner_rig(monkeypatch)
    execute = planner.execute_claimed

    def supersede_claim(claim):
        bridge.cancel_goal()
        return execute(claim)

    monkeypatch.setattr(planner, "execute_claimed", supersede_claim)
    explorer._probe_route(explorer._run, explorer.requested_goal)
    handoff(explorer, done)
    assert client.call_async.call_count == 1
    bridge.follow_path.assert_not_called()


def test_correction_before_probe_resolves_requested_goal_and_reuses_route(monkeypatch):
    requested = {
        "x": 2.0,
        "y": 1.0,
        "z": 0.0,
        "component_goal": {"x": 2.0, "y": 1.0, "z": 0.0, "yaw": 0.0},
    }
    explorer, planner, bridge, client, current, done = real_planner_rig(
        monkeypatch, requested
    )
    # Correction after begin, but no further change between probe and claim.
    current["T_component_navigation"][0][3] = 0.5
    current["mapping_graph_revision"] += 1
    explorer._next_probe = 0.0
    explorer.tick()
    settle(explorer)
    handoff(explorer, done)
    assert client.call_async.call_count == 1
    request = client.call_async.call_args.args[0]
    assert (request.goal.position.x, request.goal.position.y) == (1.5, 1.0)
    plan = bridge.follow_path.call_args.args[0]
    assert (plan.poses[-1].x, plan.poses[-1].y) == (1.5, 1.0)
    assert planner.global_display_plan() is plan


@pytest.mark.parametrize("status", ["complete", "locally_exhausted", "blocked"])
def test_exhaustion_tick_cannot_fail_a_probe_claimed_during_end(monkeypatch, status):
    explorer, planner, bridge, client, _, done = real_planner_rig(monkeypatch)
    explorer.exploration.active = False
    explorer.exploration.status = status
    end = explorer._end

    def probe_claims_before_tick_ends_run(run):
        # tick already read the exhausted status. Let the probe finish its
        # handoff before tick attempts to end the same exploration run.
        monkeypatch.setattr(explorer, "_end", end)
        probe = threading.Thread(
            target=explorer._probe_route, args=(run, explorer.requested_goal)
        )
        probe.start()
        probe.join(2.0)
        assert not probe.is_alive()
        assert done.wait(2.0)
        return end(run)

    monkeypatch.setattr(explorer, "_end", probe_claims_before_tick_ends_run)
    explorer.tick()
    assert bridge.nav_status == "active"
    assert planner.global_display_plan() is not None
    assert planner._nav_failure_reason is None
    assert client.call_async.call_count == 1
    bridge.follow_path.assert_called_once()


def test_ready_probe_hands_off_without_waiting_for_another_tick(monkeypatch):
    explorer, _, bridge, client, _, done = real_planner_rig(monkeypatch)
    explorer._next_probe = 0.0
    explorer.tick()
    settle(explorer)
    assert done.wait(2.0), "ready probe waited for another timer tick"
    assert not explorer.active
    assert bridge.nav_status == "active"
    assert client.call_async.call_count == 1


def test_teleop_pause_keeps_target_and_prevents_a_late_probe_takeover(monkeypatch):
    explorer, planner, exploration, targets = rig(monkeypatch)
    explorer.active = True
    exploration.active = True
    exploration.teleop_paused = True
    run = explorer._run
    explorer.tick()
    planner.probe_route.assert_not_called()
    explorer._navigate(run, {"x": 2, "y": 0}, None)
    explorer._fail_wedged(run, "blocked")
    assert explorer.active and exploration.active
    planner.claim_objective.assert_not_called()
    assert exploration.stopped == 0
