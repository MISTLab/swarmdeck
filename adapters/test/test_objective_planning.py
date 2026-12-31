"""Whole-route MGG objective planning boundary without a ROS installation."""

from concurrent.futures import Future
from copy import deepcopy
import math
import sys
import threading
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from adapters.objective_planning import MggObjectivePlanning


class Request:
    NAVIGATE = 1
    RETURN_HOME = 2

    def __init__(self):
        self.goal = pose(0.0, 0.0)
        self.mission_id = ""
        self.objective = 0
        self.component_id = ""
        self.map_epoch = 0
        self.mapping_graph_revision = 0
        self.geometry_revision = ""
        self.map_source_stamp = NS(sec=0, nanosec=0)


class Response:
    SUCCEEDED = 0
    UNREACHABLE = 1
    STALE_REVISION = 2
    UNSUPPORTED_OBJECTIVE = 3
    BLOCKED = 4


class Service:
    Request = Request
    Response = Response


def pose(x, y, z=0.0, yaw=0.0):
    return NS(
        position=NS(x=x, y=y, z=z),
        orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
    )


def authority(revision=3, component="component-a"):
    return {
        "mission_id": "mission-1",
        "component_id": component,
        "navigation_frame": "robot_1/navigation_frame",
        "map_epoch": 7,
        "mapping_graph_revision": revision,
        "geometry_revision": "a" * 64,
        "map_source_stamp": {"sec": 4, "nanosec": 5},
        "T_component_navigation": [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
    }


def response_for(request, path=None, status=Response.SUCCEEDED, reason=""):
    path = path or [
        pose(0, 0, request.goal.position.z),
        pose(request.goal.position.x, request.goal.position.y, request.goal.position.z),
    ]
    return NS(
        status=status,
        component_id=request.component_id,
        map_epoch=request.map_epoch,
        mapping_graph_revision=request.mapping_graph_revision,
        geometry_revision=request.geometry_revision,
        map_source_stamp=deepcopy(request.map_source_stamp),
        path=path,
        reason=reason,
    )


def completed(value):
    future = Future()
    future.set_result(value)
    return future


def rig(monkeypatch, responder, config=None):
    package = ModuleType("mgg_msgs")
    services = ModuleType("mgg_msgs.srv")
    services.PlanObjective = Service
    monkeypatch.setitem(sys.modules, "mgg_msgs", package)
    monkeypatch.setitem(sys.modules, "mgg_msgs.srv", services)

    client = Mock()
    client.wait_for_service.return_value = True
    client.call_async.side_effect = lambda request: completed(responder(request))
    bridge = Mock()
    bridge.id = "robot_1"
    bridge.navigation_frame = "robot_1/navigation_frame"
    bridge.cfg = {}
    bridge.map_pose.return_value = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
    bridge._mapping_authority = NS(current=lambda: authority())
    bridge._goal_generation = 4
    bridge._goal_lock = threading.RLock()
    bridge.node.create_client.return_value = client
    bridge.node.get_clock().now().to_msg.return_value = NS(sec=12, nanosec=34)
    bridge.node.create_timer.return_value = Mock()
    # The whole-route path is the drone's; these cases give it no flight hooks.
    bridge.robot_type = "iridia_drone"
    bridge.flight_home_goal = None
    bridge.flight_navigate_goal = None
    bridge.exploration_refusal = None

    def cancel_goal():
        with bridge._goal_lock:
            bridge._goal_generation += 1
            bridge.nav_status = "cancelled"
            return bridge._goal_generation

    def set_status(expected, status):
        with bridge._goal_lock:
            if expected != bridge._goal_generation:
                return False
            bridge.nav_status = status
            return True

    def follow_path(plan, *, expected_generation=None, pre_submit=None):
        with bridge._goal_lock:
            if (
                expected_generation is not None
                and expected_generation != bridge._goal_generation
            ):
                return None
            if pre_submit is not None and not pre_submit():
                return None
            # As the adapters: a route owned by a generation keeps it; only
            # an unowned route cancels (advances) the previous goal.
            if expected_generation is None:
                bridge._goal_generation += 1
            bridge.nav_status = "active"
            return bridge._goal_generation

    bridge.cancel_goal.side_effect = cancel_goal
    bridge.set_goal_pending_if_current.side_effect = lambda generation: set_status(
        generation, "active"
    )
    bridge.set_nav_status_if_current.side_effect = set_status
    bridge.follow_path.side_effect = follow_path
    planner = MggObjectivePlanning(
        bridge,
        {
            "component_id": "component-a",
            "objective_timeout_s": 0.1,
            "authority_replan_backoff_s": 0.0,
            "controller_replan_backoff_s": 0.0,
            **(config or {}),
        },
    )
    return bridge, planner, client


def test_one_request_carries_authority_and_submits_whole_path(monkeypatch):
    seen = []

    def respond(request):
        seen.append(request)
        return response_for(request, [pose(0, 0), pose(1, 0.5), pose(2, 1)])

    bridge, planner, client = rig(monkeypatch, respond)
    assert planner.navigate({"x": 2, "y": 1, "yaw": 0.3})
    assert len(seen) == 1
    request = seen[0]
    assert request.objective == Request.NAVIGATE
    assert request.mission_id == "mission-1"
    assert request.component_id == "component-a"
    assert request.map_epoch == 7
    assert request.mapping_graph_revision == 3
    assert request.geometry_revision == "a" * 64
    assert request.map_source_stamp.sec == 4
    assert request.goal.position.x == 2
    assert request.goal.orientation.z == pytest.approx(math.sin(0.15))
    plan = bridge.follow_path.call_args.args[0]
    assert plan.revision_ns == 12_000_000_034
    assert [(p.x, p.y, p.z) for p in plan.poses] == [
        (0, 0, 0.0),
        (1, 0.5, 0.0),
        (2, 1, 0.0),
    ]
    assert client.call_async.call_count == 1


def test_return_home_uses_authority_home_and_request_kind(monkeypatch):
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
    seen = []
    bridge, planner, _ = rig(
        monkeypatch, lambda request: (seen.append(request) or response_for(request))
    )
    planner.authority_reader = NS(current=lambda: current)
    assert planner.return_home()
    assert seen[0].objective == Request.RETURN_HOME
    assert seen[0].goal.position.x == -3.0
    assert seen[0].goal.position.y == 2.0


def test_only_a_navigate_goal_goes_through_the_flight_navigate_hook(monkeypatch):
    seen = []
    bridge, planner, client = rig(monkeypatch, lambda request: response_for(request))
    planner.authority_reader = NS(current=authority_with_home)

    def hook(goal):
        seen.append(dict(goal))
        return {**goal, "z": 1.5}

    bridge.flight_navigate_goal = hook
    assert planner.navigate({"x": 1, "y": 1, "z": 0.2})
    assert [goal["z"] for goal in seen] == [0.2]
    assert client.call_async.call_args.args[0].goal.position.z == 1.5
    assert planner.return_home()
    assert len(seen) == 1


def test_stale_identity_replans_with_latest_authority(monkeypatch):
    calls = []
    current = [authority(revision=3)]

    def respond(request):
        calls.append(request)
        if len(calls) == 1:
            current[0] = authority(revision=4)
            stale = response_for(request)
            stale.status = Response.STALE_REVISION
            return stale
        return response_for(request)

    bridge, planner, client = rig(monkeypatch, respond)
    planner.authority_reader = NS(current=lambda: current[0])
    assert planner.navigate({"x": 1, "y": 1})
    assert client.call_async.call_count == 2
    assert calls[0].mapping_graph_revision == 3
    assert calls[1].mapping_graph_revision == 4
    bridge.follow_path.assert_called_once()


def test_identity_mismatch_is_bounded_and_published(monkeypatch):
    def respond(request):
        result = response_for(request)
        result.component_id = "other-component"
        return result

    bridge, planner, client = rig(monkeypatch, respond)
    planner.authority_replan_max_attempts = 2
    assert not planner.navigate({"x": 1, "y": 1})
    assert client.call_async.call_count == 3
    assert bridge.nav_status == "failed"
    state = planner.decorate_state({"nav_status": "failed"})
    assert "stale" in state["nav_failure_reason"]
    bridge.follow_path.assert_not_called()


def test_controller_success_keeps_arrival_and_clears_reason(monkeypatch):
    bridge, planner, _ = rig(monkeypatch, lambda request: response_for(request))
    assert planner.navigate({"x": 1, "y": 1})
    bridge.nav_status = "succeeded"
    planner.tick()
    state = planner.decorate_state({"nav_status": "succeeded", "goal": None})
    assert state["nav_status"] == "succeeded"
    assert "nav_failure_reason" not in state
    assert planner.global_display_plan() is not None


def test_nonprogress_controller_failure_replans_whole_path(monkeypatch):
    calls = []

    def respond(request):
        calls.append(request)
        return response_for(request)

    bridge, planner, _ = rig(monkeypatch, respond)
    planner.controller_replan_backoff_s = 0.0
    planner.controller_replan_deadline_s = 0.5
    planner.controller_replan_max_attempts = 1
    assert planner.navigate({"x": 1, "y": 1})
    bridge._nav_failure_reason = "failed to make progress along the route"
    bridge.nav_status = "failed"
    planner.tick()
    planner._recovery_thread.join(timeout=1.0)
    assert len(calls) == 2
    assert bridge.follow_path.call_count == 2


def test_peer_yield_holds_then_replans_whole_path(monkeypatch):
    import adapters.objective_planning as objective_planning

    calls, slept = [], []

    def respond(request):
        calls.append(request)
        return response_for(request)

    bridge, planner, _ = rig(monkeypatch, respond)
    bridge.id = "robot_2"
    planner.controller_replan_deadline_s = 10.0
    monkeypatch.setattr(objective_planning.time, "sleep", slept.append)
    assert planner.navigate({"x": 1, "y": 1})
    bridge._nav_failure_reason = (
        "yielding to peer robot_3 (1.30 m ahead; stop distance 1.36 m)"
    )
    bridge.nav_status = "failed"
    planner.tick()
    planner._recovery_thread.join(timeout=1.0)
    # The lower robot id holds twice the 2 s hold before its fresh plan.
    assert slept and slept[0] == pytest.approx(4.0, abs=0.05)
    assert len(calls) == 2
    assert bridge.follow_path.call_count == 2
    assert planner._controller_attempts == 0


def test_priority_wait_replans_without_spending_the_budget(monkeypatch):
    import adapters.objective_planning as objective_planning

    calls, slept = [], []

    def respond(request):
        calls.append(request)
        return response_for(request)

    bridge, planner, _ = rig(monkeypatch, respond)
    bridge.id = "robot_2"
    planner.controller_replan_deadline_s = 10.0
    planner.controller_replan_max_attempts = 0
    monkeypatch.setattr(objective_planning.time, "sleep", slept.append)
    assert planner.navigate({"x": 1, "y": 1})
    bridge._nav_failure_reason = (
        "waiting for peer robot_3 to depart (departure priority: waiting 4.0 s "
        "more for the higher id to stand still; predicted gap 0.85 m, required "
        "0.91 m, horizon 1.30 s; now 0.85 m, pose age 0.00 s, speed 0.00 m/s)"
    )
    bridge.nav_status = "failed"
    planner.tick()
    planner._recovery_thread.join(timeout=1.0)
    # No movement attempts at all, yet the wait replans after its hold.
    assert slept and slept[0] == pytest.approx(4.0, abs=0.05)
    assert len(calls) == 2 and bridge.follow_path.call_count == 2
    assert planner._controller_attempts == 0
    assert planner._priority_waited_s == pytest.approx(4.0)


PRIORITY_WAIT = (
    "waiting for peer robot_3 to depart (departure priority: waiting 4.0 s "
    "more for the higher id to stand still; predicted gap 0.85 m, required "
    "0.91 m, horizon 1.30 s; now 0.85 m, pose age 0.00 s, speed 0.00 m/s)"
)


def test_terminal_failure_during_a_recovery_hold_forbids_its_submission(
    monkeypatch,
):
    """A priority wait holds even with no physical budget. A terminal
    physical failure during that hold must forbid the pending submission."""
    import adapters.objective_planning as objective_planning

    sleeping, release = threading.Event(), threading.Event()

    def paused_sleep(_seconds):
        sleeping.set()
        assert release.wait(timeout=5.0)

    bridge, planner, _ = rig(monkeypatch, lambda request: response_for(request))
    bridge.id = "robot_2"
    planner.controller_replan_deadline_s = 30.0
    planner.controller_replan_max_attempts = 0
    monkeypatch.setattr(objective_planning.time, "sleep", paused_sleep)
    assert planner.navigate({"x": 1, "y": 1})
    planner._priority_waited_s = 28.0
    bridge._nav_failure_reason = PRIORITY_WAIT
    bridge.nav_status = "failed"
    planner.tick()
    assert sleeping.wait(timeout=5.0), "the recovery holds"
    assert planner._priority_waited_s == pytest.approx(32.0)

    bridge._nav_failure_reason = "failed to make progress along the route"
    planner.tick()  # a physical failure with no movement budget left
    assert bridge.nav_status == "failed"
    state = planner.decorate_state({"nav_status": "failed"})
    assert "failed to make progress" in state["nav_failure_reason"]

    release.set()
    planner._recovery_thread.join(timeout=5.0)
    assert bridge.follow_path.call_count == 1, "no motion after the failure"
    assert bridge.nav_status == "failed"


def test_a_failure_while_the_recovery_plans_refuses_its_submission(monkeypatch):
    """The same guarantee under the bridge's goal lock: a terminal failure
    reported while the recovery is already planning makes the bridge refuse
    its route (pre_submit)."""
    import adapters.objective_planning as objective_planning

    bridge, planner, _ = rig(monkeypatch, lambda request: response_for(request))
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    planner.controller_replan_max_attempts = 1
    assert planner.navigate({"x": 1, "y": 1})
    generation = bridge._goal_generation
    submitted = []
    original = bridge.follow_path.side_effect

    def fail_then_submit(plan, *, expected_generation=None, pre_submit=None):
        # The objective fails between planning and submission.
        planner._fail_if_current("operator-visible failure", generation)
        result = original(
            plan, expected_generation=expected_generation, pre_submit=pre_submit
        )
        submitted.append(result)
        return result

    bridge.follow_path.side_effect = fail_then_submit
    bridge._nav_failure_reason = "failed to make progress along the route"
    bridge.nav_status = "failed"
    planner.tick()
    planner._recovery_thread.join(timeout=5.0)
    assert submitted == [None], "the bridge refused the route"
    assert bridge.nav_status == "failed" and bridge._goal_generation == generation


def _priority_waits_until_failure(monkeypatch, *, hold_s, backoff_s, cap_s, attempts):
    """Repeat priority waits on a Navigate goal; return (waits, failed)."""
    import adapters.objective_planning as objective_planning

    bridge, planner, _ = rig(monkeypatch, lambda request: response_for(request))
    bridge.id = "robot_2"
    planner.peer_yield_hold_s = hold_s
    planner.controller_replan_backoff_s = backoff_s
    planner.peer_priority_wait_max_s = cap_s
    planner.controller_replan_max_attempts = attempts
    planner.controller_replan_deadline_s = 30.0
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.navigate({"x": 1, "y": 1})
    for waits in range(1, 22):
        bridge._nav_failure_reason = PRIORITY_WAIT
        bridge.nav_status = "failed"
        planner.tick()
        if planner._recovery_thread is not None:
            planner._recovery_thread.join(timeout=5.0)
        if bridge.nav_status == "failed":
            return waits, planner
    return None, planner


def test_zero_hold_priority_waits_do_not_spend_physical_attempts(monkeypatch):
    """A wait of nothing remains a peer stop, not a physical failure."""
    waits, planner = _priority_waits_until_failure(
        monkeypatch, hold_s=0.0, backoff_s=0.0, cap_s=30.0, attempts=2
    )
    assert waits == 19, "the 19th peer stop exceeds the default total"
    assert planner._controller_attempts == 0
    assert planner._priority_waited_s == 0.0


def test_zero_hold_priority_waits_charge_their_backoff_to_the_cap(monkeypatch):
    """With no hold the 0.25 s backoff is the wait actually slept: it is
    what the cap is charged, so the cap is reached."""
    waits, planner = _priority_waits_until_failure(
        monkeypatch, hold_s=0.0, backoff_s=0.25, cap_s=0.5, attempts=0
    )
    assert waits == 21, "two exempt waits, then 19 counted peer stops"
    assert planner._controller_attempts == 0
    assert planner._priority_waited_s == pytest.approx(0.5)


def test_other_controller_failure_is_blocked_without_replan(monkeypatch):
    bridge, planner, client = rig(
        monkeypatch,
        lambda request: response_for(request),
    )
    assert planner.navigate({"x": 1, "y": 1})
    bridge._nav_failure_reason = "controller rejected malformed trajectory"
    bridge.nav_status = "failed"
    planner.tick()
    assert client.call_async.call_count == 1
    assert bridge.nav_status == "failed"
    state = planner.decorate_state({"nav_status": "failed"})
    assert state["nav_failure_reason"] == "controller rejected malformed trajectory"


def test_manual_generation_change_owns_planning(monkeypatch):
    pending = Future()
    bridge, planner, client = rig(monkeypatch, lambda request: pending)
    claim = planner.claim_objective("navigate", {"x": 1, "y": 1})
    bridge.cancel_goal()
    pending.set_result(response_for(Request()))
    assert not planner.execute_claimed(claim)
    assert client.call_async.call_count == 0
    bridge.follow_path.assert_not_called()


def test_global_display_plan_is_whole_route(monkeypatch):
    whole = [pose(0, 0), pose(1, 0), pose(2, 2)]
    bridge, planner, _ = rig(monkeypatch, lambda request: response_for(request, whole))
    assert planner.navigate({"x": 2, "y": 2})
    displayed = planner.global_display_plan()
    assert displayed is not None
    assert len(displayed.poses) == 3
    assert displayed.poses[-1].x == 2


NO_ROUTE = (
    "goal cannot be linked to the global graph; goal lattice: 1 vertices in 1 "
    "sweep(s), 1 reached from the goal, 0 bridge checks, none onto the "
    "robot's roadmap"
)


def test_goal_without_a_known_route_is_explored_toward_when_asked(monkeypatch):
    bridge, planner, _client = rig(
        monkeypatch,
        lambda request: response_for(
            request, status=Response.UNREACHABLE, reason=NO_ROUTE
        ),
    )
    bridge.goal_exploration = Mock()
    bridge.goal_exploration.begin.return_value = True
    claim = planner.claim_objective(
        "navigate", {"x": 40.0, "y": 3.0}, explore_if_unknown=True
    )
    assert claim.explore_if_unknown
    assert planner.execute_claimed(claim) is False
    requested, in_frame = bridge.goal_exploration.begin.call_args.args
    assert bridge.goal_exploration.begin.call_args.kwargs == {
        "expected_generation": claim.generation
    }
    assert requested == {"x": 40.0, "y": 3.0}
    assert (in_frame["x"], in_frame["y"]) == (40.0, 3.0)
    assert bridge.nav_status != "failed"
    assert planner._nav_failure_reason is None


UNLINKED_POSE = "current pose cannot be linked to the global graph"


@pytest.mark.parametrize("explore", [True, False])
def test_unlinked_pose_is_explored_from_only_when_asked(monkeypatch, explore):
    bridge, planner, _client = rig(
        monkeypatch,
        lambda request: response_for(
            request, status=Response.UNREACHABLE, reason=UNLINKED_POSE
        ),
    )
    bridge.goal_exploration = Mock()
    bridge.goal_exploration.begin.return_value = True
    claim = planner.claim_objective(
        "navigate", {"x": 40.0, "y": 3.0}, explore_if_unknown=explore
    )
    assert planner.execute_claimed(claim) is False
    if explore:
        requested, _in_frame = bridge.goal_exploration.begin.call_args.args
        assert requested == {"x": 40.0, "y": 3.0}
        assert bridge.nav_status != "failed"
        assert planner._nav_failure_reason is None
    else:
        bridge.goal_exploration.begin.assert_not_called()
        assert bridge.nav_status == "failed"
        assert planner._nav_failure_reason == UNLINKED_POSE


@pytest.mark.parametrize(
    "explore, reason",
    [(False, NO_ROUTE), (True, "odometry is stale")],
)
def test_other_refusals_still_fail_the_goal(monkeypatch, explore, reason):
    bridge, planner, _client = rig(
        monkeypatch,
        lambda request: response_for(
            request, status=Response.UNREACHABLE, reason=reason
        ),
    )
    bridge.goal_exploration = Mock()
    claim = planner.claim_objective(
        "navigate", {"x": 40.0, "y": 3.0}, explore_if_unknown=explore
    )
    assert planner.execute_claimed(claim) is False
    bridge.goal_exploration.begin.assert_not_called()
    assert bridge.nav_status == "failed"
    assert planner._nav_failure_reason == reason


def test_route_probe_is_not_superseded_by_exploration_goals(monkeypatch):
    bridge, planner, _client = rig(monkeypatch, response_for)
    outcome, _reason, plan = planner._call_once("navigate", {"x": 2.0, "y": 0.0}, None)
    assert outcome == "ready" and plan is not None
    bridge.follow_path.assert_not_called()


def test_a_momentarily_unavailable_map_is_waited_out(monkeypatch):
    answers = []

    def respond(request):
        answers.append(request)
        if len(answers) < 3:
            return response_for(
                request, status=Response.BLOCKED, reason="map unavailable"
            )
        return response_for(request)

    bridge, planner, _client = rig(monkeypatch, respond)
    planner.blocked_retry_s = 0.01
    assert planner.navigate({"x": 2.0, "y": 1.0})
    assert len(answers) == 3
    assert bridge.nav_status == "active"


def test_a_planner_that_stays_unavailable_fails_with_its_reason(monkeypatch):
    bridge, planner, _client = rig(
        monkeypatch,
        lambda request: response_for(
            request, status=Response.BLOCKED, reason="map unavailable"
        ),
    )
    planner.blocked_retry_s = 0.01
    assert not planner.navigate({"x": 2.0, "y": 1.0})
    assert bridge.nav_status == "failed"
    assert planner._nav_failure_reason == "map unavailable"


def test_the_waypoint_explored_toward_is_shown_as_the_goal(monkeypatch):
    bridge, planner, _client = rig(monkeypatch, response_for)
    bridge.goal_exploration = NS(display_goal={"x": 40.0, "y": 3.0})
    state = planner.decorate_state({"nav_status": "active", "goal": {"x": 1.0}})
    assert state["goal"] == {"x": 40.0, "y": 3.0}
    bridge.goal_exploration = NS(display_goal=None)
    state = planner.decorate_state({"nav_status": "active", "goal": {"x": 1.0}})
    assert state["goal"] == {"x": 1.0}


def ready_probe(planner, goal):
    outcome, _, probe = planner.probe_route(goal)
    assert outcome == "ready"
    return probe


def test_probe_is_the_exact_plan_followed_by_its_claim(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    goal = {"x": 2.0, "y": 1.0}
    probe = ready_probe(planner, goal)
    claim = planner.claim_objective("navigate", goal, probe=probe)
    assert planner.execute_claimed(claim)
    assert bridge.follow_path.call_args.args[0] is probe.plan
    assert client.call_async.call_count == 1
    # A claim executes once: the route keeps its generation, yet the claim
    # cannot replay it.
    assert not planner.execute_claimed(claim)
    assert bridge.follow_path.call_count == 1


def test_a_claim_executes_once(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    claim = planner.claim_objective("navigate", {"x": 2.0, "y": 1.0})
    assert planner.execute_claimed(claim)
    generation = bridge._goal_generation
    assert not planner.execute_claimed(claim)
    assert client.call_async.call_count == 1
    assert bridge.follow_path.call_count == 1
    assert bridge._goal_generation == generation


def test_concurrent_executions_of_one_claim_send_one_route(monkeypatch):
    entered, release = threading.Event(), threading.Event()

    def respond(request):
        entered.set()
        assert release.wait(timeout=5.0)
        return response_for(request)

    bridge, planner, client = rig(monkeypatch, respond)
    planner.timeout_s = 5.0
    claim = planner.claim_objective("navigate", {"x": 2.0, "y": 1.0})
    results = []
    first = threading.Thread(
        target=lambda: results.append(planner.execute_claimed(claim))
    )
    first.start()
    assert entered.wait(timeout=5.0), "the first execution is planning"
    assert not planner.execute_claimed(claim)
    release.set()
    first.join(timeout=5.0)
    assert results == [True]
    assert client.call_async.call_count == 1
    assert bridge.follow_path.call_count == 1


@pytest.mark.parametrize("objective", ["navigate", "return_home"])
def test_probe_cannot_be_used_for_a_different_goal_or_objective(monkeypatch, objective):
    bridge, planner, client = rig(monkeypatch, response_for)
    probe = ready_probe(planner, {"x": 2.0, "y": 1.0})
    claim = planner.claim_objective(objective, {"x": 8.0, "y": 1.0}, probe=probe)
    assert planner.execute_claimed(claim)
    assert client.call_async.call_count == 2
    followed = bridge.follow_path.call_args.args[0]
    assert followed is not probe.plan
    assert followed.poses[-1].x == 8.0


def test_probe_map_identity_is_rechecked_after_claim_before_execution(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    current = authority()
    planner.authority_reader = NS(current=lambda: current)
    goal = {"x": 2.0, "y": 1.0}
    probe = ready_probe(planner, goal)
    claim = planner.claim_objective("navigate", goal, probe=probe)
    current["mapping_graph_revision"] += 1
    assert planner.execute_claimed(claim)
    assert client.call_async.call_count == 2
    assert bridge.follow_path.call_args.args[0] is not probe.plan


def test_probe_is_not_carried_to_a_new_claim_generation(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    goal = {"x": 2.0, "y": 1.0}
    probe = ready_probe(planner, goal)
    old_claim = planner.claim_objective("navigate", goal, probe=probe)
    new_claim = planner.claim_objective("navigate", goal)
    assert not planner.execute_claimed(old_claim)
    assert planner.execute_claimed(new_claim)
    assert client.call_async.call_count == 2
    assert bridge.follow_path.call_args.args[0] is not probe.plan


def test_probe_without_map_authority_is_not_reused(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    planner.authority_reader = NS(current=lambda: None)
    goal = {"x": 2.0, "y": 1.0}
    probe = ready_probe(planner, goal)
    claim = planner.claim_objective("navigate", goal, probe=probe)
    assert planner.execute_claimed(claim)
    assert client.call_async.call_count == 2
    assert bridge.follow_path.call_args.args[0] is not probe.plan


def test_probe_invalid_at_claim_is_discarded_even_if_identity_returns(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    current = authority()
    planner.authority_reader = NS(current=lambda: current)
    goal = {"x": 2.0, "y": 1.0}
    probe = ready_probe(planner, goal)
    current["mapping_graph_revision"] = 4
    claim = planner.claim_objective("navigate", goal, probe=probe)
    current["mapping_graph_revision"] = 3
    assert planner.execute_claimed(claim)
    assert client.call_async.call_count == 2
    assert bridge.follow_path.call_args.args[0] is not probe.plan


def test_probe_reuses_resolved_altitude_if_robot_moves_before_claim(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    requested = {"x": 2.0, "y": 1.0}
    bridge.map_pose.return_value["z"] = 0.4
    outcome, _, probe = planner.probe_route(requested)
    assert outcome == "ready"
    bridge.map_pose.return_value["z"] = 0.8
    claim = planner.claim_objective("navigate", requested, probe=probe)
    assert planner.execute_claimed(claim)
    assert client.call_async.call_count == 1
    assert client.call_async.call_args.args[0].goal.position.z == 0.4
    assert planner._objective_goal["z"] == 0.4
    assert bridge.follow_path.call_args.args[0] is probe.plan


def test_probe_handles_authority_returning_during_alternate_frame_resolution(
    monkeypatch,
):
    bridge, planner, client = rig(monkeypatch, response_for)
    planner.frame = "robot_1/planning_frame"
    # The captured planning authority is unavailable, but the navigation
    # authority returns before the altitude conversion's second read.
    readings = iter([None, authority()])
    planner.authority_reader = NS(current=lambda: next(readings))
    outcome, reason, probe = planner.probe_route({"x": 2.0, "y": 1.0})
    assert outcome == "failed"
    assert reason and probe is None
    client.call_async.assert_not_called()
    bridge.follow_path.assert_not_called()


def test_probe_handles_type_error_in_alternate_frame_altitude_conversion(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    planner.frame = "robot_1/planning_frame"
    current = authority()
    current["planning_frame"] = planner.frame
    current["T_component_planning"] = deepcopy(current["T_component_navigation"])
    planner.authority_reader = NS(current=lambda: current)
    bridge.map_pose.return_value["x"] = None
    outcome, reason, probe = planner.probe_route({"x": 2.0, "y": 1.0})
    assert outcome == "failed"
    assert reason and probe is None
    client.call_async.assert_not_called()
    bridge.follow_path.assert_not_called()


def test_probe_rejects_unresolvable_requested_goal_without_mgg_call(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    requested = {
        "x": 2.0,
        "y": 1.0,
        "component_goal": {"x": math.nan, "y": 1.0, "z": 0.0, "yaw": 0.0},
    }
    outcome, reason, probe = planner.probe_route(requested)
    assert outcome == "failed"
    assert reason and probe is None
    client.call_async.assert_not_called()
    bridge.follow_path.assert_not_called()


def test_the_route_home_is_probed_without_driving(monkeypatch):
    seen = []

    def respond(request):
        seen.append(request)
        return response_for(request, [pose(0, 0), pose(1.5, 0), pose(3.0, 0)])

    bridge, planner, _client = rig(monkeypatch, respond)
    planner.home = {"x": 3.0, "y": 0.0}
    outcome, reason, plan = planner.probe_home_route()
    assert outcome == "ready" and reason == ""
    assert seen[0].objective == Request.RETURN_HOME
    assert [(p.x, p.y) for p in plan.poses][-1] == (3.0, 0.0)
    bridge.follow_path.assert_not_called()


def test_no_home_means_no_probe(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    planner.home = None
    outcome, _reason, plan = planner.probe_home_route()
    assert outcome == "failed" and plan is None
    client.call_async.assert_not_called()


def drone_home(goal):
    """A drone's home goal: its pad, at take-off height (Task 15 fix round 3)."""
    return {**goal, "z": 1.32}


def home_authority():
    current = authority()
    current["home"] = {
        "keyframe_id": "home",
        "T_navigation_home": [
            [1.0, 0.0, 0.0, -3.0],
            [0.0, 1.0, 0.0, 2.0],
            [0.0, 0.0, 1.0, 0.06],
            [0.0, 0.0, 0.0, 1.0],
        ],
    }
    return current


def test_a_drone_flies_home_to_its_pad_at_take_off_height(monkeypatch):
    seen = []
    bridge, planner, _ = rig(
        monkeypatch, lambda request: (seen.append(request) or response_for(request))
    )
    bridge.flight_home_goal = drone_home
    current = home_authority()
    planner.authority_reader = NS(current=lambda: current)
    assert planner.return_home()
    goal = seen[0].goal.position
    assert (goal.x, goal.y, goal.z) == (-3.0, 2.0, 1.32)


def test_a_drones_home_route_is_probed_at_take_off_height(monkeypatch):
    seen = []
    bridge, planner, _ = rig(
        monkeypatch, lambda request: (seen.append(request) or response_for(request))
    )
    bridge.flight_home_goal = drone_home
    current = home_authority()
    planner.authority_reader = NS(current=lambda: current)
    outcome, _reason, _plan = planner.probe_home_route()
    assert outcome == "ready"
    goal = seen[0].goal.position
    assert (goal.x, goal.y, goal.z) == (-3.0, 2.0, 1.32)
    # Without an authority home, the configured home is lifted as well.
    planner.authority_reader = NS(current=lambda: authority())
    planner.home = {"x": 3.0, "y": 0.0}
    planner.probe_home_route()
    assert (seen[1].goal.position.x, seen[1].goal.position.z) == (3.0, 1.32)


def test_a_drones_home_stays_lifted_when_the_authority_goes_stale(monkeypatch):
    calls = []
    current = [home_authority()]

    def respond(request):
        calls.append(request)
        if len(calls) == 1:
            current[0] = {**home_authority(), "mapping_graph_revision": 4}
            stale = response_for(request)
            stale.status = Response.STALE_REVISION
            return stale
        return response_for(request)

    bridge, planner, _ = rig(monkeypatch, respond)
    bridge.flight_home_goal = drone_home
    planner.authority_reader = NS(current=lambda: current[0])
    assert planner.return_home()
    assert [c.mapping_graph_revision for c in calls] == [3, 4]
    assert [c.goal.position.z for c in calls] == [1.32, 1.32]


# PlanObjective.Response.DEPARTURE_FIRST. The fake Response above lacks the
# constant, as the installed mgg_msgs does until its pin moves.
DEPARTURE_FIRST = 5
REFUGE_REASON = "reverse to refuge first: 1.8 m; then request the objective again"
# Both keep the robot's heading (yaw 0): MGG's stored reverse exit backs out,
# an ordinary departure may drive forward.
REFUGE_LEG = [pose(0, 0), pose(-1.0, 0), pose(-1.8, 0)]
FORWARD_LEG = [pose(0, 0), pose(0.8, 0), pose(1.5, 0)]


def departure_for(request, path=None):
    """MGG's departure leg from the robot to a refuge, not to the goal."""
    return response_for(
        request, path or REFUGE_LEG, status=DEPARTURE_FIRST, reason=REFUGE_REASON
    )


def authority_with_home():
    current = authority()
    current["home"] = {
        "keyframe_id": "home",
        "T_navigation_home": [
            [1.0, 0.0, 0.0, -3.0],
            [0.0, 1.0, 0.0, 2.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
    }
    return current


def join_recovery(planner):
    worker = planner._recovery_thread
    if worker is not None:
        worker.join(timeout=5.0)
        assert not worker.is_alive()


@pytest.mark.parametrize("leg", [REFUGE_LEG, FORWARD_LEG], ids=["reverse", "forward"])
def test_return_home_departs_to_the_refuge_then_follows_the_route_home(
    monkeypatch, leg
):
    import adapters.objective_planning as objective_planning

    answers, slept = [], []
    refuge = leg[-1].position

    def respond(request):
        answers.append(request)
        if len(answers) == 1:
            return departure_for(request, leg)
        x, y = request.goal.position.x, request.goal.position.y
        return response_for(request, [pose(refuge.x, refuge.y), pose(x, y)])

    bridge, planner, _client = rig(monkeypatch, respond)
    planner.authority_reader = NS(current=authority_with_home)
    planner.controller_replan_backoff_s = 5.0
    monkeypatch.setattr(objective_planning.time, "sleep", slept.append)
    assert planner.return_home()
    sent = bridge.follow_path.call_args.args[0]
    assert [(p.x, p.y) for p in sent.poses] == [
        (p.position.x, p.position.y) for p in leg
    ]
    bridge.node.get_logger.return_value.info.assert_any_call(
        f"[robot_1] objective: departing to refuge first ({REFUGE_REASON})"
    )
    assert planner.global_display_plan() is sent

    # The leg's arrival is not the objective's: it requests the route at once.
    bridge.nav_status = "succeeded"
    state = planner.decorate_state({"nav_status": "succeeded"})
    assert state["nav_status"] == "active"
    bridge.map_pose.return_value = {"x": refuge.x, "y": 0.0, "z": 0.0, "yaw": 0.0}
    planner.tick()
    join_recovery(planner)
    assert len(answers) == 2
    assert answers[1].objective == Request.RETURN_HOME
    assert (answers[1].goal.position.x, answers[1].goal.position.y) == (-3.0, 2.0)
    route = bridge.follow_path.call_args.args[0]
    assert (route.poses[-1].x, route.poses[-1].y) == (-3.0, 2.0)
    assert not any(seconds >= 5.0 for seconds in slept), "no backoff first"
    assert planner._controller_attempts == 0, "the leg is not a failed attempt"
    assert planner.decorate_state({"nav_status": "active"})["nav_status"] == "active"

    bridge.nav_status = "succeeded"
    planner.tick()
    state = planner.decorate_state({"nav_status": "succeeded"})
    assert state["nav_status"] == "succeeded"
    assert "nav_failure_reason" not in state
    assert planner._recovery_thread is None
    assert bridge.follow_path.call_count == 2 and len(answers) == 2


@pytest.mark.parametrize(
    "failure, recovered",
    [
        ("failed to make progress along the route", True),
        ("controller rejected malformed trajectory", False),
    ],
)
def test_a_failed_departure_leg_takes_the_normal_controller_recovery(
    monkeypatch, failure, recovered
):
    answers = []

    def respond(request):
        answers.append(request)
        if len(answers) == 1:
            return departure_for(request)
        return response_for(request)

    bridge, planner, _client = rig(monkeypatch, respond)
    planner.authority_reader = NS(current=authority_with_home)
    planner.controller_replan_deadline_s = 1.0
    assert planner.return_home()
    bridge._nav_failure_reason = failure
    bridge.nav_status = "failed"
    planner.tick()
    join_recovery(planner)
    if recovered:
        assert len(answers) == 2
        assert bridge.follow_path.call_count == 2
        assert planner._controller_attempts == 1
        assert bridge.nav_status == "active"
    else:
        assert len(answers) == 1
        assert bridge.follow_path.call_count == 1
        assert planner._nav_failure_reason == failure


def test_a_third_departure_leg_fails_the_objective(monkeypatch):
    bridge, planner, client = rig(monkeypatch, departure_for)
    planner.authority_reader = NS(current=authority_with_home)
    assert planner.return_home()
    for _leg in range(2):
        bridge.nav_status = "succeeded"
        planner.tick()
        join_recovery(planner)
    assert client.call_async.call_count == 3
    assert bridge.follow_path.call_count == 2, "two legs, never a third"
    assert bridge.nav_status == "failed"
    state = planner.decorate_state({"nav_status": "failed"})
    assert state["nav_failure_reason"].startswith(
        "MGG asked for a third departure leg; at most 2 per objective"
    )
    assert REFUGE_REASON in state["nav_failure_reason"]


def test_a_departure_leg_with_a_mismatched_identity_is_stale(monkeypatch):
    def respond(request):
        result = departure_for(request)
        result.component_id = "other-component"
        return result

    bridge, planner, client = rig(monkeypatch, respond)
    planner.authority_replan_max_attempts = 2
    assert not planner.navigate({"x": 1, "y": 1})
    assert client.call_async.call_count == 3
    assert bridge.nav_status == "failed"
    state = planner.decorate_state({"nav_status": "failed"})
    assert "stale" in state["nav_failure_reason"]
    bridge.follow_path.assert_not_called()


def test_an_unknown_objective_status_is_still_a_failure(monkeypatch):
    bridge, planner, _client = rig(
        monkeypatch,
        lambda request: response_for(request, status=9, reason="new MGG status"),
    )
    assert not planner.navigate({"x": 1, "y": 1})
    assert bridge.nav_status == "failed"
    assert planner._nav_failure_reason == "new MGG status"
    bridge.follow_path.assert_not_called()


@pytest.mark.parametrize("start_x, accepted", [(0.3, True), (0.5, False)])
def test_a_departure_leg_must_start_at_the_robot(monkeypatch, start_x, accepted):
    leg = [pose(start_x, 0), pose(-1.8, 0)]
    bridge, planner, _client = rig(
        monkeypatch, lambda request: departure_for(request, leg)
    )
    assert planner.navigate({"x": 4, "y": 1}) is accepted
    if accepted:
        assert bridge.follow_path.call_args.args[0].poses[-1].x == -1.8
    else:
        bridge.follow_path.assert_not_called()
        assert bridge.nav_status == "failed"
        assert planner._nav_failure_reason == (
            "MGG departure leg starts 0.50 m from the robot"
        )


def test_a_departure_leg_is_refused_without_a_current_pose(monkeypatch):
    bridge, planner, _client = rig(monkeypatch, departure_for)
    bridge.map_pose.return_value = None
    assert not planner.navigate({"x": 4, "y": 1, "z": 0.0})
    bridge.follow_path.assert_not_called()
    assert planner._nav_failure_reason == (
        "no current pose to validate the MGG departure leg"
    )


def test_the_typed_departure_constant_is_used_once_installed(monkeypatch):
    monkeypatch.setattr(Response, "DEPARTURE_FIRST", DEPARTURE_FIRST, raising=False)
    bridge, planner, _client = rig(monkeypatch, departure_for)
    assert planner.navigate({"x": 4, "y": 1})
    assert bridge.follow_path.call_args.args[0].poses[-1].x == -1.8


def test_a_leg_success_captured_before_the_handoff_is_not_completion(monkeypatch):
    """Review r0 P1: telemetry captures the leg's success, then the route
    home is submitted at the same generation (as the adapters do) before the
    capture is decorated. That capture must not publish completion."""
    answers = []

    def respond(request):
        answers.append(request)
        if len(answers) == 1:
            return departure_for(request)
        return response_for(request, [pose(-1.8, 0), pose(-3.0, 2.0)])

    bridge, planner, _client = rig(monkeypatch, respond)
    planner.authority_reader = NS(current=authority_with_home)
    assert planner.return_home()
    generation = bridge._goal_generation
    bridge.nav_status = "succeeded"
    captured = {"nav_status": "succeeded"}  # bridge.state() at the leg's end
    planner.tick()
    join_recovery(planner)
    assert bridge.follow_path.call_count == 2
    assert bridge._goal_generation == generation, "the route keeps the generation"
    assert planner.decorate_state(captured)["nav_status"] == "active"

    # The route's own success is completion, once the planner has seen it.
    bridge.nav_status = "succeeded"
    assert planner.decorate_state(captured)["nav_status"] == "active"
    planner.tick()
    assert planner.decorate_state(captured)["nav_status"] == "succeeded"


def test_a_route_the_controller_never_accepts_after_a_leg_ends_the_objective(
    monkeypatch,
):
    """Review r0 P1: the leg arrives, MGG plans the route, but the FollowPath
    server stays unavailable (follow_path returns False and leaves the leg's
    success in place). Recovery is bounded and ends the objective."""
    bridge, planner, client = rig(
        monkeypatch,
        lambda request: (
            departure_for(request)
            if client.call_async.call_count == 1
            else response_for(request)
        ),
    )
    planner.authority_reader = NS(current=authority_with_home)
    planner.controller_replan_max_attempts = 2
    assert planner.return_home()
    bridge.follow_path.side_effect = lambda plan, **_kwargs: False
    bridge.nav_status = "succeeded"
    for _tick in range(10):
        planner.tick()
        join_recovery(planner)
    # The leg's re-request, then the two counted replacements; then no more.
    assert client.call_async.call_count == 4
    assert bridge.follow_path.call_count == 4
    assert bridge.nav_status == "failed"
    assert planner._nav_failure_reason == "controller recovery exhausted"
    state = planner.decorate_state({"nav_status": "failed"})
    assert state["nav_status"] == "failed"


def test_a_superseded_departure_leaves_the_next_objective_both_legs(monkeypatch):
    """Review r0 P1: objective A's departure answer is being validated when
    B replaces A. A's leg must not count against B's two."""
    paused, release = threading.Event(), threading.Event()
    poses = []

    def map_pose():
        poses.append(True)
        if len(poses) == 1:  # A validates its leg's start
            paused.set()
            assert release.wait(timeout=5.0)
        return {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}

    bridge, planner, _client = rig(monkeypatch, departure_for)
    planner.authority_reader = NS(current=authority_with_home)
    bridge.map_pose.side_effect = map_pose
    submitted = []
    original = bridge.follow_path.side_effect

    def follow_path(plan, **kwargs):
        result = original(plan, **kwargs)
        submitted.append(result)
        return result

    bridge.follow_path.side_effect = follow_path
    claim_a = planner.claim_objective("navigate", {"x": 4.0, "y": 1.0, "z": 0.0})
    results = []
    worker = threading.Thread(
        target=lambda: results.append(planner.execute_claimed(claim_a))
    )
    worker.start()
    assert paused.wait(timeout=5.0), "A is validating its departure leg"
    claim_b = planner.claim_objective("return_home")
    release.set()
    worker.join(timeout=5.0)
    assert results == [False]
    assert [result for result in submitted if result is not None] == []

    assert planner.execute_claimed(claim_b)
    for _leg in range(2):
        bridge.nav_status = "succeeded"
        planner.tick()
        join_recovery(planner)
    assert len([result for result in submitted if result is not None]) == 2
    assert bridge.nav_status == "failed"
    assert planner._nav_failure_reason.startswith("MGG asked for a third departure leg")


def test_recovery_exhaustion_does_not_deadlock_a_replacement_dispatch(monkeypatch):
    """Review r1 P1: the recovery gives up (a route refused after a leg, no
    attempts left) while an operator's replacement objective is dispatched.
    Dispatch holds the bridge goal lock and then claims (the planner lock);
    the recovery must not hold the planner lock while it reports failure
    (the goal lock). Both finish, and the old generation stays silent."""
    exhausting, dispatching = threading.Event(), threading.Event()
    bridge, planner, client = rig(
        monkeypatch,
        lambda request: (
            departure_for(request)
            if client.call_async.call_count == 1
            else response_for(request)
        ),
    )
    planner.authority_reader = NS(current=authority_with_home)
    planner.controller_replan_max_attempts = 0
    assert planner.return_home()
    old_generation = bridge._goal_generation
    original = bridge.follow_path.side_effect
    submitted = []

    def refused(plan, **kwargs):
        submitted.append(kwargs.get("expected_generation"))
        return False  # FollowPath server unavailable

    def stop_tilt_retreat(generations, _reason):
        # _fail_if_current's first step, on the exhausted recovery.
        if old_generation in generations and not exhausting.is_set():
            exhausting.set()
            assert dispatching.wait(timeout=5.0)

    bridge.follow_path.side_effect = refused
    bridge.stop_tilt_retreat.side_effect = stop_tilt_retreat
    bridge.nav_status = "succeeded"  # the leg arrived
    planner.tick()
    recovery = planner._recovery_thread
    assert recovery is not None
    claims = []

    def dispatch():  # adapters/session.py plan_objective
        assert exhausting.wait(timeout=5.0)
        with bridge._goal_lock:
            dispatching.set()
            claims.append(planner.claim_objective("navigate", {"x": 2.0, "y": 1.0}))

    operator = threading.Thread(target=dispatch, daemon=True)
    operator.start()
    operator.join(timeout=5.0)
    recovery.join(timeout=5.0)
    assert not operator.is_alive() and not recovery.is_alive(), "deadlock"

    claim = claims[0]
    assert claim.generation == old_generation + 1
    assert submitted == [old_generation], "no submission after giving up"
    assert bridge.nav_status == "active", "the replacement is not relabelled"
    assert planner._nav_failure_reason is None
    bridge.follow_path.side_effect = original
    assert planner.execute_claimed(claim)
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        claim.generation
    )
    assert planner.decorate_state({"nav_status": "active"})["nav_status"] == "active"


class PausingLock:
    """The planner lock, pausing once in the armed thread before it takes
    the lock: after a generation check, before the cleanup it guards."""

    def __init__(self, timeout_s):
        self.lock = threading.RLock()
        self.timeout_s = timeout_s
        self.armed = None  # the thread whose next acquisition pauses
        self.checked, self.replaced = threading.Event(), threading.Event()

    def __enter__(self):
        if self.armed is threading.current_thread():
            self.armed = None
            self.checked.set()
            # Returns at once when the replacement could claim meanwhile;
            # waits out the timeout when the goal lock keeps it out.
            self.replaced.wait(timeout=self.timeout_s)
        self.lock.acquire()
        return self

    def __exit__(self, *_exc):
        self.lock.release()


def test_a_failure_being_reported_cannot_erase_a_replacement_claim(monkeypatch):
    """Review r2 P1: objective A's failure passed its generation check; an
    operator's replacement B is dispatched before A clears the planner's
    state. A must not clear or overwrite B's claim."""
    bridge, planner, _client = rig(monkeypatch, response_for)
    assert planner.navigate({"x": 1.0, "y": 1.0})
    old_generation = bridge._goal_generation
    lock = PausingLock(timeout_s=0.5)
    planner._lock = lock
    set_status = bridge.set_nav_status_if_current.side_effect

    def checked_status(generation, status):
        failed = set_status(generation, status)
        if failed and generation == old_generation:
            lock.armed = threading.current_thread()
        return failed

    bridge.set_nav_status_if_current.side_effect = checked_status
    bridge._nav_failure_reason = "controller rejected malformed trajectory"
    bridge.nav_status = "failed"
    failing = threading.Thread(target=planner.tick, daemon=True)
    failing.start()
    assert lock.checked.wait(timeout=5.0), "A passed its status check"
    claims = []

    def dispatch():  # adapters/session.py plan_objective
        with bridge._goal_lock:
            claims.append(planner.claim_objective("navigate", {"x": 2.0, "y": 1.0}))
        lock.replaced.set()

    operator = threading.Thread(target=dispatch, daemon=True)
    operator.start()
    operator.join(timeout=5.0)
    failing.join(timeout=5.0)
    assert not operator.is_alive() and not failing.is_alive()

    claim = claims[0]
    assert claim.generation == old_generation + 1
    assert planner.execute_claimed(claim), "B's claim survived A's cleanup"
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        claim.generation
    )
    assert planner._active_route[0] == claim.generation
    assert bridge.nav_status == "active"
    state = planner.decorate_state({"nav_status": "active"})
    assert state["nav_status"] == "active" and "nav_failure_reason" not in state


def test_a_route_being_recorded_cannot_erase_a_replacement_claim(monkeypatch):
    """Review r0 M1: claim A's route was accepted and A passed its ownership
    check; claim B (a battery return) is made before A records the route. A
    must neither consume B's claim nor record its superseded route."""
    bridge, planner, _client = rig(monkeypatch, response_for)
    lock = PausingLock(timeout_s=5.0)
    planner._lock = lock
    follow_path = bridge.follow_path.side_effect

    def accepted_then_pause(plan, **kwargs):
        accepted = follow_path(plan, **kwargs)
        lock.armed = threading.current_thread()
        return accepted

    bridge.follow_path.side_effect = accepted_then_pause
    claim_a = planner.claim_objective("navigate", {"x": 1.0, "y": 1.0})
    results = []
    first = threading.Thread(
        target=lambda: results.append(planner.execute_claimed(claim_a)), daemon=True
    )
    first.start()
    assert lock.checked.wait(timeout=5.0), "A passed its ownership check"
    bridge.follow_path.side_effect = follow_path
    claim_b = planner.claim_objective("navigate", {"x": 2.0, "y": 1.0})
    lock.replaced.set()
    first.join(timeout=5.0)
    assert not first.is_alive()

    assert results == [False], "A's route was superseded before it was recorded"
    assert planner._active_route is None
    assert planner._objective_goal == {"x": 2.0, "y": 1.0}
    assert planner.execute_claimed(claim_b), "B's claim survived A's cleanup"
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        claim_b.generation
    )
    assert planner._active_route[0] == claim_b.generation


def test_an_exploration_handoff_cannot_erase_a_replacement_claim(monkeypatch):
    """Review r0 M1: claim A, refused for an explorable reason, passed its
    ownership check in _explore_instead; claim B is made before A clears the
    planner's claim. A must not clear B's."""
    import adapters.goal_exploration as goal_exploration

    bridge, planner, client = rig(
        monkeypatch,
        lambda request: (
            response_for(request, status=Response.UNREACHABLE, reason=NO_ROUTE)
            if client.call_async.call_count == 1
            else response_for(request)
        ),
    )
    bridge.goal_exploration = Mock()
    bridge.goal_exploration.begin.return_value = True
    lock = PausingLock(timeout_s=5.0)
    planner._lock = lock
    explorable = goal_exploration.is_explorable_refusal

    def explorable_then_pause(reason):
        lock.armed = threading.current_thread()
        return explorable(reason)

    monkeypatch.setattr(
        goal_exploration, "is_explorable_refusal", explorable_then_pause
    )
    claim_a = planner.claim_objective(
        "navigate", {"x": 40.0, "y": 3.0}, explore_if_unknown=True
    )
    first = threading.Thread(
        target=planner.execute_claimed, args=(claim_a,), daemon=True
    )
    first.start()
    assert lock.checked.wait(timeout=5.0), "A passed its ownership check"
    claim_b = planner.claim_objective("navigate", {"x": 2.0, "y": 1.0})
    lock.replaced.set()
    first.join(timeout=5.0)
    assert not first.is_alive()

    assert planner._initial_claim_generation == claim_b.generation
    assert planner._planning_generation == claim_b.generation
    bridge.goal_exploration.begin.assert_not_called()  # A was superseded
    assert planner.execute_claimed(claim_b), "B's claim survived A's handoff"
    assert bridge.follow_path.call_args.kwargs["expected_generation"] == (
        claim_b.generation
    )
    assert planner._active_route[0] == claim_b.generation


PEER_YIELD = "yielding to peer robot_3 (1.30 m ahead; stop distance 1.36 m)"
PHYSICAL_105 = "controller failed (105): failed to make progress along the route"


def fail_route(bridge, planner, reason):
    bridge._nav_failure_reason = reason
    bridge.nav_status = "failed"
    planner.tick()
    join_recovery(planner)


def test_return_home_three_peer_yields_reach_home_without_physical_attempts(
    monkeypatch,
):
    import adapters.objective_planning as objective_planning

    bridge, planner, client = rig(monkeypatch, response_for)
    planner.authority_reader = NS(current=authority_with_home)
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.return_home()
    for stop in range(1, 4):
        fail_route(bridge, planner, PEER_YIELD)
        assert bridge.nav_status == "active"
        assert planner._controller_attempts == 0
        assert planner.recovery_remaining(bridge._goal_generation) is True
        assert client.call_async.call_count == stop + 1
        route = planner.global_display_plan()
        assert (route.poses[-1].x, route.poses[-1].y) == (-3.0, 2.0)
    bridge.nav_status = "succeeded"
    planner.tick()
    assert planner._completed_route is planner._active_route[1]
    assert (
        planner.decorate_state({"nav_status": "succeeded"})["nav_status"] == "succeeded"
    )


def test_objective_105_then_two_yields_spends_only_one_physical_attempt(monkeypatch):
    import adapters.objective_planning as objective_planning

    bridge, planner, _ = rig(monkeypatch, response_for)
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.navigate({"x": 1, "y": 1})
    for reason in [PHYSICAL_105, PEER_YIELD, PEER_YIELD]:
        fail_route(bridge, planner, reason)
        assert bridge.nav_status == "active"
        assert planner._controller_attempts == 1
    assert planner.recovery_remaining(bridge._goal_generation) is True


def test_peer_stale_retries_stay_uncounted_then_physical_recovery_counts(monkeypatch):
    import adapters.objective_planning as objective_planning

    def respond(request):
        return response_for(
            request,
            status=(
                Response.STALE_REVISION
                if client.call_async.call_count in (2, 3, 4)
                else Response.SUCCEEDED
            ),
        )

    bridge, planner, client = rig(monkeypatch, respond)
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.navigate({"x": 1, "y": 1})
    fail_route(bridge, planner, PEER_YIELD)
    assert bridge.nav_status == "active"
    assert client.call_async.call_count == 5
    assert planner._controller_attempts == 0
    fail_route(bridge, planner, PHYSICAL_105)
    assert bridge.nav_status == "active"
    assert planner._controller_attempts == 1
    assert planner._controller_uncounted is False


def test_physical_only_objective_still_exhausts_at_configured_attempts(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    assert planner.navigate({"x": 1, "y": 1})
    for attempt in (1, 2):
        fail_route(bridge, planner, PHYSICAL_105)
        assert bridge.nav_status == "active"
        assert planner._controller_attempts == attempt
    assert planner.recovery_remaining(bridge._goal_generation) is False
    fail_route(bridge, planner, PHYSICAL_105)
    assert bridge.nav_status == "failed"
    assert (
        planner.decorate_state({"nav_status": "failed"})["nav_failure_reason"]
        == PHYSICAL_105
    )
    assert client.call_async.call_count == 3


@pytest.mark.parametrize("objective", ["navigate", "return_home"])
def test_nineteenth_peer_stop_fails_the_objective_with_peer_reason(
    monkeypatch, objective
):
    import adapters.objective_planning as objective_planning

    bridge, planner, client = rig(monkeypatch, response_for)
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.plan(objective, {"x": 1, "y": 1})
    for _ in range(18):
        fail_route(bridge, planner, PEER_YIELD)
        assert bridge.nav_status == "active"
    fail_route(bridge, planner, PEER_YIELD)
    assert bridge.nav_status == "failed"
    assert planner.decorate_state({"nav_status": "failed"})["nav_failure_reason"] == (
        f"objective blocked after 19 peer stops: {PEER_YIELD}"
    )
    assert planner._controller_attempts == 0
    assert client.call_async.call_count == 19
    assert planner.global_display_plan() is None


@pytest.mark.parametrize(
    "configured, allowed",
    [(0, 0), (-1, 0), (1, 1), (2, 2), (1001, 1000), ("invalid", 18)],
)
def test_objective_peer_stop_budget_uses_configured_bounds(
    monkeypatch, configured, allowed
):
    import adapters.objective_planning as objective_planning

    bridge, planner, client = rig(
        monkeypatch, response_for, {"peer_yield_max_total": configured}
    )
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.navigate({"x": 1, "y": 1})
    for _ in range(allowed):
        fail_route(bridge, planner, PEER_YIELD)
        assert bridge.nav_status == "active"
    fail_route(bridge, planner, PEER_YIELD)
    assert bridge.nav_status == "failed"
    assert (
        planner._nav_failure_reason
        == f"objective blocked after {allowed + 1} peer stops: {PEER_YIELD}"
    )
    assert client.call_async.call_count == allowed + 1


def test_new_objective_claim_resets_the_peer_stop_budget(monkeypatch):
    import adapters.objective_planning as objective_planning

    bridge, planner, _ = rig(monkeypatch, response_for, {"peer_yield_max_total": 1})
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.navigate({"x": 1, "y": 1})
    fail_route(bridge, planner, PEER_YIELD)
    fail_route(bridge, planner, PEER_YIELD)
    assert bridge.nav_status == "failed"
    claim = planner.claim_objective("return_home", {"x": 0, "y": 0})
    assert planner._peer_stops == 0
    assert planner.execute_claimed(claim)
    fail_route(bridge, planner, PEER_YIELD)
    assert bridge.nav_status == "active"
    fail_route(bridge, planner, PEER_YIELD)
    assert (
        planner._nav_failure_reason
        == f"objective blocked after 2 peer stops: {PEER_YIELD}"
    )


def test_departure_leg_success_does_not_reset_objective_peer_stops(monkeypatch):
    import adapters.objective_planning as objective_planning

    def respond(request):
        if client.call_async.call_count == 2:
            return departure_for(request)
        return response_for(request)

    bridge, planner, client = rig(monkeypatch, respond, {"peer_yield_max_total": 1})
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.return_home({"x": 1, "y": 1})
    fail_route(bridge, planner, PEER_YIELD)
    assert planner._departure_route is not None
    bridge.nav_status = "succeeded"
    planner.tick()
    join_recovery(planner)
    assert bridge.nav_status == "active"
    fail_route(bridge, planner, PEER_YIELD)
    assert bridge.nav_status == "failed"
    assert (
        planner._nav_failure_reason
        == f"objective blocked after 2 peer stops: {PEER_YIELD}"
    )
    assert client.call_async.call_count == 3
    assert planner._controller_attempts == 0


@pytest.mark.parametrize("reason", [PEER_YIELD, PRIORITY_WAIT])
def test_repeated_ticks_during_one_peer_hold_charge_only_one_stop(monkeypatch, reason):
    import adapters.objective_planning as objective_planning

    sleeping, release = threading.Event(), threading.Event()

    def paused_sleep(_seconds):
        sleeping.set()
        assert release.wait(timeout=5.0)

    bridge, planner, _ = rig(monkeypatch, response_for, {"peer_yield_max_total": 1})
    planner.peer_priority_wait_max_s = 0.0
    monkeypatch.setattr(objective_planning.time, "sleep", paused_sleep)
    assert planner.navigate({"x": 1, "y": 1})
    bridge._nav_failure_reason = reason
    bridge.nav_status = "failed"
    planner.tick()
    assert sleeping.wait(timeout=5.0)
    try:
        for _ in range(25):
            planner.tick()
        assert planner._nav_failure_reason is None
        assert planner._peer_stops == 1
    finally:
        release.set()
        join_recovery(planner)
    assert bridge.nav_status == "active"
    fail_route(bridge, planner, reason)
    assert (
        planner._nav_failure_reason == f"objective blocked after 2 peer stops: {reason}"
    )


def test_within_cap_priority_wait_is_exempt_from_a_zero_peer_budget(monkeypatch):
    import adapters.objective_planning as objective_planning

    bridge, planner, _ = rig(monkeypatch, response_for, {"peer_yield_max_total": 0})
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.navigate({"x": 1, "y": 1})
    fail_route(bridge, planner, PRIORITY_WAIT)
    assert bridge.nav_status == "active"
    assert planner._priority_waited_s == 4.0
    assert planner._peer_stops == 0
    fail_route(bridge, planner, PEER_YIELD)
    assert (
        planner._nav_failure_reason
        == f"objective blocked after 1 peer stops: {PEER_YIELD}"
    )


@pytest.mark.parametrize("reason", [PEER_YIELD, PRIORITY_WAIT])
@pytest.mark.parametrize(
    "latched, generation, terminal",
    [
        (True, "current", True),
        (True, None, True),
        (True, "previous", False),
        (False, "current", False),
        (1, "current", False),
    ],
)
def test_objective_peer_stop_obeys_quiet_unknown_goal_latch(
    monkeypatch, reason, latched, generation, terminal
):
    import adapters.objective_planning as objective_planning

    bridge, planner, client = rig(monkeypatch, response_for)
    monkeypatch.setattr(objective_planning.time, "sleep", lambda _s: None)
    assert planner.navigate({"x": 1, "y": 1})
    bridge._nav_quiet_unknown = latched
    bridge._nav_quiet_unknown_generation = {
        "current": bridge._goal_generation,
        "previous": bridge._goal_generation - 1,
        None: None,
    }[generation]
    fail_route(bridge, planner, reason)
    assert planner._controller_attempts == 0
    if terminal:
        assert bridge.nav_status == "failed"
        assert client.call_async.call_count == 1, "no replan after lost monitoring"
        assert bridge.follow_path.call_count == 1
        assert planner._peer_stops == 0
        assert planner.global_display_plan() is None
        assert planner.decorate_state({"nav_status": "failed"})[
            "nav_failure_reason"
        ] == (f"controller failed without no-progress evidence: {reason}")
    else:
        assert bridge.nav_status == "active"
        assert client.call_async.call_count == 2
        assert bridge.follow_path.call_count == 2
        assert planner.global_display_plan() is not None


def test_v2_objective_uses_follow_route_not_legacy_departure(monkeypatch):
    bridge, planner, client = rig(monkeypatch, lambda req: response_for(req))
    bridge.cfg = {}
    bridge.robot_type = "bunker"
    executor = Mock()
    executor.begin.return_value = "fresh-session"
    monkeypatch.setattr("adapters.local_execution.local_executor", lambda b: executor)
    claim = planner.claim_objective("navigate", {"x": 12.0, "y": 0.0})
    assert planner.execute_claimed(claim)
    client.call_async.assert_not_called()
    bridge.follow_path.assert_not_called()
    assert executor.begin.call_args.args == ("FOLLOW_ROUTE", claim.generation)
    assert executor.begin.call_args.kwargs["goal"]["frame_id"] == planner.frame
    assert executor.begin.call_args.kwargs["tolerance_m"] > 0
    assert not planner.execute_claimed(claim)


@pytest.mark.parametrize("objective", ["navigate", "return_home"])
def test_an_mgg_planned_drones_objectives_follow_local_paths(monkeypatch, objective):
    from types import SimpleNamespace

    bridge, planner, client = rig(monkeypatch, lambda req: response_for(req))
    bridge.cfg = {}
    bridge.robot_type = "drone"
    bridge.flight_config = SimpleNamespace(planner="mgg")
    executor = Mock()
    executor.begin.return_value = "fresh-session"
    monkeypatch.setattr("adapters.local_execution.local_executor", lambda b: executor)
    claim = planner.claim_objective(objective, {"x": 12.0, "y": 0.0})
    assert planner.execute_claimed(claim)
    client.call_async.assert_not_called()
    bridge.follow_path.assert_not_called()
    assert executor.begin.call_args.args == ("FOLLOW_ROUTE", claim.generation)


@pytest.mark.parametrize("tolerance", [float("nan"), float("inf"), -1, "bad"])
def test_v2_invalid_tolerance_fails_claim_without_raising(monkeypatch, tolerance):
    bridge, planner, _ = rig(monkeypatch, lambda req: response_for(req))
    bridge.cfg = {}
    bridge.robot_type = "bunker"
    executor = Mock()
    # Use the real begin's validation, not Mock's acceptance of NaN.
    executor.begin.side_effect = ValueError("invalid goal tolerance")
    monkeypatch.setattr("adapters.local_execution.local_executor", lambda b: executor)
    claim = planner.claim_objective(
        "navigate", {"x": 12.0, "y": 0.0, "tolerance_m": tolerance}
    )
    assert not planner.execute_claimed(claim)
    assert bridge.nav_status == "failed"
    assert "tolerance" in planner._nav_failure_reason
    executor.begin.assert_not_called()


def test_v2_goal_tolerance_comes_from_planning_config(monkeypatch):
    bridge, _, _ = rig(monkeypatch, lambda req: response_for(req))
    bridge.cfg = {}
    bridge.robot_type = "bunker"
    planner = MggObjectivePlanning(bridge, {"goal_tolerance_m": 0.15})
    executor = Mock()
    executor.begin.return_value = "session"
    monkeypatch.setattr("adapters.local_execution.local_executor", lambda b: executor)
    assert planner.execute_claimed(
        planner.claim_objective("navigate", {"x": 12.0, "y": 0.0})
    )
    assert executor.begin.call_args.kwargs["tolerance_m"] == 0.15


def test_aerial_home_continues_more_than_two_legs_without_false_arrival(monkeypatch):
    calls = []

    def answer(request):
        calls.append(request)
        step = len(calls)
        return response_for(
            request,
            [pose(step - 1, 0, 2), pose(step, 0, 2)],
            status=6 if step < 4 else Response.SUCCEEDED,
        )

    bridge, planner, _ = rig(monkeypatch, answer)
    bridge.flight_home_goal = lambda goal: goal
    bridge.map_pose.return_value = dict(x=0, y=0, z=2)
    assert planner.return_home(dict(x=4, y=0, z=2))
    generation = bridge._goal_generation
    for step in range(1, 4):
        bridge.map_pose.return_value = dict(x=step, y=0, z=2)
        bridge.nav_status = "succeeded"
        assert (
            planner.decorate_state(dict(nav_status="succeeded"))["nav_status"]
            == "active"
        )
        planner.tick()
        join_recovery(planner)
        assert bridge._goal_generation == generation
    assert len(calls) == 4
    assert planner._departure_legs == 0
    bridge.nav_status = "succeeded"
    planner.tick()
    assert (
        planner.decorate_state(dict(nav_status="succeeded"))["nav_status"]
        == "succeeded"
    )
    planner._continuation_deadline = 0
    planner.tick()
    assert bridge.nav_status == "succeeded"


@pytest.mark.parametrize("problem", ["ground", "altitude", "unchanged", "deadline"])
def test_aerial_home_continuation_rejects_invalid_execution_evidence(
    monkeypatch, problem
):
    bridge, planner, _ = rig(
        monkeypatch,
        lambda request: response_for(request, [pose(0, 0, 2), pose(1, 0, 2)], status=6),
    )
    bridge.flight_home_goal = None if problem == "ground" else lambda goal: goal
    bridge.map_pose.return_value = dict(x=0, y=0, z=2 if problem != "altitude" else 3)
    accepted = planner.return_home(dict(x=4, y=0, z=2))
    if problem in {"ground", "altitude"}:
        assert not accepted
        bridge.follow_path.assert_not_called()
        return
    assert accepted
    if problem == "deadline":
        planner._continuation_deadline = 0
        planner.tick()
        assert bridge.nav_status == "failed"
        assert (
            "deadline"
            in planner.decorate_state(dict(nav_status="failed"))["nav_failure_reason"]
        )
    else:
        planner._last_continuation_endpoint = (1, 0, 2)
        outcome, reason, _ = planner._call_once(
            "return_home", dict(x=4, y=0, z=2), bridge._goal_generation
        )
        assert outcome == "failed" and "repeats" in reason


def test_aerial_home_final_route_cannot_finish_at_ground_level(monkeypatch):
    bridge, planner, _ = rig(
        monkeypatch,
        lambda request: response_for(request, [pose(0, 0, 2), pose(4, 0, 0)]),
    )
    bridge.flight_home_goal = lambda goal: goal
    assert not planner.return_home(dict(x=4, y=0, z=2))
    bridge.follow_path.assert_not_called()


def test_aerial_home_continuation_keeps_authority_and_cancel_fences(monkeypatch):
    bridge, planner, client = rig(
        monkeypatch,
        lambda request: response_for(request, [pose(0, 0, 2), pose(1, 0, 2)], status=6),
    )
    bridge.flight_home_goal = lambda goal: goal
    bridge.map_pose.return_value = dict(x=0, y=0, z=2)
    assert planner.return_home(dict(x=4, y=0, z=2))
    generation = bridge._goal_generation

    def stale(request):
        result = response_for(request, [pose(0, 0, 2), pose(1, 0, 2)], status=6)
        result.geometry_revision = "b" * 64
        return result

    client.call_async.side_effect = lambda request: completed(stale(request))
    outcome, _, _ = planner._call_once("return_home", dict(x=4, y=0, z=2), generation)
    assert outcome == "stale"
    bridge.cancel_goal()
    bridge.nav_status = "succeeded"
    before = bridge.follow_path.call_count
    planner.tick()
    assert bridge.follow_path.call_count == before


@pytest.mark.parametrize("estimate", [float("nan"), float("inf"), -1, 0.5, True])
def test_home_continuation_rejects_invalid_or_short_energy_estimate(
    monkeypatch, estimate
):
    def answer(request):
        response = response_for(request, [pose(0, 0, 2), pose(1, 0, 2)], status=6)
        response.home_route_length_available = True
        response.estimated_home_route_length_m = estimate
        return response

    bridge, planner, _ = rig(monkeypatch, answer)
    bridge.flight_home_goal = lambda goal: goal
    bridge.map_pose.return_value = dict(x=0, y=0, z=2)
    assert not planner.return_home(dict(x=4, y=0, z=2))
    bridge.follow_path.assert_not_called()


def test_home_probe_keeps_full_energy_estimate_distinct_from_executable_prefix(
    monkeypatch,
):
    def answer(request):
        response = response_for(request, [pose(0, 0, 2), pose(1, 0, 2)], status=6)
        response.home_route_length_available = True
        response.estimated_home_route_length_m = 40.0
        return response

    bridge, planner, _ = rig(monkeypatch, answer)
    bridge.flight_home_goal = lambda goal: goal
    bridge.map_pose.return_value = dict(x=0, y=0, z=2)
    planner.home = dict(x=4, y=0, z=2)
    outcome, _, plan = planner.probe_home_route()
    assert outcome == "continuation"
    assert plan.objective_continuation
    assert plan.poses[-1].x == 1
    assert plan.estimated_home_route_length_m == 40
    bridge.follow_path.assert_not_called()


def test_a_ground_robot_going_home_follows_the_home_keyframe(monkeypatch):
    """fleet6-base-r1 (2026-11-14): loop closures on the way back moved the
    home keyframe up to 0.7 m in the planning frame; the robots drove to where
    it had been at the command."""
    current = authority()

    def home_at(x, y):
        current["home"] = {
            "keyframe_id": "home",
            "T_navigation_home": [
                [1.0, 0.0, 0.0, x],
                [0.0, 1.0, 0.0, y],
                [0.0, 0.0, 1.0, 0.1],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }

    home_at(0.0, 0.0)
    bridge, planner, _ = rig(monkeypatch, lambda req: response_for(req))
    bridge.cfg = {}
    bridge.robot_type = "bunker"
    planner.authority_reader = NS(current=lambda: current)
    executor = Mock()
    executor.begin.return_value = "session"
    executor.retarget.return_value = True
    monkeypatch.setattr("adapters.local_execution.local_executor", lambda b: executor)
    assert planner.return_home()
    assert executor.begin.call_args.kwargs["goal"]["x"] == 0.0
    planner.tick()
    home_at(0.05, 0.05)  # under HOME_MOVED_M: the goal stands
    planner.tick()
    executor.retarget.assert_not_called()
    home_at(-0.7, 0.06)
    planner.tick()
    goal = executor.retarget.call_args.args[0]
    assert (goal["x"], goal["y"], goal["frame_id"]) == (-0.7, 0.06, planner.frame)
    planner.tick()  # sent once
    assert executor.retarget.call_count == 1
    # a Navigate goal is the operator's: it does not follow the keyframe
    assert planner.navigate({"x": 12.0, "y": 0.0})
    home_at(-2.0, 0.0)
    planner.tick()
    assert executor.retarget.call_count == 1
