"""Exploration command/state races without ROS or robot motion."""

import asyncio
from concurrent.futures import Future
import json
import math
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock
import time
from threading import RLock

import pytest

from adapters.exploration import (
    MggExploration,
    PlanTiming,
    is_physical_no_progress_failure,
    planner_path,
)
from adapters.navigation_result import navigation_failure_reason
from adapters.session import dispatch_command, _stop_teleop_on_disconnect


def test_exploration_uses_configured_stable_planning_frame(monkeypatch):
    monkeypatch.setenv("SWARMDECK_PLANNING_FRAME_TEMPLATE", "{robot}/odom")
    monkeypatch.setitem(
        sys.modules, "std_srvs.srv", NS(Trigger=NS(Request=lambda: None))
    )
    monkeypatch.setitem(sys.modules, "nav_msgs.msg", NS(Path=object))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=object))
    monkeypatch.setitem(
        sys.modules, "geometry_msgs.msg", NS(Pose=object, PoseArray=object)
    )
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(
            QoSProfile=lambda **kwargs: NS(**kwargs),
            DurabilityPolicy=NS(TRANSIENT_LOCAL="transient_local"),
        ),
    )
    node = Mock()
    node._swarmdeck_shared_subscriptions = {}
    node.create_client.return_value = Mock()
    bridge = NS(id="r0", navigation_frame="r0/navigation_frame", node=node)

    explorer = MggExploration(bridge, {})

    assert explorer.frame == "r0/odom"
    assert explorer.no_go_retry_max_windows == 8
    assert explorer.teleop_resume_quiet_s == 3.0
    assert (
        MggExploration(bridge, {"teleop_resume_quiet_s": 7}).teleop_resume_quiet_s == 7
    )
    assert explorer.peer_yield_max_consecutive == 6
    assert explorer.peer_yield_max_total == 18
    assert MggExploration(bridge, {"peer_yield_max_total": 4}).peer_yield_max_total == 4
    assert (
        MggExploration(
            bridge, {"peer_yield_max_consecutive": 2}
        ).peer_yield_max_consecutive
        == 2
    )
    assert (
        MggExploration(bridge, {"no_go_retry_max_windows": 3}).no_go_retry_max_windows
        == 3
    )
    with pytest.raises(ValueError, match="configured MGG planning frame"):
        MggExploration(bridge, {"frame": "r0/navigation_frame"})


def rig():
    bridge = Mock()
    bridge._mapping_authority = None
    bridge._goal_lock = RLock()
    bridge.objective_planner = None
    # Explicit callables avoid Python 3.14's executor shutdown waiting forever
    # on a dynamically-created Mock child after dispatch_command offloads it.
    bridge.plan_objective = Mock()
    bridge.follow_path = Mock()
    bridge.id = "r"
    bridge.cfg = {"link_timeout_s": 5}
    bridge._goal_generation = 0
    bridge.nav_status = "idle"
    bridge._nav_failure_reason = "Failed to make progress; error_code=4"
    bridge.node.get_clock().now().nanoseconds = 1000000000

    def cancel_goal():
        bridge._goal_generation += 1
        bridge.nav_status = "cancelled"
        return bridge._goal_generation

    def follow_path(_plan, *, expected_generation=None):
        if (
            expected_generation is not None
            and expected_generation != bridge._goal_generation
        ):
            return None
        if expected_generation is None:
            bridge._goal_generation += 1
        bridge.nav_status = "active"
        return bridge._goal_generation

    bridge.cancel_goal.side_effect = cancel_goal
    bridge.cancel_goal_if_current = Mock(
        side_effect=lambda expected_generation: (
            bridge.cancel_goal()
            if expected_generation == bridge._goal_generation
            else None
        )
    )
    bridge.follow_path.side_effect = follow_path
    explorer = MggExploration.__new__(MggExploration)
    explorer.bridge = bridge
    explorer.active = False
    explorer.generation = 0
    explorer.started_ns = 0
    explorer.last_path_revision_ns = 0
    explorer.pending_plan = None
    explorer.pending_authority_replan = None
    explorer.executing_plan = None
    explorer.executing_goal_generation = None
    explorer.completed_goal_generation = None
    explorer.replan_requested_generation = -1
    explorer.replan_requested_recovery = False
    explorer.controller_replan_generation = -1
    explorer.controller_goal_generation = None
    explorer.controller_replan_attempts = 0
    explorer.controller_replan_deadline = 0.0
    explorer.controller_replan_due = 0.0
    explorer.awaiting_replan_path = False
    explorer.no_go_retry_windows = 0
    explorer.no_go_retry_max_windows = 8
    explorer.controller_replan_max_attempts = 2
    explorer.controller_replan_deadline_s = 15.0
    explorer.controller_replan_backoff_s = 0.0
    explorer.peer_yield_hold_s = 2.0
    explorer.peer_priority_wait_max_s = 30.0
    explorer.peer_priority_waited_s = 0.0
    explorer.consecutive_peer_stops = 0
    explorer.peer_yield_max_consecutive = 6
    explorer.peer_stops_since_success = 0
    explorer.peer_yield_max_total = 18
    explorer.unflown_refusal_max = 3
    explorer.unflown_refusals = 0
    explorer.recovery_progress_xy = (0.0, 0.0)
    explorer.recovery_stint_start = None
    explorer.recovery_stint_last = None
    explorer.controller_replan_uncounted = False
    explorer.pending = None
    explorer.pending_kind = None
    explorer.pending_recovery = False
    explorer.pending_stop = None
    explorer.stop_deadline = 0
    explorer.deadline = 0
    explorer.timing = PlanTiming()
    explorer.wake_lock = RLock()
    explorer.wake_due = None
    explorer.wake_timer = None
    explorer.frame = "map"
    explorer.planar_tolerance_m = 0.05
    explorer.max_inclination_rad = math.radians(30.0)
    explorer.coordinator = None
    explorer.terrain_exclusions = Mock()
    explorer.request_type = lambda: None
    explorer.start_client = Mock()
    explorer.replan_client = Mock()
    explorer.stop_client = Mock()
    explorer.start_client.service_is_ready.return_value = True
    explorer.replan_client.service_is_ready.return_value = True
    explorer.stop_client.service_is_ready.return_value = True
    explorer.start_client.call_async.return_value = Future()
    explorer.replan_client.call_async.return_value = Future()
    explorer.stop_client.call_async.return_value = Future()
    bridge.exploration = explorer
    return bridge, explorer


def test_unavailable_planner_is_blocked_with_a_reason():
    bridge, explorer = rig()
    explorer.start_client.service_is_ready.return_value = False
    explorer.start()
    assert explorer.status == "blocked"
    assert not explorer.active
    assert explorer.reason == "MGG start/stop services are unavailable"
    bridge.follow_path.assert_not_called()


def test_waiting_reason_is_retired_when_the_controller_starts():
    bridge, explorer = rig()
    explorer.start()
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 2_000_000_000,
                    "state": "waiting",
                    "reason": "No traversable frontier; retrying",
                }
            )
        )
    )
    assert explorer.status == "waiting"
    assert explorer.reason == "No traversable frontier; retrying"
    explorer.on_path(path())
    assert explorer.status == "exploring"
    assert explorer.reason is None
    bridge.follow_path.assert_called_once()


def test_native_waiting_reason_survives_successful_trigger_reply():
    _, explorer = rig()
    explorer.start()
    request = explorer.pending
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 2_000_000_000,
                    "state": "waiting",
                    "reason": "planner returned no path; retrying automatically in 1.0 s",
                }
            )
        )
    )

    request.set_result(NS(success=True, message="exploration active"))

    assert explorer.active
    assert explorer.status == "waiting"
    assert explorer.reason == (
        "planner returned no path; retrying automatically in 1.0 s"
    )


def test_old_planner_status_cannot_replace_current_waiting_reason():
    _, explorer = rig()
    explorer.start()
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 2_000_000_000,
                    "state": "waiting",
                }
            )
        )
    )
    reason = explorer.reason
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 1,
                    "state": "waiting",
                    "reason": "old session",
                }
            )
        )
    )
    assert reason == explorer.reason


def path(frame="map", stamp=2, empty=False, points=None):
    points = points or [(1.0, 2.0, 0.0)]
    poses = [
        NS(
            header=NS(frame_id=frame),
            pose=NS(
                position=NS(x=x, y=y, z=z),
                orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )
        for x, y, z in points
    ]
    return NS(
        header=NS(frame_id=frame, stamp=NS(sec=stamp, nanosec=0)),
        poses=[] if empty else poses,
    )


@pytest.mark.parametrize("cap", [0.10, 0.30])
def test_legacy_adapter_step_cap_does_not_veto_mgg_terrain(cap):
    source = path(points=[(0, 0, 0.2), (0.01, 0, 0.2 + cap + 1e-12)])
    assert len(planner_path(source, "map", cap).poses) == 2
    source.poses[1].pose.position.z = 0.2 + cap + 1e-4
    assert len(planner_path(source, "map", cap).poses) == 2


def test_start_stop_and_late_paths():
    bridge, explorer = rig()
    explorer.start()
    explorer.start()  # Idempotent while starting.
    explorer.start_client.call_async.assert_called_once()
    explorer.on_path(path())
    bridge.follow_path.assert_called_once()
    plan = bridge.follow_path.call_args.args[0]
    assert [(pose.x, pose.y, pose.z) for pose in plan.poses] == [(1.0, 2.0, 0.0)]
    explorer.stop()
    explorer.on_path(path(stamp=3))
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    assert not explorer.active
    bridge.follow_path.assert_called_once()
    bridge.drive.assert_called_with(0.0, 0.0)
    explorer.stop_client.call_async.assert_called_once()


def test_newer_path_cannot_replace_active_controller_goal():
    bridge, explorer = rig()
    explorer.start()
    explorer.on_path(path(stamp=2, points=[(1.0, 0.0, 0.0)]))

    explorer.on_path(path(stamp=3, points=[(2.0, 0.0, 0.0)]))

    bridge.follow_path.assert_called_once()
    assert explorer.executing_plan[0].revision_ns == 2_000_000_000
    assert explorer.last_path_revision_ns == 3_000_000_000
    bridge.node.get_logger().warning.assert_called_with(
        "[r] exploration: ignoring replacement path while controller goal is active"
    )

    bridge.nav_status = "succeeded"
    explorer.tick()
    explorer.on_path(path(stamp=3, points=[(2.0, 0.0, 0.0)]))
    bridge.follow_path.assert_called_once()


def test_ignored_replacement_does_not_prevent_operator_stop():
    bridge, explorer = rig()
    explorer.start()
    explorer.on_path(path(stamp=2))
    explorer.on_path(path(stamp=3))
    bridge.cancel_goal.reset_mock()

    explorer.stop()

    bridge.cancel_goal.assert_called_once()
    assert not explorer.active
    assert explorer.executing_plan is None


def test_ignored_replacement_does_not_prevent_authority_revocation():
    bridge, explorer = rig()
    explorer.coordinator = Coordinator("granted", "pending")
    explorer.start()
    explorer.on_path(path(stamp=2))
    explorer.on_path(path(stamp=3))
    bridge.cancel_goal.reset_mock()

    explorer.tick()

    bridge.cancel_goal.assert_called_once()
    assert explorer.executing_plan is None
    assert explorer.pending_plan is not None


@pytest.mark.parametrize("state", ["complete", "blocked"])
def test_planner_terminal_status_cannot_complete_active_controller_goal(state):
    bridge, explorer = rig()
    explorer.start()
    explorer.on_path(path(stamp=2))

    explorer.on_status(NS(data=json.dumps({"state": state, "stamp_ns": 3_000_000_000})))

    assert explorer.active
    assert explorer.executing_plan is not None
    bridge.cancel_goal.assert_called_once()  # Session start only.
    explorer.stop_client.call_async.assert_not_called()


def test_latched_wrong_frame_empty_path_and_timeout():
    bridge, explorer = rig()
    explorer.on_path(path())
    bridge.follow_path.assert_not_called()
    explorer.start()
    explorer.on_path(path(stamp=0))
    bridge.follow_path.assert_not_called()
    explorer.on_path(path(frame="other_map"))
    assert not explorer.active
    for failure in ("empty", "timeout"):
        bridge, explorer = rig()
        explorer.start()
        if failure == "empty":
            explorer.on_path(path(empty=True))
        else:
            explorer.deadline = 0
            explorer.tick()
        assert not explorer.active
        bridge.cancel_goal.assert_called()


def test_stop_all_dispatch_disables_exploration_first():
    bridge, explorer = rig()
    explorer.start()

    async def run():
        await dispatch_command(bridge, {"type": "stop"}, asyncio.get_running_loop())

    asyncio.run(run())
    assert not explorer.active
    bridge.stop.assert_called_once()


def test_failed_start_does_not_leave_autonomy_active():
    bridge, explorer = rig()
    explorer.start()
    explorer.pending.set_result(NS(success=False, message="no path"))
    assert not explorer.active


def test_link_loss_during_exploration_keeps_exploring_and_its_route(monkeypatch):
    """Out of radio contact the robot keeps exploring: a dropped connection
    stops teleop only, and no amount of silence ends the session."""
    bridge, explorer = rig()
    explorer.start()
    explorer.pending.set_result(NS(success=True, message="exploration active"))
    explorer.on_path(path())
    bridge.follow_path.assert_called_once()
    generation = bridge._goal_generation
    cancels = bridge.cancel_goal.call_count

    _stop_teleop_on_disconnect(bridge)
    later = time.monotonic() + 3600.0
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: later)
    explorer.tick()

    bridge.stop_teleop.assert_called_once_with()
    assert explorer.active
    assert explorer.executing_plan is not None
    assert bridge.nav_status == "active"
    assert bridge._goal_generation == generation
    assert bridge.cancel_goal.call_count == cancels
    bridge.stop.assert_not_called()


def test_stop_wins_during_navigation_dispatch():
    bridge, explorer = rig()
    explorer.start()
    bridge.follow_path.side_effect = lambda goal: explorer.stop()
    explorer.on_path(path())
    assert not explorer.active
    bridge.drive.assert_called_with(0.0, 0.0)


@pytest.mark.parametrize("replacement", [False, True])
def test_post_submission_stop_cancels_only_the_accepted_ground_goal(replacement):
    bridge, explorer = rig()
    explorer.start()
    follow = bridge.follow_path.side_effect
    accepted_goals = []

    def stop_after_accept(plan, *, expected_generation=None):
        accepted = follow(plan, expected_generation=expected_generation)
        accepted_goals.append(accepted)
        explorer.stop(cancel_navigation=False)
        if replacement:
            bridge.cancel_goal()
            bridge.nav_status = "active"
        return accepted

    bridge.follow_path.side_effect = stop_after_accept
    bridge.drive.reset_mock()
    explorer.on_path(path())
    if replacement:
        assert bridge._goal_generation == accepted_goals[0] + 1
        assert bridge.nav_status == "active"
        bridge.drive.assert_not_called()
    else:
        assert bridge._goal_generation > accepted_goals[0]
        assert bridge.nav_status == "cancelled"
        bridge.drive.assert_called_once_with(0.0, 0.0)
    assert not explorer.active


def test_a_path_submission_exception_stops_exploration():
    bridge, explorer = rig()
    explorer.start()
    bridge.follow_path.side_effect = RuntimeError("controller disconnected")
    explorer.on_path(path())
    assert not explorer.active and bridge.nav_status == "cancelled"
    bridge.drive.assert_called_once_with(0.0, 0.0)


@pytest.mark.parametrize("replacement_at", ["validation", "reservation"])
def test_on_path_cancel_never_preempts_a_new_ground_goal(monkeypatch, replacement_at):
    from adapters import exploration

    bridge, explorer = rig()
    explorer.coordinator = Coordinator()
    explorer.start()
    validate = exploration.planner_path
    accepted = []

    def replace():
        accepted.append(bridge.follow_path(validate(path(stamp=5), "map", 0.1)))

    def concurrent_dispatch(*args):
        plan = validate(*args)
        # Another dispatch finishes after on_path's early executing-plan check.
        explorer._execute(validate(path(stamp=2), "map", 0.1), explorer.generation)
        if replacement_at == "validation":
            replace()
        return plan

    class RacingCoordinator(Coordinator):
        def reserve(self, plan, generation):
            if replacement_at == "reservation":
                replace()
            return "granted"

    explorer.coordinator = RacingCoordinator()
    monkeypatch.setattr(exploration, "planner_path", concurrent_dispatch)
    bridge.drive.reset_mock()
    explorer.on_path(path(stamp=3))
    assert not explorer.active and explorer.status == "stopped"
    assert bridge._goal_generation == accepted[0]
    assert bridge.nav_status == "active"
    bridge.drive.assert_not_called()


def test_start_waits_for_previous_requests_and_service_availability():
    bridge, explorer = rig()
    explorer.stop_client.service_is_ready.return_value = False
    explorer.start()
    assert not explorer.active
    explorer.stop_client.service_is_ready.return_value = True
    explorer.start()
    explorer.stop()
    explorer.start()
    assert not explorer.active
    explorer.start_client.call_async.assert_called_once()


def test_stop_service_failure_still_cancels_motion():
    bridge, explorer = rig()
    explorer.start()
    explorer.stop_client.call_async.side_effect = RuntimeError("DDS unavailable")
    explorer.stop()
    assert not explorer.active
    bridge.cancel_goal.assert_called()
    bridge.drive.assert_called_with(0.0, 0.0)


def test_manual_goal_preempts_exploration():
    bridge, explorer = rig()
    explorer.start()
    goal = {"x": 3, "y": 4}
    received = []
    bridge.plan_objective = lambda _objective, goal: received.append(goal)

    async def run():
        class InlineLoop:
            def run_in_executor(self, _executor, fn, *args):
                future = asyncio.get_running_loop().create_future()
                try:
                    future.set_result(fn(*args))
                except Exception as exc:
                    future.set_exception(exc)
                return future

        await dispatch_command(
            bridge,
            {"type": "plan_objective", "objective": "navigate", "goal": goal},
            InlineLoop(),
        )

    asyncio.run(run())
    assert not explorer.active
    assert received == [goal]


def test_orphaned_requests_expire_after_planner_restart():
    bridge, explorer = rig()
    explorer.start()
    abandoned_start = explorer.pending
    explorer.stop()
    abandoned_stop = explorer.pending_stop
    explorer.deadline = explorer.stop_deadline = 0
    explorer.tick()
    assert abandoned_start.cancelled() and abandoned_stop.cancelled()
    assert explorer.pending is None and explorer.pending_stop is None
    explorer.on_path(path())
    bridge.follow_path.assert_not_called()
    explorer.start_client.call_async.return_value = Future()
    explorer.start()
    assert explorer.active


def test_terminal_status_survives_either_dds_delivery_order():
    import json

    for status_first in (True, False):
        bridge, explorer = rig()
        explorer.start()
        message = NS(data=json.dumps({"state": "blocked", "stamp_ns": 2000000000}))
        calls = [
            lambda: explorer.on_status(message),
            lambda: explorer.on_path(path(empty=True)),
        ]
        for call in calls if status_first else reversed(calls):
            call()
        assert not explorer.active
        assert explorer.status == "blocked"
        explorer.stop_client.call_async.assert_not_called()
        bridge.cancel_goal.assert_called()


def test_manual_stop_and_old_status_cannot_relabel_a_session():
    import json

    _, explorer = rig()
    explorer.start()
    explorer.on_status(NS(data=json.dumps({"state": "complete", "stamp_ns": 1})))
    assert explorer.active
    explorer.stop()
    explorer.on_status(
        NS(data=json.dumps({"state": "complete", "stamp_ns": 2000000000}))
    )
    assert explorer.status == "stopped"


def test_full_path_and_revision_are_preserved_without_ros():
    source = path(points=[(0.0, 0.0, 0.42), (1.0, 0.5, 0.43), (2.0, 1.0, 0.41)])
    plan = planner_path(source, "map", 0.05)
    assert plan.revision_ns == 2_000_000_000
    assert [(p.x, p.y, p.z) for p in plan.poses] == [
        (0.0, 0.0, 0.42),
        (1.0, 0.5, 0.43),
        (2.0, 1.0, 0.41),
    ]

    bridge, explorer = rig()
    explorer.start()
    explorer.on_path(source)
    explorer.on_path(source)  # A latched duplicate must not reissue motion.
    explorer.on_path(path(stamp=1))  # Neither may an older revision.
    bridge.follow_path.assert_called_once()


def test_mgg_terrain_is_kept_but_nonplanar_orientation_is_rejected():
    bridge, explorer = rig()
    explorer.start()
    explorer.on_path(path(points=[(0.0, 0.0, 0.0), (0.1, 0.0, 0.2)]))
    assert explorer.active
    bridge.follow_path.assert_called_once()
    bridge.cancel_goal.assert_called_once()  # start owns the initial stop

    tilted = path()
    tilted.poses[0].pose.orientation.x = math.sin(0.1)
    tilted.poses[0].pose.orientation.w = math.cos(0.1)
    with pytest.raises(ValueError, match="not planar"):
        planner_path(tilted, "map", 0.05)


def test_ground_ramp_uses_segment_limits_not_total_elevation():
    source = path(
        points=[
            (0.0, 0.0, 0.40),
            (0.5, 0.0, 0.45),
            (1.0, 0.0, 0.50),
            (1.5, 0.0, 0.55),
        ]
    )
    plan = planner_path(source, "map", 0.10, math.radians(30.0))
    assert plan.poses[-1].z - plan.poses[0].z == pytest.approx(0.15)


def test_path_rejects_upside_down_and_conflicting_pose_frames():
    upside_down = path()
    upside_down.poses[0].pose.orientation.x = 1.0
    upside_down.poses[0].pose.orientation.w = 0.0
    with pytest.raises(ValueError, match="not planar"):
        planner_path(upside_down, "map", 0.05)

    conflicting = path()
    conflicting.poses[0].header.frame_id = "old_map"
    with pytest.raises(ValueError, match="pose 0 frame"):
        planner_path(conflicting, "map", 0.05)


def test_path_normalizes_quaternions_and_rejects_invalid_stamp():
    scaled = path()
    scaled.poses[0].pose.orientation.z = 1.0
    scaled.poses[0].pose.orientation.w = 1.0
    pose = planner_path(scaled, "map", 0.05).poses[0]
    assert math.hypot(pose.qz, pose.qw) == pytest.approx(1.0)

    scaled.header.stamp.nanosec = 1_000_000_000
    with pytest.raises(ValueError, match="timestamp"):
        planner_path(scaled, "map", 0.05)


class Coordinator:
    def __init__(self, *decisions):
        self.decisions = list(decisions)
        self.releases = []
        self.ticks = 0

    def reserve(self, _plan, _generation):
        return self.decisions.pop(0) if self.decisions else "granted"

    def release(self, generation):
        self.releases.append(generation)

    def tick(self):
        self.ticks += 1


def test_peer_reservation_holds_then_dispatches_without_blocking():
    bridge, explorer = rig()
    explorer.coordinator = Coordinator("pending", "granted")
    explorer.start()
    explorer.on_path(path())
    bridge.follow_path.assert_not_called()
    assert explorer.status == "waiting"

    explorer.tick()
    bridge.follow_path.assert_called_once()
    assert explorer.status == "exploring"
    assert explorer.executing_plan is not None


def test_lost_peer_reservation_cancels_active_path_and_waits():
    bridge, explorer = rig()
    explorer.coordinator = Coordinator("granted", "pending")
    explorer.start()
    explorer.on_path(path())
    bridge.cancel_goal.reset_mock()

    explorer.tick()
    bridge.cancel_goal_if_current.assert_called_once()
    bridge.cancel_goal.assert_called_once()
    assert explorer.executing_plan is None
    assert explorer.pending_plan is not None
    assert explorer.status == "waiting"


def test_authority_return_replans_cancelled_path_before_executing():
    bridge, explorer = rig()
    fresh_request = Future()
    explorer.replan_client.call_async.return_value = fresh_request
    _start_with_path(explorer, stamp=2)
    explorer.coordinator = Coordinator("pending", "granted")

    explorer.tick()
    assert explorer.pending_authority_replan is explorer.pending_plan
    assert bridge.follow_path.call_count == 1

    explorer.tick()
    assert explorer.pending_plan is None
    assert explorer.pending_authority_replan is None
    assert explorer.pending is fresh_request
    assert bridge.follow_path.call_count == 1

    fresh_request.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3))
    assert explorer.executing_plan[0].revision_ns == 3_000_000_000
    assert bridge.follow_path.call_count == 2


@pytest.mark.parametrize("fresh_pending", [False, True])
def test_new_path_supersedes_cancelled_authority_token_in_same_session(
    fresh_pending,
):
    bridge, explorer = rig()
    _start_with_path(explorer, stamp=2)
    explorer.coordinator = Coordinator(
        *("pending", "pending", "granted") if fresh_pending else ("pending", "granted")
    )

    explorer.tick()
    old_token = explorer.pending_authority_replan
    assert old_token is explorer.pending_plan

    explorer.on_path(path(stamp=3))

    assert explorer.pending_authority_replan is None
    if fresh_pending:
        assert explorer.pending_plan is not None
        assert explorer.pending_plan[0].revision_ns == 3_000_000_000
        assert bridge.follow_path.call_count == 1
        explorer.tick()
    assert explorer.pending_plan is None
    assert explorer.executing_plan[0].revision_ns == 3_000_000_000
    assert bridge.follow_path.call_count == 2
    explorer.replan_client.call_async.assert_not_called()


def test_recovery_authority_loss_gets_fresh_wait_without_new_attempt():
    bridge, explorer = rig()
    replacement_request, fresh_request = Future(), Future()
    explorer.replan_client.call_async.side_effect = [
        replacement_request,
        fresh_request,
    ]
    _start_with_path(explorer)

    bridge.nav_status = "failed"
    explorer.tick()
    replacement_request.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3))
    assert explorer.controller_replan_attempts == 1

    # The replacement executes longer than the deadline that produced it.
    # A transient authority loss must wait from this new event, rather than
    # consuming another physical retry or timing out on the next tick.
    explorer.controller_replan_deadline = time.monotonic() - 100.0
    explorer.coordinator = Coordinator("pending", "granted")
    explorer.tick()

    assert explorer.active
    assert explorer.status == "waiting"
    assert explorer.pending_plan is not None
    assert explorer.controller_replan_attempts == 1
    assert explorer.controller_replan_deadline > time.monotonic()
    cancelled_generation = bridge._goal_generation
    assert explorer.controller_goal_generation == cancelled_generation

    explorer.tick()

    assert explorer.active
    assert explorer.status == "waiting"
    assert explorer.executing_plan is None
    assert explorer.pending is fresh_request
    assert explorer.controller_replan_attempts == 1
    assert bridge.follow_path.call_count == 2

    fresh_request.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=4))

    assert explorer.status == "exploring"
    assert explorer.executing_plan is not None
    assert explorer.executing_goal_generation == cancelled_generation
    assert bridge.follow_path.call_count == 3
    assert explorer.executing_plan[0].revision_ns == 4_000_000_000


def test_new_operator_goal_wins_authority_loss_without_cancellation():
    bridge, explorer = rig()
    explorer.start()
    explorer.on_path(path())
    new_owner = bridge._goal_generation + 1

    class RacingCoordinator(Coordinator):
        def reserve(self, _plan, _generation):
            bridge._goal_generation = new_owner
            return "pending"

    explorer.coordinator = RacingCoordinator()
    bridge.cancel_goal.reset_mock()

    explorer.tick()

    assert not explorer.active
    assert explorer.status == "stopped"
    assert bridge._goal_generation == new_owner
    bridge.cancel_goal_if_current.assert_called_once()
    bridge.cancel_goal.assert_not_called()


def test_manual_goal_while_authority_pending_wins_late_grant():
    bridge, explorer = rig()
    explorer.start()
    explorer.on_path(path())
    explorer.coordinator = Coordinator("pending", "granted")

    explorer.tick()
    cancelled_generation = bridge._goal_generation
    assert explorer.pending_plan is not None
    assert explorer.completed_goal_generation == cancelled_generation
    bridge.cancel_goal.reset_mock()

    manual_generation = cancelled_generation + 1
    bridge._goal_generation = manual_generation
    bridge.nav_status = "active"
    explorer.tick()

    assert not explorer.active
    assert explorer.status == "stopped"
    assert bridge._goal_generation == manual_generation
    bridge.cancel_goal.assert_not_called()


def test_recovery_authority_rejection_keeps_attempt_and_fresh_bound():
    bridge, explorer = rig()
    first_request, authority_request = Future(), Future()
    explorer.replan_client.call_async.side_effect = [
        first_request,
        authority_request,
    ]
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()
    first_request.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3))
    explorer.controller_replan_deadline = time.monotonic() - 100.0
    explorer.coordinator = Coordinator("pending", "rejected")

    explorer.tick()
    fresh_deadline = explorer.controller_replan_deadline
    explorer.tick()

    assert explorer.active
    assert explorer.controller_replan_attempts == 1
    assert explorer.pending is authority_request
    assert explorer.pending_recovery
    assert explorer.deadline <= fresh_deadline


def test_recovery_authority_wait_times_out_on_its_fresh_deadline():
    bridge, explorer = rig()
    replacement_request = Future()
    explorer.replan_client.call_async.return_value = replacement_request
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()
    replacement_request.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3))
    explorer.coordinator = Coordinator("pending", "pending")
    explorer.tick()
    explorer.controller_replan_deadline = time.monotonic() - 1.0

    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"
    # Stop clears recovery bookkeeping; no second physical attempt was made.
    assert explorer.replan_client.call_async.call_count == 1


def test_rejected_peer_goal_requests_a_new_mgg_plan_after_start_finishes():
    bridge, explorer = rig()
    explorer.coordinator = Coordinator("rejected")
    explorer.start()
    first_request = explorer.pending
    explorer.on_path(path())
    assert explorer.replan_requested_generation == explorer.generation
    bridge.follow_path.assert_not_called()

    next_request = Future()
    explorer.replan_client.call_async.return_value = next_request
    first_request.set_result(NS(success=True))
    assert explorer.pending is next_request
    explorer.replan_client.call_async.assert_called_once()


def test_pending_peer_goal_rejected_on_tick_requests_replan():
    bridge, explorer = rig()
    explorer.coordinator = Coordinator("pending", "rejected")
    explorer.start()
    explorer.on_path(path())
    first_request = explorer.pending
    assert explorer.pending_plan is not None

    explorer.tick()
    assert explorer.pending_plan is None
    assert explorer.replan_requested_generation == explorer.generation
    bridge.follow_path.assert_not_called()

    next_request = Future()
    explorer.replan_client.call_async.return_value = next_request
    first_request.set_result(NS(success=True))
    assert explorer.pending is next_request


@pytest.mark.parametrize("peer_stop", [False, True])
@pytest.mark.parametrize("rejected_on_tick", [False, True])
@pytest.mark.parametrize("reply_before_path", [False, True])
def test_rejected_recovery_path_keeps_no_path_retry_windows(
    monkeypatch, peer_stop, rejected_on_tick, reply_before_path
):
    now = [50.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    bridge, explorer = rig()
    bridge.id = "robot_3"
    explorer.terrain_exclusions.robot_inside_zone.return_value = not peer_stop
    first_request, rejected_request = Future(), Future()
    explorer.replan_client.call_async.side_effect = [first_request, rejected_request]
    _start_with_path(explorer)
    if peer_stop:
        _yield_to(bridge, "robot_2")
    else:
        bridge.nav_status = "failed"
    explorer.tick()
    now[0] += explorer.peer_yield_hold_s
    explorer.tick()
    if reply_before_path:
        first_request.set_result(NS(success=True, message=""))
    explorer.coordinator = (
        Coordinator("pending", "rejected")
        if rejected_on_tick
        else Coordinator("rejected")
    )
    explorer.on_path(path(stamp=3))
    if rejected_on_tick:
        explorer.tick()
    if not reply_before_path:
        first_request.set_result(NS(success=True, message=""))
    rejected_request.set_result(NS(success=True, message=""))
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 4_000_000_000,
                    "state": "waiting",
                    "reason": "planner returned no path; retrying automatically in 8.0 s",
                }
            )
        )
    )
    for _ in range(3):
        now[0] = explorer.controller_replan_deadline
        explorer.tick()
        assert explorer.active and explorer.status == "waiting"
    # A peer stop is counted apart from the physical movement attempts.
    assert explorer.controller_replan_attempts == (0 if peer_stop else 1)
    assert explorer.consecutive_peer_stops == (1 if peer_stop else 0)
    bridge.follow_path.assert_called_once()  # The rejected path never moved.
    assert explorer.replan_client.call_async.call_count == 2  # PCI retries itself.
    explorer.on_path(path(stamp=5))
    assert explorer.active and explorer.status == "exploring"
    assert explorer.executing_plan[0].revision_ns == 5_000_000_000
    assert explorer.no_go_retry_windows == 0


def test_peer_complete_is_only_local_exhaustion():
    import json

    _, explorer = rig()
    explorer.coordinator = Coordinator("granted")
    explorer.start()
    explorer.on_status(
        NS(data=json.dumps({"state": "complete", "stamp_ns": 2_000_000_000}))
    )
    assert not explorer.active
    assert explorer.status == "locally_exhausted"


def test_manual_stop_releases_peer_reservation_before_motion_cancel():
    bridge, explorer = rig()
    explorer.coordinator = Coordinator("granted")
    explorer.start()
    generation = explorer.generation
    explorer.on_path(path())
    explorer.stop()
    assert explorer.coordinator.releases[-1] > generation
    assert explorer.pending_plan is None and explorer.executing_plan is None


def _start_with_path(explorer, *, stamp=2):
    explorer.start()
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=stamp))


def test_owned_controller_failure_requests_bounded_replan_and_recovers():
    bridge, explorer = rig()
    replacement_request = Future()
    explorer.replan_client.call_async.return_value = replacement_request
    _start_with_path(explorer)
    first_goal_generation = explorer.executing_goal_generation

    bridge.nav_status = "failed"
    explorer.tick()

    assert explorer.active
    assert explorer.status == "waiting"
    assert explorer.executing_plan is None
    assert explorer.controller_replan_attempts == 1
    explorer.replan_client.call_async.assert_called_once()

    replacement_request.set_result(NS(success=True, message=""))
    assert explorer.awaiting_replan_path
    explorer.on_path(path(stamp=3, points=[(0.5, 0.0, 0.0), (1.5, 0.0, 0.0)]))
    assert explorer.executing_goal_generation == first_goal_generation
    assert not explorer.awaiting_replan_path
    assert bridge.follow_path.call_args.kwargs == {
        "expected_generation": first_goal_generation
    }

    bridge.nav_status = "succeeded"
    explorer.tick()
    assert explorer.active
    assert explorer.executing_plan is None
    assert explorer.controller_replan_generation == -1
    assert explorer.controller_replan_attempts == 0


def test_repeated_controller_failures_exhaust_replan_budget():
    bridge, explorer = rig()
    requests = [Future(), Future()]
    explorer.replan_client.call_async.side_effect = requests
    _start_with_path(explorer)

    for attempt, request in enumerate(requests, start=1):
        bridge.nav_status = "failed"
        explorer.tick()
        assert explorer.controller_replan_attempts == attempt
        request.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=2 + attempt))

    bridge.nav_status = "failed"
    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"
    assert explorer.replan_client.call_async.call_count == 2
    assert bridge.follow_path.call_count == 3


@pytest.mark.parametrize(
    "reason",
    [
        None,
        "",
        "controller transport failed",
        "progress pending",
        "unknown controller failure; error_code=999",
    ],
)
def test_generic_controller_failure_does_not_enter_movement_retry(reason):
    bridge, explorer = rig()
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = reason

    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"
    assert explorer.controller_replan_attempts == 0
    explorer.replan_client.call_async.assert_not_called()
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason == reason
    assert "without no-progress evidence" in (
        bridge.node.get_logger().warning.call_args.args[0]
    )


def test_no_progress_classifier_matches_adapter_diagnostic_only():
    assert is_physical_no_progress_failure("Failed to make progress; error_code=4")
    assert not is_physical_no_progress_failure("NO_VALID_CONTROL; error_code=7")


def test_controller_execution_time_does_not_consume_next_replan_deadline():
    bridge, explorer = rig()
    requests = [Future(), Future()]
    explorer.replan_client.call_async.side_effect = requests
    _start_with_path(explorer)

    bridge.nav_status = "failed"
    explorer.tick()
    requests[0].set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3))

    explorer.controller_replan_deadline = time.monotonic() - 100.0
    bridge.nav_status = "failed"
    explorer.tick()

    assert explorer.active
    assert explorer.controller_replan_attempts == 2
    assert explorer.controller_replan_deadline > time.monotonic()


def test_controller_replan_times_out_if_no_replacement_path_arrives():
    bridge, explorer = rig()
    request = Future()
    explorer.replan_client.call_async.return_value = request
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()
    request.set_result(NS(success=True, message=""))
    assert explorer.awaiting_replan_path

    explorer.controller_replan_deadline = time.monotonic() - 1.0
    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"


def _recovering_without_a_path(bridge, explorer, reason):
    request = Future()
    explorer.replan_client.call_async.return_value = request
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()
    request.set_result(NS(success=True, message=""))
    assert explorer.awaiting_replan_path
    explorer.on_status(
        NS(
            data=json.dumps(
                {"stamp_ns": 3_000_000_000, "state": "waiting", "reason": reason}
            )
        )
    )


def test_no_path_inside_a_no_go_zone_waits_for_the_planner_retry():
    # Run 9 robot_0 at 11:21: inside a tilt-trip zone, MGG found no path and
    # PCI retried after 1, 4 and 8 s; the 15 s recovery deadline stopped the
    # session. Now the recovery waits for the planner's retry.
    bridge, explorer = rig()
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    _recovering_without_a_path(
        bridge, explorer, "planner returned no path; retrying automatically in 8.0 s"
    )
    goal_generation = explorer.controller_goal_generation
    for _ in range(3):
        explorer.controller_replan_deadline = time.monotonic() - 1.0
        explorer.tick()
        assert explorer.active
        assert explorer.status == "waiting"
        assert explorer.controller_replan_deadline > time.monotonic()
    assert explorer.controller_replan_attempts == 1
    explorer.replan_client.call_async.assert_called_once()  # PCI retries itself

    explorer.on_path(path(stamp=4, points=[(0.5, 0.0, 0.0), (1.5, 0.0, 0.0)]))
    assert explorer.status == "exploring"
    assert bridge.follow_path.call_args.kwargs == {
        "expected_generation": goal_generation
    }


def test_no_path_inside_a_no_go_zone_is_blocked_after_the_retry_cap():
    # Run 13 (diag-run13 §2): MGG never says "blocked" to a robot boxed in by
    # its own tilted-recovery zone, which then waited 214 and 527 s.
    bridge, explorer = rig()
    explorer.no_go_retry_max_windows = 3
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    _recovering_without_a_path(
        bridge, explorer, "planner returned no path; retrying automatically in 8.0 s"
    )
    for _ in range(3):
        explorer.controller_replan_deadline = time.monotonic() - 1.0
        explorer.tick()
        assert explorer.active and explorer.status == "waiting"
    explorer.controller_replan_deadline = time.monotonic() - 1.0
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert explorer.reason.startswith(
        "controller recovery blocked: no replacement path inside a no-go zone "
        "after 3 planner retries (4 windows of 15 s)"
    )
    explorer.replan_client.call_async.assert_called_once()


def test_a_replacement_path_restarts_the_no_go_retry_count():
    bridge, explorer = rig()
    explorer.no_go_retry_max_windows = 2
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    _recovering_without_a_path(
        bridge, explorer, "planner returned no path; retrying automatically in 8.0 s"
    )
    for _ in range(2):
        explorer.controller_replan_deadline = time.monotonic() - 1.0
        explorer.tick()
    assert explorer.no_go_retry_windows == 2
    explorer.on_path(path(stamp=4, points=[(0.5, 0.0, 0.0), (1.5, 0.0, 0.0)]))
    assert explorer.status == "exploring"
    assert explorer.no_go_retry_windows == 0


def test_no_path_inside_a_no_go_zone_still_yields_to_an_operator_command():
    bridge, explorer = rig()
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    _recovering_without_a_path(
        bridge, explorer, "planner returned no path; retrying automatically in 1.0 s"
    )
    explorer.controller_replan_deadline = time.monotonic() - 1.0
    bridge._goal_generation += 1  # the operator's goal
    explorer.tick()
    assert not explorer.active
    assert explorer.status == "stopped"


@pytest.mark.parametrize(
    "inside, reason",
    [
        (False, "planner returned no path; retrying automatically in 1.0 s"),
        (
            True,
            "planner path makes no progress beyond the controller goal "
            "tolerance; retrying automatically in 1.0 s",
        ),
    ],
)
def test_recovery_deadline_still_stops_outside_a_zone_or_without_no_path(
    inside, reason
):
    bridge, explorer = rig()
    explorer.terrain_exclusions.robot_inside_zone.return_value = inside
    _recovering_without_a_path(bridge, explorer, reason)
    explorer.controller_replan_deadline = time.monotonic() - 1.0
    explorer.tick()
    assert not explorer.active
    assert explorer.status == "blocked"


def test_controller_replan_deadline_never_cancels_a_new_owner():
    bridge, explorer = rig()
    explorer.active = True
    explorer.controller_replan_generation = explorer.generation
    explorer.controller_goal_generation = bridge._goal_generation
    explorer.controller_replan_deadline = time.monotonic() - 1.0
    bridge._goal_generation += 1
    bridge.nav_status = "active"
    bridge.cancel_goal.reset_mock()

    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"
    bridge.cancel_goal.assert_not_called()


def test_pending_replan_timeout_without_execution_does_not_cancel_motion():
    bridge, explorer = rig()
    explorer.active = True
    request = Future()
    explorer.pending = request
    explorer.pending_kind = "replan"
    explorer.pending_recovery = True
    explorer.deadline = time.monotonic() - 1.0
    bridge.nav_status = "active"
    bridge.cancel_goal.reset_mock()

    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"
    bridge.cancel_goal.assert_not_called()
    explorer.replan_client.remove_pending_request.assert_called_once_with(request)


def test_replacement_goal_generation_retires_exploration_without_canceling_it():
    bridge, explorer = rig()
    _start_with_path(explorer)
    bridge.cancel_goal.reset_mock()
    bridge.drive.reset_mock()

    bridge._goal_generation += 1
    bridge.nav_status = "failed"
    explorer.tick()

    assert not explorer.active
    assert explorer.status == "stopped"
    explorer.replan_client.call_async.assert_not_called()
    bridge.cancel_goal.assert_not_called()
    bridge.drive.assert_not_called()


def test_replan_rejection_reports_blocked_instead_of_stopped():
    bridge, explorer = rig()
    request = Future()
    explorer.replan_client.call_async.return_value = request
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()

    request.set_result(NS(success=False, message="no alternate frontier"))

    assert not explorer.active
    assert explorer.status == "blocked"


def test_replacement_path_wins_over_late_replan_rejection():
    bridge, explorer = rig()
    request = Future()
    explorer.replan_client.call_async.return_value = request
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()

    explorer.on_path(path(stamp=3))
    replacement_generation = explorer.executing_goal_generation
    request.set_result(NS(success=False, message="late rejection"))

    assert explorer.active
    assert explorer.status == "exploring"
    assert explorer.executing_goal_generation == replacement_generation
    assert explorer.controller_replan_attempts == 1


def test_manual_goal_while_waiting_for_replan_path_wins_without_cancellation():
    bridge, explorer = rig()
    request = Future()
    explorer.replan_client.call_async.return_value = request
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()
    request.set_result(NS(success=True, message=""))
    assert explorer.awaiting_replan_path
    bridge.cancel_goal.reset_mock()
    bridge.drive.reset_mock()
    prior_paths = bridge.follow_path.call_count

    bridge._goal_generation += 1
    bridge.nav_status = "active"
    explorer.on_path(path(stamp=3))

    assert not explorer.active
    assert bridge.follow_path.call_count == prior_paths
    bridge.cancel_goal.assert_not_called()
    bridge.drive.assert_not_called()


def test_manual_goal_wins_over_stale_replan_service_response():
    bridge, explorer = rig()
    request = Future()
    explorer.replan_client.call_async.return_value = request
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()
    bridge.cancel_goal.reset_mock()
    bridge.drive.reset_mock()

    bridge._goal_generation += 1
    bridge.nav_status = "active"
    request.set_result(NS(success=True, message=""))

    assert not explorer.active
    assert not explorer.awaiting_replan_path
    bridge.cancel_goal.assert_not_called()
    bridge.drive.assert_not_called()


def test_only_controller_success_requests_the_next_exploration_path():
    bridge, explorer = rig()
    _start_with_path(explorer)
    for _ in range(5):
        explorer.tick()
    explorer.replan_client.call_async.assert_not_called()
    generation = bridge._goal_generation
    bridge.nav_status = "succeeded"
    explorer.tick()
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.status == "waiting"
    assert explorer.completed_goal_generation == generation
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3))
    assert explorer.executing_plan is not None
    assert explorer.completed_goal_generation is None
    assert bridge.follow_path.call_args.kwargs == {"expected_generation": generation}


@pytest.mark.parametrize("event", ["path", "empty_path", "status", "reply"])
def test_manual_command_wins_after_arrival_while_next_plan_is_pending(event):
    import json

    bridge, explorer = rig()
    _start_with_path(explorer)
    bridge.nav_status = "succeeded"
    explorer.tick()
    bridge._goal_generation += 1
    bridge.nav_status = "active"
    bridge.cancel_goal.reset_mock()
    bridge.drive.reset_mock()
    calls = bridge.follow_path.call_count
    if event in ("path", "empty_path"):
        explorer.on_path(path(stamp=3, empty=event == "empty_path"))
    elif event == "status":
        explorer.on_status(
            NS(data=json.dumps({"state": "blocked", "stamp_ns": 3000000000}))
        )
    else:
        explorer.pending.set_result(NS(success=True, message=""))
    assert not explorer.active
    assert bridge.follow_path.call_count == calls
    bridge.cancel_goal.assert_not_called()
    bridge.drive.assert_not_called()


def test_next_path_after_arrival_wins_over_late_service_rejection():
    bridge, explorer = rig()
    _start_with_path(explorer)
    bridge.nav_status = "succeeded"
    explorer.tick()
    request = explorer.pending
    explorer.on_path(path(stamp=3))
    request.set_result(NS(success=False, message="late reply"))
    assert explorer.active and explorer.executing_plan is not None
    assert bridge.nav_status == "active"


@pytest.mark.parametrize("decision", ["pending", "rejected"])
def test_peer_decision_on_next_path_wins_over_late_service_rejection(decision):
    bridge, explorer = rig()
    _start_with_path(explorer)
    bridge.nav_status = "succeeded"
    explorer.tick()
    request = explorer.pending
    explorer.replan_client.call_async.return_value = Future()
    explorer.coordinator = Coordinator(decision)
    bridge.cancel_goal.reset_mock()
    explorer.on_path(path(stamp=3))
    request.set_result(NS(success=False, message="late reply"))

    assert explorer.active and explorer.status == "waiting"
    bridge.cancel_goal.assert_not_called()
    if decision == "pending":
        assert explorer.pending_plan is not None
        explorer.replan_client.call_async.assert_called_once()
    else:
        assert explorer.pending is not request
        assert explorer.replan_client.call_async.call_count == 2


def test_peer_rejection_after_arrival_preserves_waiting_goal_ownership():
    bridge, explorer = rig()
    _start_with_path(explorer)
    bridge.nav_status = "succeeded"
    explorer.tick()
    generation = bridge._goal_generation
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.replan_client.call_async.return_value = Future()
    explorer.coordinator = Coordinator("rejected")
    bridge.cancel_goal.reset_mock()
    explorer.on_path(path(stamp=3))
    assert explorer.active and explorer.status == "waiting"
    assert bridge._goal_generation == generation
    assert explorer.completed_goal_generation == generation
    bridge.cancel_goal.assert_not_called()


def test_plan_timing_reports_each_stage_once_per_path():
    now = [10.0]
    timing = PlanTiming(clock=lambda: now[0])
    timing.controller_finished()
    now[0] = 10.1
    timing.requested()
    now[0] = 10.3
    assert timing.received(7, 0.004) is None
    now[0] = 10.8
    timing.mark("granted")
    now[0] = 10.81
    timing.sent({"x": 1.0, "y": 1.0})
    now[0] = 10.82
    timing.mark("accepted")
    now[0] = 11.2
    assert timing.observe({"x": 1.05, "y": 1.05}) is None  # 0.07 m: parked
    now[0] = 11.4
    line = timing.observe({"x": 1.1, "y": 1.0})
    assert line == (
        "exploration timing: path 7 at t=10.300; age 0.004 s; "
        "terminal->replan 0.100 s; replan->path 0.200 s; ->granted 0.500 s; "
        "->sent 0.510 s; ->accepted 0.520 s; ->moved 1.100 s; moving"
    )
    assert timing.observe({"x": 5.0, "y": 5.0}) is None
    assert timing.finish("controller succeeded") is None
    assert timing.since_grant() == pytest.approx(0.6)


def test_plan_timing_lines_are_rate_limited_and_count_suppressions():
    now = [0.0]
    timing = PlanTiming(clock=lambda: now[0])
    timing.received(1, None)
    assert timing.finish("stopped").endswith("; stopped")
    now[0] = 0.5
    timing.received(2, None)
    assert timing.received(3, None) is None  # path 2 superseded within 1 s
    now[0] = 1.5
    line = timing.finish("reservation rejected")
    assert line.startswith("exploration timing: path 3 ")
    assert line.endswith("reservation rejected; 1 earlier line(s) suppressed")


def test_exploration_logs_one_timing_line_when_the_robot_moves():
    bridge, explorer = rig()
    pose = {"x": 0.0, "y": 0.0}
    bridge._route_progress_pose = Mock(side_effect=lambda frame: dict(pose))
    info = bridge.node.get_logger.return_value.info
    explorer.start()
    explorer.on_path(path())
    bridge.follow_path.assert_called_once()
    bridge._route_progress_pose.assert_called_with("map")
    explorer.controller_accepted(bridge._goal_generation)
    explorer.tick()
    assert not any("exploration timing" in str(c) for c in info.call_args_list)
    pose["x"] = 0.2
    explorer.tick()
    explorer.tick()
    lines = [c.args[0] for c in info.call_args_list if "timing" in c.args[0]]
    assert len(lines) == 1
    assert "->sent" in lines[0] and "->accepted" in lines[0]
    assert "->moved" in lines[0] and lines[0].endswith("; moving")


class WakeTimer:
    def __init__(self):
        self.timer_period_ns = None
        self.resets = 0
        self.cancels = 0

    def reset(self):
        self.resets += 1

    def cancel(self):
        self.cancels += 1


class SettlingCoordinator(Coordinator):
    def __init__(self, *decisions, settle_remaining=0.3):
        super().__init__(*decisions)
        self.settle_remaining = settle_remaining

    def settle_remaining_s(self):
        return self.settle_remaining


def test_pending_reservation_dispatches_at_its_settle_deadline(monkeypatch):
    bridge, explorer = rig()
    explorer.wake_timer = timer = WakeTimer()
    explorer.coordinator = SettlingCoordinator("pending", "granted")
    now = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    explorer.start()
    explorer.on_path(path())
    bridge.follow_path.assert_not_called()
    assert explorer.wake_due == pytest.approx(100.3)
    assert timer.timer_period_ns == 300_000_000 and timer.resets == 1

    explorer.wake(0.5)  # A later wake keeps the earlier deadline.
    assert explorer.wake_due == pytest.approx(100.3) and timer.resets == 1

    now[0] = 100.1
    explorer._on_wake()  # Early (a coarse fallback period): nothing yet.
    bridge.follow_path.assert_not_called()
    assert timer.cancels == 0

    now[0] = 100.3
    explorer._on_wake()
    bridge.follow_path.assert_called_once()
    assert explorer.status == "exploring"
    assert explorer.wake_due is None and timer.cancels == 1


def test_settled_or_unassigned_reservation_does_not_arm_a_wake():
    bridge, explorer = rig()
    explorer.wake_timer = timer = WakeTimer()
    explorer.coordinator = SettlingCoordinator(
        "pending", "pending", settle_remaining=None
    )
    explorer.start()
    explorer.on_path(path())
    explorer.tick()
    assert timer.resets == 0 and explorer.wake_due is None
    bridge.follow_path.assert_not_called()


def test_controller_success_replans_on_the_terminal_event(monkeypatch):
    bridge, explorer = rig()
    explorer.wake_timer = timer = WakeTimer()
    now = [50.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    explorer.on_path(path())
    bridge.follow_path.assert_called_once()
    explorer.replan_client.call_async.assert_not_called()

    bridge.nav_status = "succeeded"
    explorer.controller_finished()
    assert timer.resets == 1 and timer.timer_period_ns == 1_000_000
    now[0] = 50.001
    explorer._on_wake()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.executing_plan is None and explorer.status == "waiting"


def test_controller_failure_wakes_for_the_recovery_backoff(monkeypatch):
    bridge, explorer = rig()
    explorer.controller_replan_backoff_s = 0.25
    explorer.wake_timer = timer = WakeTimer()
    now = [50.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    explorer.on_path(path())

    bridge.nav_status = "failed"
    explorer.controller_finished()
    now[0] = 50.001
    explorer._on_wake()  # Records the failure and arms the backoff wake.
    explorer.replan_client.call_async.assert_not_called()
    assert explorer.wake_due == pytest.approx(50.251)
    assert timer.timer_period_ns == 250_000_000

    now[0] = 50.251
    explorer._on_wake()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 1


def test_path_validation_time_is_its_own_stage_not_planner_round_trip(monkeypatch):
    import adapters.exploration as exploration

    bridge, explorer = rig()
    now = [20.0]
    explorer.timing = PlanTiming(clock=lambda: now[0])
    pose = {"x": 0.0, "y": 0.0}
    bridge._route_progress_pose = Mock(side_effect=lambda frame: dict(pose))
    info = bridge.node.get_logger.return_value.info
    validate = exploration.planner_path

    def slow_planner_path(*args, **kwargs):
        now[0] += 0.3  # Validation of a long path takes 0.3 s.
        return validate(*args, **kwargs)

    monkeypatch.setattr(exploration, "planner_path", slow_planner_path)
    explorer.start()  # The start request is the replan request for timing.
    now[0] = 20.2
    explorer.on_path(path())
    bridge.follow_path.assert_called_once()
    pose["x"] = 0.2
    explorer.tick()

    lines = [c.args[0] for c in info.call_args_list if "timing" in c.args[0]]
    assert len(lines) == 1
    assert "at t=20.200" in lines[0]
    assert "replan->path 0.200 s" in lines[0]
    assert "->validated 0.300 s" in lines[0]
    assert "->sent 0.300 s" in lines[0]


def test_an_ego_trajectory_failure_is_replanned_like_no_progress():
    from adapters.ego_route import TRAJECTORY_FAILED_REASON
    from adapters.exploration import is_physical_no_progress_failure

    assert is_physical_no_progress_failure(TRAJECTORY_FAILED_REASON.format(seconds=3))


def test_every_end_of_a_session_is_recorded_with_who_reported_it():
    """The drone's "Explore here" classifies an end from these records, not
    from sampling `active` (Task 19 review r2 F3): `ended` counts ends, and
    `end` is the latest (status, the planner's reason, reported by the
    planner). An empty path records no end of its own: it awaits MGG's
    status, which is the end (review r3 finding 2)."""
    import json

    for status_first in (True, False):
        _, explorer = rig()
        explorer.start()
        state = explorer.end_state()
        assert (state.ended, state.end) == (0, None)
        message = NS(
            data=json.dumps(
                {"state": "complete", "stamp_ns": 3000000000, "reason": "done"}
            )
        )
        if not status_first:
            explorer.on_path(path(stamp=2, empty=True))
            state = explorer.end_state()
            assert not state.active and state.awaiting_terminal
            assert (state.ended, state.end) == (0, None)
        explorer.on_status(message)
        if status_first:
            explorer.on_path(path(stamp=2, empty=True))
        state = explorer.end_state()
        assert (state.ended, state.end) == (1, ("complete", "done", True))
        assert not state.active and not state.awaiting_terminal
        explorer.start_client.call_async.return_value = Future()
        explorer.pending = None
        explorer.start()
        explorer.stop()  # the adapter's own stop
        state = explorer.end_state()
        assert (state.ended, state.end) == (2, ("stopped", None, False))
    _, explorer = rig()
    explorer.stop()  # nothing running: nothing ended
    assert explorer.end_state().ended == 0


def test_a_planner_end_is_published_whole_while_its_stop_blocks():
    """Review r3 finding 2: MGG's terminal status stops the session, and
    that stop can block (cancelling navigation waits for the goal lock a
    command worker holds). A reader meanwhile sees either no end yet or the
    planner's whole end, never a provisional adapter end."""
    import json
    import threading

    bridge, explorer = rig()
    explorer.start()
    reached = threading.Barrier(2, timeout=2.0)
    release = threading.Event()

    def cancel_goal():
        reached.wait()
        release.wait(2.0)

    bridge.cancel_goal.side_effect = cancel_goal
    message = NS(
        data=json.dumps({"state": "complete", "stamp_ns": 3000000000, "reason": "x"})
    )
    callback = threading.Thread(target=explorer.on_status, args=(message,))
    callback.start()
    reached.wait()  # the status callback is inside its stop, blocked
    state = explorer.end_state()
    release.set()
    callback.join(2.0)
    assert not callback.is_alive()
    assert (state.ended, state.end) == (1, ("complete", "x", True))
    assert not state.active


def test_a_planner_end_is_fresh_only_if_published_after_the_session_started():
    """PCI's status is latched and stamped when published: an end stamped
    at or before the session's start may be an older answer's."""
    import json

    for stamp, fresh in ((1000000000, False), (1000000001, True)):
        _, explorer = rig()
        explorer.start()  # at 1 s
        explorer.on_status(
            NS(data=json.dumps({"state": "complete", "stamp_ns": stamp}))
        )
        state = explorer.end_state()
        assert state.end[0] == "complete" and state.end_fresh is fresh


def test_pci_answering_a_stop_is_recorded_as_its_reason():
    """PCI answers pci_stop with `blocked` and reason `stopped`; delivered
    into a session started at the same instant it ends that session, and is
    recorded so the drone can tell it from a real blocked end."""
    import json

    _, explorer = rig()
    explorer.start()
    explorer.on_status(
        NS(
            data=json.dumps(
                {"state": "blocked", "stamp_ns": 1000000000, "reason": "stopped"}
            )
        )
    )
    assert explorer.end == ("blocked", "stopped", True)


@pytest.mark.parametrize(
    "result",
    [
        NS(error_msg="Controller patience exceeded", error_code=104),
        NS(error_msg="", error_code=104),  # Run 10b's actual adapter result.
        NS(error_msg="NO_VALID_CONTROL", error_code=106),
        NS(error_msg="No valid trajectories out of 440!", error_code=106),
        NS(error_msg="FAILED_TO_MAKE_PROGRESS", error_code=105),
        # Run 12's Scout: Jazzy INVALID_PATH, typed, with no message.
        NS(error_msg="", error_code=103, INVALID_PATH=103),
    ],
)
def test_recoverable_controller_failure_requires_a_fresh_mgg_path(result):
    bridge, explorer = rig()
    _start_with_path(explorer)
    reason = navigation_failure_reason(result)
    bridge._nav_failure_reason = reason
    bridge.nav_status = "failed"
    bridge.cancel_goal.reset_mock()

    explorer.tick()

    assert explorer.active
    assert explorer.status == "waiting"
    assert explorer.executing_plan is None
    assert explorer.controller_replan_attempts == 1
    assert explorer.pending_kind == "replan"
    assert explorer.pending_recovery
    assert bridge._nav_failure_reason == reason
    assert reason in explorer.reason
    assert reason in bridge.node.get_logger().warning.call_args.args[0]
    explorer.terrain_exclusions.record_trip.assert_not_called()
    bridge.cancel_goal.assert_not_called()
    bridge.drive.assert_not_called()
    assert bridge.follow_path.call_count == 1

    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=2))  # Latched failed path is not a replacement.
    explorer.tick()
    assert explorer.executing_plan is None
    assert bridge.follow_path.call_count == 1
    explorer.on_path(path(stamp=3, points=[(0.5, 0.0, 0.0), (1.5, 0.0, 0.0)]))
    assert explorer.status == "exploring"
    assert explorer.executing_plan[0].revision_ns == 3_000_000_000
    assert bridge.follow_path.call_count == 2


def test_fleet_patience_failures_share_each_robots_three_movement_attempt_budget():
    fleet = [rig() for _ in range(4)]
    reasons = []
    for index, (bridge, explorer) in enumerate(fleet):
        bridge.id = f"robot_{index}"
        _start_with_path(explorer)
        reasons.append("Controller patience exceeded; error_code=104")
        explorer.replan_client.call_async.side_effect = [Future(), Future()]

    for attempt in range(1, 4):
        for (bridge, explorer), reason in zip(fleet, reasons):
            bridge._nav_failure_reason = reason
            bridge.nav_status = "failed"
            explorer.tick()
            assert bridge._nav_failure_reason == reason
            assert reason in explorer.reason
            if attempt < 3:
                assert explorer.active
                assert explorer.status == "waiting"
                assert explorer.controller_replan_attempts == attempt
                assert bridge.follow_path.call_count == attempt
                explorer.pending.set_result(NS(success=True, message=""))
                explorer.on_path(path(stamp=2 + attempt))
            else:
                assert not explorer.active
                assert explorer.status == "blocked"
                assert "3 failed movement attempts" in explorer.reason
                assert explorer.replan_client.call_async.call_count == 2
                assert bridge.follow_path.call_count == 3
                assert reason in bridge.node.get_logger().warning.call_args.args[0]


def test_repeated_invalid_path_failures_exhaust_the_budget_then_block():
    bridge, explorer = rig()
    _start_with_path(explorer)
    reason = navigation_failure_reason(
        NS(error_msg="", error_code=103, INVALID_PATH=103)
    )
    explorer.replan_client.call_async.side_effect = [Future(), Future()]
    for attempt in range(1, 4):
        bridge._nav_failure_reason = reason
        bridge.nav_status = "failed"
        explorer.tick()
        explorer.terrain_exclusions.record_trip.assert_not_called()
        if attempt < 3:
            assert explorer.active and explorer.status == "waiting"
            assert explorer.controller_replan_attempts == attempt
            explorer.pending.set_result(NS(success=True, message=""))
            # Each retry executes a fresh MGG path, never the failed one.
            explorer.on_path(path(stamp=2 + attempt))
            assert explorer.executing_plan[0].revision_ns == (2 + attempt) * 10**9
        else:
            assert not explorer.active
            assert explorer.status == "blocked"
            assert "3 failed movement attempts" in explorer.reason
            assert reason in explorer.reason
    assert explorer.replan_client.call_async.call_count == 2
    assert bridge.follow_path.call_count == 3


def test_success_resets_shared_physical_and_controller_failure_budget():
    bridge, explorer = rig()
    explorer.replan_client.call_async.side_effect = [Future() for _ in range(5)]
    _start_with_path(explorer)
    # Both classes consume the same budget, not separate retry allowances.
    for stamp, reason in enumerate(
        [
            "Controller patience exceeded; error_code=104",
            "Failed to make progress; error_code=105",
        ],
        start=3,
    ):
        bridge.nav_status = "failed"
        bridge._nav_failure_reason = reason
        explorer.tick()
        assert explorer.active
        assert explorer.controller_replan_attempts == stamp - 2
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=stamp))

    bridge.nav_status = "succeeded"
    explorer.tick()
    assert explorer.controller_replan_attempts == 0
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=5))
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = "Controller patience exceeded; error_code=104"
    explorer.tick()
    assert explorer.active
    assert explorer.status == "waiting"
    assert explorer.controller_replan_attempts == 1


def test_terminal_tilt_failure_still_records_trip_without_retry():
    bridge, explorer = rig()
    _start_with_path(explorer)
    reason = "tilt 32° exceeds the 30° terminal limit (roll -13°, pitch 29°)"
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = reason

    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"
    assert bridge._nav_failure_reason == reason
    assert reason in explorer.reason
    explorer.terrain_exclusions.record_trip.assert_called_once_with()
    explorer.replan_client.call_async.assert_not_called()


# ------------------------------------------------ yielding to a peer robot


def _yield_to(bridge, peer):
    bridge._nav_failure_reason = (
        f"yielding to peer {peer} (1.30 m ahead; stop distance 1.36 m)"
    )
    bridge.nav_status = "failed"


def _yielding_rig(monkeypatch, robot, now):
    bridge, explorer = rig()
    bridge.id = robot
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    _start_with_path(explorer)
    bridge.cancel_goal.reset_mock()
    bridge.drive.reset_mock()
    return bridge, explorer


def test_peer_yield_holds_stopped_then_requests_a_fresh_plan(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_3", now)
    _yield_to(bridge, "robot_2")
    explorer.tick()

    assert explorer.active and explorer.status == "waiting"
    assert explorer.executing_plan is None
    assert "yielding to peer robot_2" in explorer.reason
    assert "holding 2.0 s" in explorer.reason
    assert "peer stop 1 of 6 (not a movement attempt)" in explorer.reason
    explorer.replan_client.call_async.assert_not_called()
    now[0] = 51.9
    explorer.tick()
    explorer.replan_client.call_async.assert_not_called()

    now[0] = 52.0
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.pending_recovery
    assert explorer.controller_replan_attempts == 0
    assert explorer.consecutive_peer_stops == 1
    # A yield is no terrain evidence and never a reverse.
    explorer.terrain_exclusions.record_trip.assert_not_called()
    bridge.drive.assert_not_called()
    bridge.cancel_goal.assert_not_called()

    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3, points=[(0.5, 1.0, 0.0), (1.5, 1.0, 0.0)]))
    assert explorer.status == "exploring"
    assert explorer.executing_plan[0].revision_ns == 3_000_000_000


@pytest.mark.parametrize("peer_stop", [_yield_to, lambda b, p: _wait_for(b, p)])
@pytest.mark.parametrize("resolves", [False, True])
def test_peer_stop_no_path_waits_three_windows_then_resumes_or_caps(
    monkeypatch, peer_stop, resolves
):
    # Run 14 off-3: a Spot 1.5 m from spawn yields, then MGG is boxed in.
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_3", now)
    explorer.no_go_retry_max_windows = 3
    explorer.terrain_exclusions.robot_inside_zone.return_value = False
    peer_stop(bridge, "robot_2")
    explorer.tick()
    now[0] = explorer.controller_replan_due
    explorer.tick()
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 3_000_000_000,
                    "state": "waiting",
                    "reason": "planner returned no path; retrying automatically in 8.0 s",
                }
            )
        )
    )
    for _ in range(3):
        now[0] = explorer.controller_replan_deadline
        explorer.tick()
        assert explorer.active and explorer.status == "waiting"
    if resolves:
        explorer.on_path(path(stamp=4))
        assert explorer.active and explorer.status == "exploring"
        assert explorer.no_go_retry_windows == 0
        # A subsequent controller failure must not inherit the peer wait.
        bridge._nav_failure_reason = "Failed to make progress; error_code=4"
        bridge.nav_status = "failed"
        explorer.replan_client.call_async.return_value = Future()
        explorer.tick()
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_status(
            NS(
                data=json.dumps(
                    {
                        "stamp_ns": 5_000_000_000,
                        "state": "waiting",
                        "reason": "planner returned no path; retrying automatically in 8.0 s",
                    }
                )
            )
        )
        now[0] = explorer.controller_replan_deadline
        explorer.tick()
        assert explorer.reason == (
            "controller recovery timed out waiting for a replacement path"
        )
    else:
        now[0] = explorer.controller_replan_deadline
        explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    bridge.drive.assert_not_called()


def test_mutual_yield_lower_robot_id_holds_while_the_other_replans(monkeypatch):
    now = [50.0]
    low_bridge, low = _yielding_rig(monkeypatch, "robot_2", now)
    high_bridge, high = _yielding_rig(monkeypatch, "robot_3", now)
    _yield_to(low_bridge, "robot_3")
    _yield_to(high_bridge, "robot_2")
    low.tick()
    high.tick()

    now[0] = 52.0
    low.tick()
    high.tick()
    high.replan_client.call_async.assert_called_once()
    low.replan_client.call_async.assert_not_called()
    assert low.active and low.status == "waiting"
    assert "holding 4.0 s" in low.reason

    now[0] = 54.0
    low.tick()
    low.replan_client.call_async.assert_called_once()
    assert low.controller_replan_attempts == high.controller_replan_attempts == 0
    assert low.consecutive_peer_stops == high.consecutive_peer_stops == 1


def _fail_physically(bridge):
    bridge._nav_failure_reason = "Failed to make progress; error_code=105"
    bridge.nav_status = "failed"


def _replace_after(stop, bridge, explorer, now, stamp):
    """Fail the executing path with ``stop``, hold, then execute a fresh
    MGG path; return the reason logged for the failure."""
    stop(bridge)
    explorer.tick()
    assert explorer.active, explorer.reason
    reason = explorer.reason
    if math.isfinite(explorer.controller_replan_due):  # still holding
        now[0] = explorer.controller_replan_due
    explorer.tick()
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=stamp))
    assert explorer.active and explorer.status == "exploring"
    return reason


def _yield_to_robot_2(bridge):
    _yield_to(bridge, "robot_2")


def test_on1_spot_yields_between_driven_replacements_leave_the_movement_budget(
    monkeypatch,
):
    # diag-run15 §2 on-1 robot_3: yields at 182.9, 193.1 and 195.6 s, each
    # followed by an accepted replacement it drove; the third retired it.
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_3", now)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    x = [0.0]
    bridge._route_progress_pose = lambda _frame: {"x": x[0], "y": 0.0}
    for stop in range(1, 4):
        reason = _replace_after(_yield_to_robot_2, bridge, explorer, now, 2 + stop)
        assert f"peer stop {stop} of 6 (not a movement attempt)" in reason
        x[0] += 0.3  # It drives, but less than 1 m in all.
        now[0] += 1.0
        explorer.tick()
    assert explorer.active and explorer.status == "exploring"
    assert explorer.controller_replan_attempts == 0
    assert explorer.consecutive_peer_stops == 3
    bridge.drive.assert_not_called()


def test_on2_three_yields_without_a_controller_failure_are_not_exhausted(
    monkeypatch,
):
    # diag-run15 §2 on-2 robot_0: yields at 96.3, 105.1 and 109.8 s with no
    # 104/105 in the sequence; the third ended as "recovery exhausted".
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_0", now)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    for stop in range(1, 4):
        _replace_after(_yield_to_robot_2, bridge, explorer, now, 2 + stop)
    assert explorer.active and explorer.status == "exploring"
    assert explorer.controller_replan_attempts == 0
    assert explorer.consecutive_peer_stops == 3
    assert explorer.replan_client.call_async.call_count == 3


def test_off3_physical_failure_then_yields_counts_the_failure_once(monkeypatch):
    # diag-run15 §2 off-3 robot_0: a real 105 at 122.9 s, then yields at
    # 144.1 and 160.5 s; the second yield retired it.
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_0", now)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    reason = _replace_after(_fail_physically, bridge, explorer, now, 3)
    assert "peer stop" not in reason
    _replace_after(_yield_to_robot_2, bridge, explorer, now, 4)
    reason = _replace_after(_yield_to_robot_2, bridge, explorer, now, 5)
    assert "peer stop 2 of 6 (not a movement attempt)" in reason
    assert explorer.controller_replan_attempts == 1
    assert explorer.consecutive_peer_stops == 2

    # Physical exhaustion still takes three physical failures in all.
    _replace_after(_fail_physically, bridge, explorer, now, 6)
    assert explorer.controller_replan_attempts == 2
    _fail_physically(bridge)
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "recovery exhausted after 3 failed movement attempts" in explorer.reason
    assert "error_code=105" in explorer.reason


def test_seven_peer_stops_without_progress_block_without_motion(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_3", now)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    for stop in range(1, 7):
        reason = _replace_after(_yield_to_robot_2, bridge, explorer, now, 2 + stop)
        assert f"peer stop {stop} of 6 (not a movement attempt)" in reason
    assert explorer.controller_replan_attempts == 0
    _yield_to(bridge, "robot_2")
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "after 7 peer stops without progress" in explorer.reason
    assert "yielding to peer robot_2" in explorer.reason
    assert "movement attempts" not in explorer.reason
    assert explorer.replan_client.call_async.call_count == 6
    bridge.drive.assert_not_called()
    bridge.cancel_goal.assert_not_called()


def test_peer_stop_budget_is_configurable(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_3", now)
    explorer.peer_yield_max_consecutive = 1
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    reason = _replace_after(_yield_to_robot_2, bridge, explorer, now, 3)
    assert "peer stop 1 of 1 (not a movement attempt)" in reason
    _yield_to(bridge, "robot_2")
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "after 2 peer stops without progress" in explorer.reason


def test_success_resets_the_peer_stop_count(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_3", now)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    for stop in range(1, 3):
        _replace_after(_yield_to_robot_2, bridge, explorer, now, 2 + stop)
    assert explorer.peer_stops_since_success == 2
    bridge.nav_status = "succeeded"
    explorer.tick()
    assert explorer.consecutive_peer_stops == 0
    assert explorer.peer_stops_since_success == 0
    assert explorer.controller_replan_attempts == 0


# ------------------------------------------ progress during a recovery


def _progress_rig(monkeypatch, now):
    """A yielding rig whose robot stands at ``pose`` (x, y), in its plan frame."""
    bridge, explorer = _yielding_rig(monkeypatch, "robot_3", now)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    pose = [0.0, 0.0]
    bridge._route_progress_pose = lambda frame: (
        {"x": pose[0], "y": pose[1]} if frame == explorer.frame else None
    )
    return bridge, explorer, pose


def _progress_logs(bridge):
    return [
        call.args[0]
        for call in bridge.node.get_logger().info.call_args_list
        if "recovery progress" in call.args[0]
    ]


def test_one_metre_of_recovery_progress_resets_only_the_peer_stops(monkeypatch):
    now = [50.0]
    bridge, explorer, pose = _progress_rig(monkeypatch, now)
    _replace_after(_fail_physically, bridge, explorer, now, 3)
    _replace_after(_yield_to_robot_2, bridge, explorer, now, 4)
    _replace_after(_yield_to_robot_2, bridge, explorer, now, 5)
    assert explorer.controller_replan_attempts == 1
    assert explorer.consecutive_peer_stops == 2

    pose[0] = 0.99
    explorer.tick()
    assert explorer.controller_replan_attempts == 1
    assert explorer.consecutive_peer_stops == 2
    assert not _progress_logs(bridge)

    pose[0] = 1.0
    explorer.tick()
    # Physical attempts reset only on a controller success.
    assert explorer.controller_replan_attempts == 1
    assert explorer.consecutive_peer_stops == 0
    assert explorer.active and explorer.status == "exploring"
    (line,) = _progress_logs(bridge)
    assert "1.0 m" in line and "resetting 2 peer stop(s)" in line
    assert "movement attempts unchanged" in line

    # The streak restarts where the robot now stands.
    reason = _replace_after(_yield_to_robot_2, bridge, explorer, now, 6)
    assert "peer stop 1 of 6 (not a movement attempt)" in reason
    pose[0] = 1.5
    explorer.tick()
    assert explorer.consecutive_peer_stops == 1


def test_progress_is_measured_only_while_a_replacement_path_executes(monkeypatch):
    now = [50.0]
    bridge, explorer, pose = _progress_rig(monkeypatch, now)
    _yield_to(bridge, "robot_2")
    explorer.tick()
    assert explorer.consecutive_peer_stops == 1
    # Review r0 #2: displacement while holding (a pose jump, a push) is no
    # progress, also when the pose stays where it jumped to.
    pose[0] = 3.0
    explorer.tick()
    now[0] = explorer.controller_replan_due
    explorer.tick()
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3))
    for _ in range(3):
        explorer.tick()
    assert explorer.consecutive_peer_stops == 1
    assert not _progress_logs(bridge)
    # Only motion driven on the replacement counts.
    pose[0] = 3.99
    explorer.tick()
    assert explorer.consecutive_peer_stops == 1
    pose[0] = 4.0
    explorer.tick()
    assert explorer.consecutive_peer_stops == 0


def test_progress_sums_the_motion_of_executed_stints(monkeypatch):
    now = [50.0]
    bridge, explorer, pose = _progress_rig(monkeypatch, now)
    _replace_after(_yield_to_robot_2, bridge, explorer, now, 3)
    pose[0] = 0.6
    explorer.tick()
    _yield_to(bridge, "robot_2")
    explorer.tick()
    # Localisation moves the standing robot back 1.2 m during the hold.
    pose[0] = -0.6
    now[0] = explorer.controller_replan_due
    explorer.tick()
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=4))
    explorer.tick()
    assert explorer.consecutive_peer_stops == 2
    # Back at x=0, but it has driven 0.6 + 0.6 m on replacement paths.
    pose[0] = 0.0
    explorer.tick()
    assert explorer.consecutive_peer_stops == 0
    (line,) = _progress_logs(bridge)
    assert "1.2 m" in line


def test_many_short_replacement_legs_add_up_to_progress(monkeypatch):
    now = [50.0]
    bridge, explorer, pose = _progress_rig(monkeypatch, now)
    for stamp in range(3, 7):
        _replace_after(_yield_to_robot_2, bridge, explorer, now, stamp)
        pose[0] += 0.3
        explorer.tick()
    # 0.3, 0.6 and 0.9 m after three peer stops; 1.2 m after the fourth.
    assert explorer.consecutive_peer_stops == 0
    assert len(_progress_logs(bridge)) == 1


def test_the_streak_starts_at_its_first_counted_peer_stop(monkeypatch):
    now = [50.0]
    bridge, explorer, pose = _progress_rig(monkeypatch, now)
    # An uncounted turn wait, then a replacement that drives 3 m.
    _replace_after(lambda b: _wait_for(b, "robot_3"), bridge, explorer, now, 3)
    pose[0] = 3.0
    explorer.tick()
    # A yield there begins the counted streak; creeping 0.5 m on is none.
    _replace_after(_yield_to_robot_2, bridge, explorer, now, 4)
    pose[0] = 3.5
    explorer.tick()
    assert explorer.consecutive_peer_stops == 1
    assert not _progress_logs(bridge)
    pose[0] = 4.0
    explorer.tick()
    assert explorer.consecutive_peer_stops == 0


def test_oscillating_yields_are_blocked_at_the_total_peer_stop_cap(monkeypatch):
    # Review r0 #1: yield at x=0, drive to x=1 (progress), yield there, drive
    # back to x=0 (progress), ... never completes a goal.
    now = [50.0]
    bridge, explorer, pose = _progress_rig(monkeypatch, now)
    for stop in range(1, 19):
        _replace_after(_yield_to_robot_2, bridge, explorer, now, 2 + stop)
        pose[0] = 1.0 - pose[0]
        explorer.tick()
        assert explorer.consecutive_peer_stops == 0
        assert explorer.peer_stops_since_success == stop
    assert len(_progress_logs(bridge)) == 18
    _yield_to(bridge, "robot_2")
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "after 19 peer stops since the last goal success" in explorer.reason
    assert "yielding to peer robot_2" in explorer.reason
    assert explorer.replan_client.call_async.call_count == 18
    bridge.drive.assert_not_called()
    bridge.cancel_goal.assert_not_called()


def test_total_peer_stop_cap_is_configurable(monkeypatch):
    now = [50.0]
    bridge, explorer, pose = _progress_rig(monkeypatch, now)
    explorer.peer_yield_max_total = 2
    for stop in (1, 2):
        _replace_after(_yield_to_robot_2, bridge, explorer, now, 2 + stop)
        pose[0] += 1.0
        explorer.tick()
    _yield_to(bridge, "robot_2")
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "after 3 peer stops since the last goal success" in explorer.reason


def _trip(bridge):
    bridge._nav_failure_reason = "tilt 27\u00b0 past the 25\u00b0 limit (roll -27\u00b0, pitch 5\u00b0); replanning"
    bridge.nav_status = "failed"


def _trip_and_retreat(bridge, explorer, now, pose, retreat, *, to):
    """Trip, back out along the track to ``to``, then wait for the plan."""
    _trip(bridge)
    retreat[0] = "active"
    explorer.tick()
    assert explorer.active, explorer.reason
    pose[:] = to
    now[0] += 1.0
    explorer.tick()
    retreat[0] = "succeeded"
    now[0] += 0.2
    explorer.tick()


def _retreat_rig(monkeypatch, now):
    bridge, explorer, pose = _progress_rig(monkeypatch, now)
    retreat = [None]
    bridge.tilt_retreat_status = lambda generation: (
        retreat[0] if generation == explorer.controller_goal_generation else None
    )
    return bridge, explorer, pose, retreat


def test_a_tilt_retreat_is_no_progress_but_driving_back_is(monkeypatch):
    now = [50.0]
    bridge, explorer, pose, retreat = _retreat_rig(monkeypatch, now)
    _replace_after(_yield_to_robot_2, bridge, explorer, now, 3)
    _trip_and_retreat(bridge, explorer, now, pose, retreat, to=[-1.5, 0.0])
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=4))
    assert explorer.controller_replan_attempts == 1
    assert explorer.consecutive_peer_stops == 1
    # 1.5 m from the trip, but the retreat drove no replacement path.
    explorer.tick()
    pose[:] = [-0.6, 0.0]
    explorer.tick()
    assert explorer.consecutive_peer_stops == 1
    assert not _progress_logs(bridge)
    # 1.0 m driven on the replacement, back toward the trip.
    pose[:] = [-0.5, 0.0]
    explorer.tick()
    assert explorer.consecutive_peer_stops == 0
    assert explorer.controller_replan_attempts == 1
    assert len(_progress_logs(bridge)) == 1


def test_trip_retreat_trip_loop_still_exhausts(monkeypatch):
    now = [50.0]
    bridge, explorer, pose, retreat = _retreat_rig(monkeypatch, now)
    for stamp in (3, 4):
        _trip_and_retreat(bridge, explorer, now, pose, retreat, to=[-1.5, 0.0])
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=stamp))
        # The replacement drives back up to the same slope.
        for x in (-1.0, -0.5, -0.1):
            pose[:] = [x, 0.0]
            explorer.tick()
        assert explorer.active and explorer.status == "exploring"
    assert explorer.controller_replan_attempts == 2
    _trip(bridge)
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "recovery exhausted after 3 failed movement attempts" in explorer.reason
    assert not _progress_logs(bridge)


def test_offset_return_after_a_near_limit_retreat_keeps_the_movement_attempts(
    monkeypatch,
):
    # Review r0 #3: a 1.96 m retreat, then a return path through
    # (-0.98, 0.25), 1.011 m from both the trip and the retreat end.
    now = [50.0]
    bridge, explorer, pose, retreat = _retreat_rig(monkeypatch, now)
    for stamp in (3, 4):
        _trip_and_retreat(bridge, explorer, now, pose, retreat, to=[-1.96, 0.0])
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=stamp))
        for xy in ([-1.5, 0.15], [-0.98, 0.25], [-0.5, 0.15], [-0.1, 0.0]):
            pose[:] = xy
            explorer.tick()
        assert explorer.active and explorer.status == "exploring"
        assert explorer.controller_replan_attempts == stamp - 2
    _trip(bridge)
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "recovery exhausted after 3 failed movement attempts" in explorer.reason


def test_peer_yield_with_lost_controller_monitoring_is_terminal(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_3", now)
    bridge._nav_quiet_unknown = True
    bridge._nav_quiet_unknown_generation = explorer.executing_goal_generation
    _yield_to(bridge, "robot_2")
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    explorer.replan_client.call_async.assert_not_called()


# ------------------------------------------ waiting for a peer to depart


def _wait_for(bridge, peer):
    bridge._nav_failure_reason = (
        f"waiting for peer {peer} to depart (departure priority: waiting 4.0 s "
        "more for the higher id to stand still; predicted gap 0.85 m, required "
        "0.91 m, horizon 1.30 s; now 0.85 m, pose age 0.00 s, speed 0.00 m/s)"
    )
    bridge.nav_status = "failed"


def test_priority_wait_holds_then_replans_without_spending_the_budget(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_2", now)
    _wait_for(bridge, "robot_3")
    explorer.tick()

    assert explorer.active and explorer.status == "waiting"
    assert "waiting for peer robot_3 to depart" in explorer.reason
    assert "holding 4.0 s" in explorer.reason
    assert "not counted" in explorer.reason
    now[0] = 53.9
    explorer.tick()
    explorer.replan_client.call_async.assert_not_called()
    now[0] = 54.0
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 0
    assert explorer.peer_priority_waited_s == 4.0
    explorer.terrain_exclusions.record_trip.assert_not_called()
    bridge.drive.assert_not_called()
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3, points=[(0.5, 1.0, 0.0), (1.5, 1.0, 0.0)]))
    assert explorer.status == "exploring"


def test_priority_waits_after_a_spent_budget_still_do_not_block(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_2", now)
    explorer.replan_client.call_async.side_effect = [Future() for _ in range(6)]
    for stamp in (3, 4):  # two physical failures spend the budget
        _fail_physically(bridge)
        explorer.tick()
        now[0] += 4.0
        explorer.tick()
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=stamp))
    assert explorer.controller_replan_attempts == 2
    for stamp in (5, 6):
        _wait_for(bridge, "robot_3")
        explorer.tick()
        assert explorer.active, explorer.reason
        now[0] += 4.0
        explorer.tick()
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=stamp))
    assert explorer.controller_replan_attempts == 2
    assert explorer.status == "exploring"


def test_priority_waiting_beyond_its_cap_counts_as_peer_stops(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_2", now)
    explorer.peer_priority_wait_max_s = 10.0
    explorer.replan_client.call_async.side_effect = [Future() for _ in range(12)]
    stamp = 2
    # Three waits fit the cap; the next six are counted peer stops.
    for expected_peer_stops in (0, 0, 0, 1, 2, 3, 4, 5, 6):
        _wait_for(bridge, "robot_3")
        explorer.tick()
        assert explorer.active
        now[0] += 4.0
        explorer.tick()
        assert explorer.controller_replan_attempts == 0
        assert explorer.consecutive_peer_stops == expected_peer_stops
        stamp += 1
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=stamp))
    assert explorer.peer_priority_waited_s == 12.0
    _wait_for(bridge, "robot_3")
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "after 7 peer stops without progress" in explorer.reason
    assert "waiting for peer robot_3 to depart" in explorer.reason


def test_success_resets_the_priority_waiting(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_2", now)
    _wait_for(bridge, "robot_3")
    explorer.tick()
    now[0] += 4.0
    explorer.tick()
    explorer.pending.set_result(NS(success=True, message=""))
    explorer.on_path(path(stamp=3))
    assert explorer.peer_priority_waited_s == 4.0
    bridge.nav_status = "succeeded"
    explorer.tick()
    assert explorer.peer_priority_waited_s == 0.0


def _explore_priority_waits(monkeypatch, *, hold_s, backoff_s, cap_s):
    """Repeat priority waits in one session; return (waits until blocked,
    explorer, the waiting charged after each wait)."""
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_2", now)
    explorer.peer_yield_hold_s = hold_s
    explorer.controller_replan_backoff_s = backoff_s
    explorer.peer_priority_wait_max_s = cap_s
    explorer.replan_client.call_async.side_effect = [Future() for _ in range(20)]
    charged = []
    for waits in range(1, 20):
        _wait_for(bridge, "robot_3")
        explorer.tick()
        if not explorer.active:
            return waits, explorer, charged
        charged.append(explorer.peer_priority_waited_s)
        now[0] += max(hold_s * 2, backoff_s) + 0.01
        explorer.tick()
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=2 + waits))
    return None, explorer, charged


def test_zero_hold_priority_waits_count_against_the_peer_stop_budget(
    monkeypatch,
):
    """Review r3 P1: no hold and no backoff means no wait at all; such a
    recovery is a counted peer stop (never a physical movement attempt)."""
    waits, explorer, charged = _explore_priority_waits(
        monkeypatch, hold_s=0.0, backoff_s=0.0, cap_s=30.0
    )
    assert waits == 7 and explorer.status == "blocked"
    assert charged == [0.0] * 6
    assert "after 7 peer stops without progress" in explorer.reason


def test_zero_hold_priority_waits_charge_the_backoff_to_the_cap(monkeypatch):
    waits, explorer, charged = _explore_priority_waits(
        monkeypatch, hold_s=0.0, backoff_s=0.25, cap_s=0.5
    )
    # Two 0.25 s waits reach the cap; then six peer stops, then blocked.
    assert waits == 9 and explorer.status == "blocked"
    assert charged == pytest.approx([0.25, 0.5] + [0.5] * 6)
    assert "after 7 peer stops without progress" in explorer.reason


# --------------------------------- a drone route refused before it is flown


def _refuse_beyond_wall(bridge):
    bridge._nav_failure_reason = (
        "route refused before flight: its planned path runs into a wall the "
        "drone has seen 2.5 m along it; replanning"
    )
    bridge.nav_status = "failed"


def test_a_route_refused_before_flight_is_not_a_movement_attempt(monkeypatch):
    """diag-drone3 §1.1: MGG's route 2 ended beyond the hangar wall. The
    drone's backstop refuses such a route unflown; the fresh plan it asks
    for spends none of the three movement attempts."""
    from adapters.exploration import is_unflown_route_refusal

    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_4", now)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    assert is_unflown_route_refusal(bridge_reason := "route refused before flight: x")
    assert not is_unflown_route_refusal("trajectory failed: x; replanning")
    del bridge_reason
    for refusal in range(1, 4):
        reason = _replace_after(_refuse_beyond_wall, bridge, explorer, now, 2 + refusal)
        assert f"refused route {refusal} of 3 (not a movement attempt)" in reason
    assert explorer.controller_replan_attempts == 0
    _refuse_beyond_wall(bridge)
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "after 4 routes refused before flight" in explorer.reason
    bridge.drive.assert_not_called()


def test_a_success_resets_the_refused_routes(monkeypatch):
    now = [50.0]
    bridge, explorer = _yielding_rig(monkeypatch, "robot_4", now)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    _replace_after(_refuse_beyond_wall, bridge, explorer, now, 3)
    _replace_after(_refuse_beyond_wall, bridge, explorer, now, 4)
    assert explorer.unflown_refusals == 2
    bridge.nav_status = "succeeded"
    explorer.tick()
    assert explorer.unflown_refusals == 0


def test_pad_no_path_batches_backoff_alert_and_stop():
    bridge, explorer = rig()
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    explorer.terrain_exclusions.robot_inside_pad.return_value = True
    explorer.no_go_retry_max_windows = 0
    _recovering_without_a_path(
        bridge, explorer, "planner returned no path; retrying automatically in 8.0 s"
    )
    explorer.start_client.call_async.reset_mock()
    explorer.start_client.call_async.return_value = Future()
    explorer.stop_client.call_async.return_value = Future()
    now = time.monotonic()
    explorer.controller_replan_deadline = now - 1
    explorer._drive_controller_replan(now)
    assert explorer.active and explorer.pad_retrying
    assert explorer.pad_retry_pause_until == pytest.approx(now + 10)
    explorer.stop_client.call_async.assert_called_once()
    # A late stopped status/empty path from the internal pause is not operator Stop.
    explorer.on_status(
        NS(
            data=json.dumps(
                {"stamp_ns": 4_000_000_000, "state": "blocked", "reason": "stopped"}
            )
        )
    )
    explorer.on_path(path(stamp=4, points=[]))
    assert explorer.active
    explorer.pending_stop.set_result(NS(success=True))
    explorer._drive_controller_replan(now + 9)
    explorer.start_client.call_async.assert_not_called()
    explorer._drive_controller_replan(now + 10)
    explorer.start_client.call_async.assert_called_once()
    explorer.pending.set_result(NS(success=True))
    assert explorer.awaiting_replan_path
    explorer.stop_client.call_async.return_value = Future()
    explorer.controller_replan_deadline = now + 11
    explorer._drive_controller_replan(now + 11)
    assert explorer.pad_retry_pause_until == pytest.approx(now + 31)
    explorer.stop()
    assert not explorer.active and not explorer.pad_retrying
    explorer._drive_controller_replan(now + 100)
    explorer.start_client.call_async.assert_called_once()


def test_pad_retry_watchdog_also_covers_no_path_at_initial_start():
    bridge, explorer = rig()
    explorer.terrain_exclusions.robot_inside_pad.return_value = True
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    explorer.active = True
    explorer.status = "waiting"
    explorer.reason = "planner returned no path; retrying automatically in 8.0 s"
    explorer.tick()
    assert explorer.controller_replan_generation == explorer.generation
    assert explorer.awaiting_replan_path


def test_pad_retry_alert_clears_when_robot_leaves():
    bridge, explorer = rig()
    explorer.pad_retry_batches = 1
    explorer.terrain_exclusions.robot_inside_pad.return_value = False
    assert explorer.pad_retrying is False


def test_pad_retry_never_restarts_after_unacknowledged_pause_or_new_goal():
    for new_goal in (False, True):
        bridge, explorer = rig()
        explorer.terrain_exclusions.robot_inside_pad.return_value = True
        explorer.terrain_exclusions.robot_inside_zone.return_value = True
        explorer.no_go_retry_max_windows = 0
        _recovering_without_a_path(
            bridge, explorer, "planner returned no path; retrying automatically"
        )
        explorer.start_client.call_async.reset_mock()
        explorer.stop_client.call_async.return_value = Future()
        now = time.monotonic()
        explorer.controller_replan_deadline = now - 1
        explorer._drive_controller_replan(now)
        assert explorer.pad_retry_pause_until is not None
        if new_goal:
            explorer.pending_stop.set_result(NS(success=True))
            bridge._goal_generation += 1
            explorer.terrain_exclusions.robot_inside_pad.return_value = False
        else:
            # The existing service timeout retired a request with no response.
            explorer.pending_stop = None
        explorer._drive_controller_replan(now + 60)
        explorer.start_client.call_async.assert_not_called()
        assert not explorer.active


def test_fresh_waiting_session_has_a_first_path_deadline(monkeypatch):
    bridge, explorer = rig()
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    for now in (20, 40, 69):
        clock[0] = now
        explorer.on_status(
            NS(
                data=json.dumps(
                    {
                        "stamp_ns": 1000000001,
                        "state": "waiting",
                        "reason": "planner returned no path; retrying in 10.0 s",
                    }
                )
            )
        )
        explorer.tick()
        assert explorer.active
    clock[0] = 70.1
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    assert "first path" in explorer.reason


def test_first_path_deadline_uses_drone_configuration_and_status_cannot_extend_it(
    monkeypatch,
):
    from adapters.drone_config import DroneConfig

    bridge, explorer = rig()
    bridge.flight_config = DroneConfig(no_plan_return_s=75)
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    assert explorer.first_path_deadline == 85
    clock[0] = 84
    explorer.on_status(
        NS(data=json.dumps({"stamp_ns": 1000000001, "state": "waiting"}))
    )
    explorer.tick()
    assert explorer.active and explorer.first_path_deadline == 85
    clock[0] = 85
    explorer.tick()
    assert not explorer.active


def test_first_path_deadline_yields_to_pad_recovery_through_tick(monkeypatch):
    bridge, explorer = rig()
    now = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: now[0])
    explorer.terrain_exclusions.robot_inside_pad.return_value = True
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    explorer.start_client.call_async.side_effect = lambda _: Future()
    explorer.stop_client.call_async.side_effect = lambda _: Future()
    explorer.start()
    explorer.pending.set_result(NS(success=True))
    explorer.status = "waiting"
    explorer.reason = "planner returned no path; retrying in 10.0 s"
    explorer.tick()
    # Tick the real deadline path, including all four increasing pad pauses.
    for batch, pause_s in enumerate((10, 20, 40, 60), 1):
        for _ in range(explorer.no_go_retry_max_windows + 1):
            now[0] = explorer.controller_replan_deadline
            explorer.tick()
            assert explorer.active
        assert explorer.pad_retry_batches == batch
        assert explorer.pad_retry_pause_until == now[0] + pause_s
        explorer.pending_stop.set_result(NS(success=True))
        now[0] += pause_s
        explorer.tick()
        assert explorer.active and explorer.pad_retry_pause_until is None
        explorer.pending.set_result(NS(success=True))
    assert now[0] > 600


def test_scouting_expiry_interrupts_no_path_backoff_and_extends_recovery(monkeypatch):
    bridge, explorer = rig()
    explorer.active = True
    explorer.generation = 7
    explorer.controller_replan_generation = 7
    explorer.controller_goal_generation = bridge._goal_generation
    explorer.controller_replan_deadline = 63.3
    explorer.controller_replan_due = math.inf
    explorer.awaiting_replan_path = True
    bridge.robot_type = "drone"
    bridge._scouting_exclusions = NS(replan_state=lambda: (3, 75.0))
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: 60.2)
    explorer._scouting_exclusions_tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_deadline == 75.0
    explorer._scouting_exclusions_tick()
    explorer.replan_client.call_async.assert_called_once()


def test_scouting_change_cannot_restart_an_operator_stopped_session():
    bridge, explorer = rig()
    bridge.robot_type = "drone"
    bridge._scouting_exclusions = NS(replan_state=lambda: (3, 75.0))
    explorer._scouting_exclusions_tick()
    explorer.replan_client.call_async.assert_not_called()


def test_scouting_change_respects_pad_pause_and_counts_after_resume(monkeypatch):
    bridge, explorer = rig()
    explorer.active = True
    explorer.generation = explorer.controller_replan_generation = 7
    explorer.controller_goal_generation = bridge._goal_generation
    explorer.controller_replan_deadline = 75
    explorer.controller_replan_due = math.inf
    explorer.awaiting_replan_path = True
    explorer.pad_retry_pause_until = 70
    bridge.robot_type = "drone"
    bridge._scouting_exclusions = NS(replan_state=lambda: (3, 75.0))
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: 60.2)
    explorer._scouting_exclusions_tick()
    explorer.replan_client.call_async.assert_not_called()
    explorer.pad_retry_pause_until = None
    explorer._drive_controller_replan(71)
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 1


@pytest.mark.parametrize("rise,grade", [(0.215, 0.731), (0.169, 0.601)])
def test_robot_0_logged_ramp_pair_is_left_to_mgg_terrain_authority(rise, grade):
    # diag-ground11 sim log 1680/2392: only rise and angle survived, not XYZ.
    run = rise / math.tan(grade)
    assert 0.239 < run < 0.247
    assert planner_path(path(points=[(0, 0, 0), (run, 0, rise)]), "map", 0.15)

    assert rise > 0.15 and grade > math.radians(27)  # MGG also refuses it.


@pytest.mark.parametrize("trigger", ["timeout", "planning_blocked"])
def test_stationary_no_plan_recovers_and_alerts(monkeypatch, trigger):
    bridge, explorer = rig()
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    bridge._route_progress_pose.return_value = {"x": 1.0, "y": 2.0, "yaw": 0.0}
    bridge.robot_type = "bunker"
    explorer.scouting_exclusions = Mock()
    bridge.begin_zone_escape.return_value = True
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    explorer.tick()
    if trigger == "timeout":
        clock[0] = 70.1
        explorer.tick()
    else:
        explorer.on_status(
            NS(data=json.dumps({"stamp_ns": 2000000000, "state": trigger}))
        )
    assert explorer.active
    explorer.scouting_exclusions.record_failed_site.assert_called_once()
    bridge.begin_zone_escape.assert_called_once_with(bridge._goal_generation)
    assert "planner blocked" in bridge._nav_failure_reason.lower()
    assert explorer.controller_replan_generation == explorer.generation


@pytest.mark.parametrize("change", ["path", "motion", "operator", "stop", "drone"])
def test_no_plan_watchdog_does_not_recover_new_work(monkeypatch, change):
    bridge, explorer = rig()
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    bridge._route_progress_pose.return_value = {"x": 1.0, "y": 2.0, "yaw": 0.0}
    explorer.scouting_exclusions = Mock()
    bridge.robot_type = "bunker"
    _start_with_path(explorer)
    bridge.nav_status = "succeeded"
    explorer.tick()
    explorer.replan_client.call_async.return_value.set_result(NS(success=True))
    clock[0] = 65.0
    if change == "path":
        explorer.on_path(path(stamp=3))
    elif change == "motion":
        bridge._route_progress_pose.return_value = {"x": 2.0, "y": 2.0, "yaw": 0.0}
    elif change == "operator":
        bridge._goal_generation += 1
    elif change == "stop":
        explorer.stop()
    else:
        bridge.robot_type = "drone"
    explorer.tick()
    clock[0] = 70.1
    explorer.tick()
    bridge.begin_zone_escape.assert_not_called()
    explorer.scouting_exclusions.record_failed_site.assert_not_called()


@pytest.mark.parametrize("malformed", ["frame", "stamp", "quaternion"])
def test_malformed_path_still_stops_without_replanning(malformed):
    bridge, explorer = rig()
    explorer.start()
    source = path()
    if malformed == "frame":
        source.header.frame_id = "wrong"
    elif malformed == "stamp":
        source.header.stamp.nanosec = 1_000_000_000
    else:
        source.poses[0].pose.orientation.x = math.sin(0.1)
        source.poses[0].pose.orientation.w = math.cos(0.1)
    explorer.on_path(source)
    assert not explorer.active
    explorer.replan_client.call_async.assert_not_called()


def test_initial_plan_wait_never_cancels_a_new_operator_goal(monkeypatch):
    bridge, explorer = rig()
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    bridge._route_progress_pose.return_value = {"x": 1.0, "y": 2.0}
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    bridge._goal_generation += 1
    bridge.cancel_goal.reset_mock()
    clock[0] = 70.1
    explorer.tick()
    assert not explorer.active
    assert explorer.status == "stopped"
    bridge.cancel_goal.assert_not_called()
    bridge.begin_zone_escape.assert_not_called()


def test_blocked_planner_recovery_is_movement_budget_bounded(monkeypatch):
    bridge, explorer = rig()
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    bridge._route_progress_pose.return_value = {"x": 1.0, "y": 2.0}
    bridge.begin_zone_escape.return_value = False  # No safe track; never invent one.
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    report = NS(
        data=json.dumps({"stamp_ns": 2_000_000_000, "state": "planning_blocked"})
    )
    for attempt in range(explorer.controller_replan_max_attempts):
        explorer.on_status(report)
        explorer.on_status(report)  # A latched duplicate is not another attempt.
        assert bridge.begin_zone_escape.call_count == attempt + 1
        explorer.replan_client.call_async.return_value = Future()
        explorer.tick()
        explorer.replan_client.call_async.return_value.set_result(NS(success=True))
        assert explorer.controller_replan_attempts == attempt + 1
    explorer.on_status(report)
    assert not explorer.active and explorer.status == "blocked"
    assert "exploration is blocked" in explorer.reason
    assert (
        bridge.begin_zone_escape.call_count == explorer.controller_replan_max_attempts
    )


def test_path_racing_planner_backout_is_not_executed_from_stale_pose():
    bridge, explorer = rig()
    bridge._route_progress_pose.return_value = {"x": 1.0, "y": 2.0}
    bridge.begin_zone_escape.return_value = True
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    explorer.on_status(
        NS(data=json.dumps({"stamp_ns": 2_000_000_000, "state": "planning_blocked"}))
    )
    bridge.tilt_retreat_status.return_value = "active"
    explorer.on_path(path(stamp=2))
    explorer.tick()
    bridge.follow_path.assert_not_called()
    explorer.replan_client.call_async.assert_not_called()
    bridge.tilt_retreat_status.return_value = None
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    explorer.on_path(path(stamp=2))
    bridge.follow_path.assert_not_called()
    explorer.on_path(path(stamp=3))
    bridge.follow_path.assert_called_once()


@pytest.mark.parametrize("answer", ["planning_blocked"])
def test_replan_answer_before_trigger_ack_preserves_scheduled_recovery(answer):
    bridge, explorer = rig()
    bridge._route_progress_pose.return_value = {"x": 1.0, "y": 2.0}
    bridge.begin_zone_escape.return_value = False
    _start_with_path(explorer)
    bridge.nav_status = "failed"
    explorer.tick()
    first_request = explorer.replan_client.call_async.return_value
    assert explorer.controller_replan_attempts == 1
    if answer == "segment":
        explorer.on_path(path(stamp=3, points=[(0, 0, 0), (0.1, 0, 0.2)]))
    else:
        explorer.on_status(
            NS(
                data=json.dumps(
                    {"stamp_ns": 3_000_000_000, "state": "planning_blocked"}
                )
            )
        )
    first_request.set_result(NS(success=True))
    assert not explorer.awaiting_replan_path
    explorer.replan_client.call_async.return_value = Future()
    explorer.tick()
    assert explorer.controller_replan_attempts == 2
    assert explorer.replan_client.call_async.call_count == 2


def test_blocked_planner_alert_survives_exhausted_movement_budget():
    bridge, explorer = rig()
    bridge._route_progress_pose.return_value = {"x": 1.0, "y": 2.0}
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    explorer.controller_replan_generation = explorer.generation
    explorer.controller_goal_generation = bridge._goal_generation
    explorer.controller_replan_attempts = explorer.controller_replan_max_attempts
    explorer.on_status(
        NS(data=json.dumps({"stamp_ns": 2_000_000_000, "state": "planning_blocked"}))
    )
    assert not explorer.active and explorer.status == "blocked"
    assert bridge.nav_status == "failed"
    assert "planner blocked" in bridge._nav_failure_reason.lower()
    bridge.begin_zone_escape.assert_not_called()


@pytest.mark.parametrize("robot_type", ["bunker", "drone"])
def test_teleop_nudge_pauses_session_then_replans_after_quiet(monkeypatch, robot_type):
    bridge, explorer = rig()
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    bridge.robot_type = robot_type
    bridge.drives_vertically = robot_type == "drone"
    bridge._teleop_in_progress.return_value = False
    bridge.exploration = explorer
    bridge.goal_exploration = None

    def drive(*_args):
        bridge._goal_generation += 1

    bridge.drive.side_effect = drive
    bridge.coordinator = None
    explorer.coordinator = Coordinator()
    _start_with_path(explorer)
    explorer.stop_client.call_async.return_value.set_result(NS(success=True))

    def send_drive(packet):
        async def dispatch():
            await dispatch_command(bridge, packet, asyncio.get_running_loop())

        asyncio.run(dispatch())

    generation = explorer.generation
    attempts = explorer.controller_replan_attempts
    send_drive({"type": "drive", "linear": 0.2})
    assert explorer.active and explorer.status == "paused_teleop"
    assert explorer.generation == generation
    assert explorer.executing_plan is None
    assert not explorer.coordinator.releases
    explorer.on_path(path(stamp=4))
    bridge.follow_path.assert_called_once()
    bridge._teleop_in_progress.return_value = True
    clock[0] = 100
    explorer.tick()
    assert explorer.controller_replan_attempts == attempts
    explorer.replan_client.call_async.assert_not_called()
    send_drive({"type": "drive", "linear": 0})
    bridge._teleop_in_progress.return_value = False
    clock[0] = 102.9
    explorer.tick()
    explorer.replan_client.call_async.assert_not_called()
    explorer.start_client.call_async.return_value = Future()
    clock[0] = 103.1
    bridge.node.get_clock().now().nanoseconds = 5_000_000_000
    explorer.tick()
    assert explorer.active and explorer.status == "waiting"
    assert explorer.start_client.call_async.call_count == 2
    assert explorer.controller_replan_attempts == attempts
    explorer.on_path(path(stamp=4))  # Before the resume request.
    bridge.follow_path.assert_called_once()
    explorer.on_path(path(stamp=6))
    assert bridge.follow_path.call_count == 2


@pytest.mark.parametrize("command", ["stop", "cancel_goal", "plan_objective"])
def test_teleop_pause_followed_by_stop_never_resumes(monkeypatch, command):
    bridge, explorer = rig()
    bridge.exploration = explorer
    bridge.goal_exploration = None
    bridge._teleop_in_progress.return_value = False
    _start_with_path(explorer)

    async def commands():
        loop = asyncio.get_running_loop()
        await dispatch_command(bridge, {"type": "drive", "linear": 0.2}, loop)
        assert explorer.active and explorer.status == "paused_teleop"
        await dispatch_command(bridge, {"type": command}, loop)

    asyncio.run(commands())
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: 10000)
    explorer.tick()
    assert not explorer.active
    explorer.replan_client.call_async.assert_not_called()


def test_mgg_terrain_authority_accepts_old_adapter_rejected_ramp():
    bridge, explorer = rig()
    explorer.start()
    explorer.start_client.call_async.return_value.set_result(NS(success=True))
    # Matches MGG's FifteenCentimeterCellRampCertifiesEverySentPair:
    # each 0.15 m step meets MGG's 0.15 m cap. The old adapter's 0.10 m
    # cap plus 30-degree inclination check rejected these same pairs.
    explorer.planar_tolerance_m = 0.10
    points = [(0.05 + 0.2 * i, 0.05, 0.5 + 0.15 * i) for i in range(6)]
    explorer.on_path(path(stamp=3, points=points))
    bridge.follow_path.assert_called_once()
    sent = bridge.follow_path.call_args.args[0]
    assert [(p.x, p.y, p.z) for p in sent.poses] == points
    assert explorer.active and explorer.controller_replan_attempts == 0


def test_teleop_pause_waits_for_planner_fence_and_configured_quiet(monkeypatch):
    bridge, explorer = rig()
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    bridge._teleop_in_progress.return_value = False
    explorer.teleop_resume_quiet_s = 5
    explorer.start()
    old = explorer.pending
    explorer.pause_for_teleop()
    clock[0] = 15.1
    explorer.tick()
    assert explorer.teleop_paused
    explorer.stop_client.call_async.return_value.set_result(NS(success=True))
    old.set_result(NS(success=False, message="cancelled by pause"))
    assert explorer.active
    explorer.start_client.call_async.return_value = Future()
    explorer.tick()
    assert not explorer.teleop_paused and explorer.active
    assert explorer.start_client.call_async.call_count == 2
    assert explorer.controller_replan_attempts == 0


@pytest.mark.parametrize(
    "bad", ["frame", "stamp", "quaternion", "finite", "pose_frame"]
)
def test_mgg_terrain_authority_still_stops_malformed_paths(bad):
    bridge, explorer = rig()
    explorer.start()
    msg = path()
    if bad == "frame":
        msg.header.frame_id = "other"
    elif bad == "stamp":
        msg.header.stamp.nanosec = 1_000_000_000
    elif bad == "quaternion":
        msg.poses[0].pose.orientation.w = 0
    elif bad == "finite":
        msg.poses[0].pose.position.z = math.nan
    else:
        msg.poses[0].header.frame_id = "other"
    explorer.on_path(msg)
    assert not explorer.active
    bridge.follow_path.assert_not_called()


def test_teleop_pause_wins_path_admission_race():
    bridge, explorer = rig()
    explorer.start()
    original = bridge.follow_path.side_effect

    def submit(plan, *, expected_generation=None):
        explorer.pause_for_teleop()
        bridge._goal_generation += 1  # teleop drive supersedes the old claim
        explorer.note_teleop_packet()
        return original(plan, expected_generation=expected_generation)

    bridge.follow_path.side_effect = submit
    explorer.on_path(path())
    assert explorer.active and explorer.teleop_paused
    assert explorer.executing_plan is None
    assert explorer.controller_replan_attempts == 0


def test_teleop_deadman_goal_generation_change_still_resumes(monkeypatch):
    bridge, explorer = rig()
    clock = [10.0]
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: clock[0])
    bridge._teleop_in_progress.return_value = True
    bridge.operator_generation = 1
    _start_with_path(explorer)
    explorer.pause_for_teleop()
    explorer.note_teleop_packet()
    explorer.stop_client.call_async.return_value.set_result(NS(success=True))
    explorer.start_client.call_async.return_value = Future()
    # Hardware/drone deadmen call drive(0), which cancels navigation again.
    bridge._goal_generation += 1
    bridge.nav_status = "idle"
    bridge._teleop_in_progress.return_value = False
    clock[0] = 13.1
    explorer.tick()
    assert explorer.active and not explorer.teleop_paused
    assert explorer.start_client.call_async.call_count == 2
    assert explorer.controller_replan_attempts == 0


def test_queued_pause_tick_cannot_cancel_a_new_explicit_session():
    bridge, explorer = rig()
    _start_with_path(explorer)
    explorer.pause_for_teleop()
    explorer.stop_client.call_async.return_value.set_result(NS(success=True))
    explorer.stop()
    explorer.start_client.call_async.return_value = Future()
    explorer.start()
    generation = explorer.generation
    # The old paused tick waited for the goal lock until after Stop/Explore.
    explorer._tick_teleop_pause(time.monotonic() + 100)
    assert explorer.active and not explorer.teleop_paused
    assert explorer.generation == generation
    assert not explorer.pending.done()


SELECTOR_KINDS = {"selector_cycle", "selector_status", "selector_request", "handover"}


def selector_event_rig(monkeypatch):
    bridge, explorer = rig()
    explorer.identified = True
    monkeypatch.setitem(
        sys.modules, "mgg_msgs.srv", NS(PciIdentifiedTrigger=NS(Request=NS))
    )
    explorer.start()
    message = path(points=[(0, 0, 1), (3, 0, 2), (3, 4, 2)])
    message.session_id = explorer.session_id
    message.request_id = next(iter(explorer._issued_requests))
    message.goal_id = 712
    return bridge, explorer, message


def test_selector_native_evidence(monkeypatch):
    from adapters.exploration_telemetry import capture_events, validate_event

    bridge, explorer, message = selector_event_rig(monkeypatch)
    length = sum(
        math.dist(
            (a.pose.position.x, a.pose.position.y, a.pose.position.z),
            (b.pose.position.x, b.pose.position.y, b.pose.position.z),
        )
        for a, b in zip(message.poses, message.poses[1:])
    )
    with capture_events() as events:
        explorer.on_identified_path(message)
        bridge.nav_status = "succeeded"
        explorer.tick()
    assert {e["kind"] for e in events} >= {"handover"}
    assert all(validate_event(e) for e in events)
    handovers = [e["payload"] for e in events if e["kind"] == "handover"]
    assert [h["phase"] for h in handovers] == ["started", "reached"]
    assert all(h["goal_id"] == message.goal_id for h in handovers)
    assert all(h["session_id"] == message.session_id for h in handovers)
    assert all(h["route_length_m"] == pytest.approx(length) for h in handovers)


def test_selector_v2_drone_has_no_goal_kind(monkeypatch):
    from adapters.exploration_telemetry import capture_events

    _, explorer, message = selector_event_rig(monkeypatch)
    with capture_events() as events:
        explorer.on_identified_path(message)
        explorer.stop()
    assert events
    assert not [e for e in events if e["kind"] == "goal"]
    assert [e["payload"]["phase"] for e in events] == ["started", "cancelled"]


def test_selector_legacy_no_native_events():
    from adapters.exploration_telemetry import capture_events

    bridge, explorer = rig()
    explorer.start()
    with capture_events() as events:
        explorer.on_path(path())
        bridge.nav_status = "succeeded"
        explorer.tick()
    assert [e["payload"]["phase"] for e in events] == ["started", "reached"]
    assert not [e for e in events if e["kind"] in SELECTOR_KINDS]


def test_selector_native_failure_preserves_accepted_identity(monkeypatch):
    from adapters.exploration_telemetry import capture_events, validate_event

    bridge, explorer, message = selector_event_rig(monkeypatch)
    with capture_events() as events:
        explorer.on_identified_path(message)
        # Neither an old session nor an unsolicited newer path may relabel
        # the executing route's terminal evidence.
        ignored = path(stamp=3)
        ignored.session_id = message.session_id
        ignored.request_id = message.request_id
        ignored.goal_id = 999
        explorer.on_identified_path(ignored)
        ignored.session_id = "old-session"
        explorer.on_identified_path(ignored)
        bridge.nav_status = "failed"
        explorer.tick()
    assert all(validate_event(e) for e in events)
    assert [e["payload"]["phase"] for e in events] == ["started", "failed"]
    assert all(e["payload"]["goal_id"] == message.goal_id for e in events)


def test_selector_native_continuation_identity(monkeypatch):
    from adapters.exploration import Lookahead
    from adapters.exploration_telemetry import capture_events, validate_event

    bridge, explorer, message = selector_event_rig(monkeypatch)
    with capture_events() as events:
        explorer.on_identified_path(message)
        next_message = path(stamp=3)
        next_message.session_id = message.session_id
        next_message.request_id = "2"
        next_message.goal_id = 713
        plan = planner_path(next_message, explorer.frame)
        lookahead = Lookahead(object(), explorer.executing_goal_generation)
        # Refusal leaves the outgoing route's evidence untouched.
        bridge.follow_path.side_effect = lambda *args, **kwargs: False
        explorer._hand_over(plan, explorer.generation, lookahead)
        assert len(events) == 1
        bridge.follow_path.side_effect = lambda *args, **kwargs: bridge._goal_generation
        explorer._hand_over(plan, explorer.generation, lookahead)
        bridge.nav_status = "succeeded"
        explorer.tick()
    assert all(validate_event(e) for e in events)
    assert [(e["payload"]["goal_id"], e["payload"]["phase"]) for e in events] == [
        (712, "started"),
        (712, "cancelled"),
        (713, "started"),
        (713, "reached"),
    ]
