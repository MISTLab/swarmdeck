"""Session, request and terminal boundaries of the production local executor."""

from concurrent.futures import Future
from types import ModuleType, SimpleNamespace as NS
import sys
import math
import threading
import time
from unittest.mock import Mock

import pytest

from adapters.test.test_local_path import message
from adapters.local_events import EventWriter
from adapters.local_execution import LocalPathExecutor
from adapters.navigation_result import DISCARDED_GOAL


class Request:
    IDLE, EXPLORE, FOLLOW_ROUTE = range(3)

    def __init__(self):
        self.goal = NS(x=0.0, y=0.0, z=0.0)
        self.route = []


class Feedback:
    def __init__(self):
        self.header = NS(frame_id="", stamp=None)


@pytest.fixture
def local_rig(monkeypatch):
    for name in (
        "mgg_msgs",
        "mgg_msgs.srv",
        "mgg_msgs.msg",
        "rclpy",
        "rclpy.qos",
        "geometry_msgs",
        "geometry_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    sys.modules["mgg_msgs.srv"].SetLocalPlannerMode = NS(Request=Request)
    msgs = sys.modules["mgg_msgs.msg"]
    for name in (
        "LocalPath",
        "LocalPlannerStatus",
        "LocalPathInvalidation",
        "GlobalGuidance",
    ):
        setattr(msgs, name, type(name, (), {}))
    msgs.LocalPathFeedback = Feedback
    from adapters.test.test_local_motion_fence import Twist

    sys.modules["geometry_msgs.msg"].Point = lambda **kw: NS(**kw)
    sys.modules["geometry_msgs.msg"].Twist = Twist
    sys.modules["rclpy.qos"].QoSProfile = lambda **kw: NS(**kw)
    sys.modules["rclpy.qos"].DurabilityPolicy = NS(TRANSIENT_LOCAL=1)
    bridge = NS(
        id="robot_0",
        cfg={},
        navigation_frame="odom",
        robot_type="bunker",
        _goal_lock=threading.RLock(),
        _goal_generation=3,
        node=Mock(),
        nav_status="active",
        _local_fence=None,
        local_motion_fence_watchdog=Mock(),
        splice_path=Mock(return_value=3),
        fence_local_motion=Mock(),
        cancel_goal=Mock(return_value=3),
        _local_motion_sample=Mock(return_value=((0.0, 0.0), 0.0, 0.0)),
        set_nav_status_if_current=Mock(return_value=True),
        set_goal_pending_if_current=Mock(return_value=True),
    )

    def set_status(generation, status):
        if generation != bridge._goal_generation:
            return False
        bridge.nav_status = status
        return True

    def cancel():
        executor = getattr(bridge, "local_executor", None)
        if executor is not None:
            executor.end("cancelled")
        bridge._goal_generation += 1
        bridge.nav_status = "cancelled"
        bridge.goal, bridge.planned_path = None, []
        return bridge._goal_generation

    bridge.set_nav_status_if_current.side_effect = set_status
    bridge.set_goal_pending_if_current.side_effect = lambda g: set_status(g, "active")
    bridge.cancel_goal.side_effect = cancel
    bridge.splice_path.side_effect = lambda path, generation: generation
    clients = []

    def client(*args):
        c = Mock()
        c.service_is_ready.return_value = True
        c.requests, c.futures = [], []

        def call(req):
            f = Future()
            c.requests.append(req)
            c.futures.append(f)
            return f

        c.call_async.side_effect = call
        clients.append(c)
        return c

    bridge.node.create_client.side_effect = client
    executor = LocalPathExecutor(bridge)
    # Its own writer, drained at teardown: emissions capture from every
    # thread, so no queued event may outlive the test that queued it.
    writers = [EventWriter()]
    executor.events = writers[0]
    bridge.local_executor = executor
    yield bridge, executor, clients
    if executor.events not in writers:  # A test installed its own.
        writers.append(executor.events)
    for writer in writers:
        assert writer.flush(), "local events still queued at teardown"


def accept(clients):
    for c in clients:
        if not c.futures[-1].done():
            c.futures[-1].set_result(NS(accepted=True, epoch=1, reason="accepted"))


def begin(rig, mode="FOLLOW_ROUTE", goal=None):
    bridge, executor, clients = rig
    session = executor.begin(
        mode, 3, goal=goal or {"x": 8.0, "y": 0.0, "frame_id": "map"}, tolerance_m=0.3
    )
    accept(clients)
    return session


def wire(executor, **kwargs):
    msg = message(session=executor.session_id, **kwargs)
    msg.request_id = executor.request_id
    return msg


def status(executor, cycle, value="no_local_target"):
    return NS(
        session_id=executor.session_id,
        request_id=executor.request_id,
        status=value,
        reason="checked",
        map_revision=11,
        stamp=NS(sec=cycle, nanosec=0),
    )


def test_request_ids_fresh_and_shared(local_rig):
    _, executor, clients = local_rig
    begin(local_rig)
    first = clients[0].requests[-1]
    assert first.request_id == clients[1].requests[-1].request_id
    assert first.session_id == clients[1].requests[-1].session_id
    assert first.frame_id == "map"
    begin(local_rig)
    second = clients[0].requests[-1]
    assert second.request_id != first.request_id
    assert second.session_id != first.session_id


def test_stop_restart_objective_delayed_outputs(local_rig):
    bridge, executor, clients = local_rig
    begin(local_rig, "EXPLORE")
    old_path, old_status = wire(executor), status(executor, 1)
    executor.end("stop")
    begin(local_rig, "EXPLORE")
    restarted_path, restarted_status = wire(executor), status(executor, 2)
    executor.end("new objective")
    new_session = begin(local_rig)
    for delayed in (old_path, restarted_path):
        executor.on_local_path(delayed)
    for delayed in (old_status, restarted_status):
        executor.on_status(delayed)
    assert clients[0].requests[-1].session_id == new_session
    assert bridge.splice_path.call_count == 0
    assert executor.last_status is None
    executor.on_local_path(wire(executor))
    assert bridge.splice_path.call_count == 1


def test_outputs_wait_for_both_acceptances(local_rig):
    bridge, executor, clients = local_rig
    executor.begin("EXPLORE", 3)
    msg = wire(executor)
    clients[0].futures[-1].set_result(NS(accepted=True, epoch=1))
    executor.on_local_path(msg)
    executor.on_status(status(executor, 1))
    assert not bridge.splice_path.called and executor.last_status is None
    clients[1].futures[-1].set_result(NS(accepted=True, epoch=1))
    executor.on_local_path(msg)
    assert bridge.splice_path.called


def test_mode_rejection_and_delayed_acceptance_cannot_restart(local_rig):
    bridge, executor, clients = local_rig
    executor.begin("EXPLORE", 3)
    old = [c.futures[-1] for c in clients]
    old[0].set_result(NS(accepted=False, reason="unavailable"))
    assert not executor.active
    old[1].set_result(NS(accepted=True, epoch=1))
    assert not executor.active
    assert bridge.fence_local_motion.called
    bridge.set_nav_status_if_current.assert_called_with(3, "failed")
    assert "unavailable" in bridge._nav_failure_reason


def test_ordinary_objective_completion(local_rig):
    bridge, executor, clients = local_rig
    begin(local_rig)
    reached = Mock()
    executor.on_route_reached = reached
    executor.on_local_path(wire(executor))
    executor.controller_finished("succeeded", "")
    assert not reached.called and executor.active
    accept(clients)
    terminal = wire(executor, sequence=6)
    terminal.reaches_goal = True
    executor.on_local_path(terminal)
    executor.controller_finished("succeeded", "")
    assert reached.call_count == 1 and not executor.active
    begin(local_rig, goal={"x": 0.0, "y": 0.0, "frame_id": "odom"})
    stationary = wire(executor, points=[0], prefix=1, commit=0.0)
    stationary.reaches_goal = True
    executor.on_local_path(stationary)
    assert reached.call_count == 2 and not executor.active


def test_stationary_terminal_rechecks_tolerance(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig)
    msg = wire(executor, points=[8], prefix=1, commit=0.0)
    msg.reaches_goal = True
    executor.on_route_reached = Mock()
    executor.on_local_path(msg)
    assert not executor.on_route_reached.called
    assert not bridge.splice_path.called
    assert executor.active


def test_deadline_and_invalidation_are_counted_once(local_rig):
    bridge, executor, clients = local_rig
    begin(local_rig)
    executor.on_local_path(wire(executor))
    fence = bridge._local_fence
    fence.missed_count += 1
    executor.tick(executor.last_activity + 1)
    executor.tick(executor.last_activity + 2)
    invalid = NS(
        session_id=executor.session_id,
        epoch=1,
        sequence_id=5,
        map_revision=12,
        reason="obstacle",
    )
    executor.on_invalidation(invalid)
    executor.on_invalidation(invalid)
    assert executor.misses == executor.breaks == 1
    assert clients[0].requests[-1].request_id == clients[1].requests[-1].request_id
    assert bridge.fence_local_motion.called


def test_feedback_bounds_and_idle_timeout(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig)
    msg = wire(executor)
    executor.on_local_path(msg)
    bridge._local_fence.arm(executor.session_id, executor.path)
    now = executor.last_activity
    executor.tick(now + 0.2)
    feedback = executor.feedback_publisher.publish.call_args.args[0]
    assert feedback.session_id == executor.session_id and feedback.sequence_id == 5
    assert feedback.deceleration_mps2 > 0 and feedback.latency_s >= 0.2
    for second in range(1, 122):  # Seen pass, a second at a time.
        executor.tick(now + 0.2 + second)
    assert not executor.active and "120" in executor.reason


def test_generation_loss_drops_path_synchronously(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig)
    bridge._goal_generation += 1
    executor.on_local_path(wire(executor))
    assert not bridge.splice_path.called


def test_only_current_controller_sequence_can_complete(local_rig):
    from adapters.local_execution import local_controller_result

    bridge, executor, _ = local_rig
    begin(local_rig)
    msg = wire(executor)
    executor.on_local_path(msg)
    old = executor.path
    bridge._local_fence.arm(executor.session_id, old)
    terminal = wire(executor, sequence=6, kind=1, parent=5)
    terminal.reaches_goal = True
    executor.on_local_path(terminal)
    executor.on_route_reached = Mock()
    result = Future()
    result.set_result(NS(status=4))
    assert local_controller_result(bridge, result)
    assert not executor.on_route_reached.called
    bridge._local_fence.arm(executor.session_id, executor.path)
    assert local_controller_result(bridge, result)
    assert executor.on_route_reached.call_count == 1


def test_old_mode_responses_and_request_status_are_ignored(local_rig):
    bridge, executor, clients = local_rig
    executor.begin("EXPLORE", 3)
    old_futures = [c.futures[-1] for c in clients]
    old_status = status(executor, 99)
    begin(local_rig)
    for future in old_futures:
        future.set_result(NS(accepted=False, reason="old refusal"))
    executor.on_status(old_status)
    assert executor.active and executor.last_status is None
    executor.on_local_path(wire(executor))
    assert bridge.splice_path.called


def test_end_retires_identity_before_physical_cancel(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig)

    def check(reason):
        assert not executor.active and executor.session_id is None

    bridge.fence_local_motion.side_effect = check
    executor.end("teleop")


def test_local_status_does_not_extend_idle_deadline(local_rig):
    _, executor, _ = local_rig
    begin(local_rig)
    initial = executor.last_activity
    for i in range(1, 122):
        executor.on_status(status(executor, i, "waiting_for_map"))
        executor.tick(initial + i)
    assert not executor.active


def test_simulated_motion_clock_controls_only_inactivity(local_rig):
    bridge, executor, _ = local_rig
    logical = [100.0]
    bridge._local_motion_clock = lambda: logical[0]
    begin(local_rig)
    wall = 1000.0
    executor.tick(wall + 1000.0)  # A leap of the wall clock means nothing.
    assert executor.active
    for _ in range(119):
        logical[0] += 1.0
        executor.tick(wall + 1001.0)
    assert executor.active
    logical[0] += 1.0
    executor.tick(wall + 1002.0)
    assert not executor.active and executor.reason == "local execution idle for 120 s"


@pytest.mark.parametrize("leap", [125.0, 313.0, -60.0])
def test_a_stall_or_a_clock_jump_is_not_idleness(local_rig, leap):
    """fleet6-integ3-r1, 1525.0 s: five robots failed "idle for 120 s" in the
    same instant, the drone among them in flight. Their ticks had not run
    for two minutes; the first one back took the whole gap for standing."""
    bridge, executor, _ = local_rig
    logical = [100.0]
    bridge._local_motion_clock = lambda: logical[0]
    begin(local_rig)
    bridge._local_motion_sample.return_value = None  # No fresh pose either.
    for _ in range(50):  # Ten seconds, seen.
        logical[0] += 0.2
        executor.tick(0.0)
    logical[0] += leap  # No tick meanwhile, or the clock itself leapt or reset.
    executor.tick(0.0)
    assert executor.active
    # Standing for what is left of the 120 s that were seen still ends it.
    for _ in range(108):
        logical[0] += 1.0
        executor.tick(0.0)
    assert executor.active
    for _ in range(3):
        logical[0] += 1.0
        executor.tick(0.0)
    assert not executor.active and executor.reason == "local execution idle for 120 s"


# Exercise the two real action callback seams as well as the ROS-free boundary.
from adapters.test.test_adapter_ros2 import mod as hardware_module


@pytest.mark.parametrize("hardware", [False, True])
def test_real_bridge_splice_results_and_stop_identity(
    local_rig, sim_module, hardware_module, monkeypatch, hardware
):
    from unittest.mock import patch

    if hardware:
        from adapters.test.test_adapter_ros2 import _local_hardware, _LocalHandle

        bridge, _ = _local_hardware(hardware_module, monkeypatch)
    else:
        from adapters.test.test_adapter_sim_goals import _local_bridge, _LocalHandle

        bridge, _ = _local_bridge(sim_module, monkeypatch)
    _, executor, clients = local_rig
    executor.bridge = bridge
    bridge.local_executor = executor
    bridge._local_motion_sample = Mock(return_value=((0.0, 0.0), 0.0, 0.0))
    bridge.navigation_frame = "odom"
    if hardware:
        bridge._odom_frame = "odom"
    executor.begin(
        "FOLLOW_ROUTE", 4, goal={"x": 8.0, "frame_id": "odom"}, tolerance_m=0.3
    )
    accept(clients)
    msg = wire(executor)
    msg.reaches_goal = True
    response = Future()
    bridge.path_client.send_goal_async.return_value = response
    with patch("adapters.exploration.follow_path_goal", return_value=Mock()):
        executor.on_local_path(msg)
    handle = _LocalHandle()
    response.set_result(handle)
    executor.on_route_reached = Mock()
    handle.result.set_result(NS(status=4))
    assert executor.on_route_reached.call_count == 1
    assert bridge.nav_status == "succeeded"
    assert bridge.mode == "idle"
    assert bridge.goal is None
    assert bridge.planned_path == []
    executor.begin("EXPLORE", bridge._goal_generation)
    accept(clients)
    bridge.cancel_goal()
    assert executor.session_id is None and not executor.active


def test_follow_route_terminal_reached_and_failed_reset_mode_to_idle(local_rig):
    bridge, executor, clients = local_rig
    bridge.mode = "nav"
    bridge.goal = {"x": 8.0, "y": 0.0}
    bridge.planned_path = [{"x": 0.0, "y": 0.0}, {"x": 8.0, "y": 0.0}]
    bridge._local_planned_path = [{"x": 0.0, "y": 0.0}]
    bridge._global_planned_path = [{"x": 8.0, "y": 0.0}]

    executor.begin("FOLLOW_ROUTE", 3, goal={"x": 8.0, "y": 0.0}, tolerance_m=0.15)
    accept(clients)
    executor._reached()
    assert bridge.nav_status == "succeeded"
    assert bridge.mode == "idle"
    assert bridge.goal is None
    assert bridge.planned_path == []
    assert bridge._local_planned_path == []
    assert bridge._global_planned_path == []

    # Recovery must NOT clear mode to idle; terminal _fail() MUST clear it.
    bridge.mode = "nav"
    bridge.goal = {"x": 8.0, "y": 0.0}
    bridge.planned_path = [{"x": 8.0, "y": 0.0}]
    executor.begin("FOLLOW_ROUTE", 3, goal={"x": 8.0, "y": 0.0}, tolerance_m=0.15)
    accept(clients)
    executor._start_recovery("Failed to make progress", 10.0)
    assert bridge.mode == "nav"
    executor._fail("boxed_in")
    assert bridge.nav_status == "failed"
    assert bridge.mode == "idle"
    assert bridge.goal is None
    assert bridge.planned_path == []


def test_local_path_uses_measured_odometry_frame_not_goal_frame(local_rig):
    bridge, executor, _ = local_rig
    bridge.navigation_frame = "map"
    bridge._odom_frame = "odom"
    begin(local_rig)
    executor.on_local_path(wire(executor))
    assert bridge.splice_path.called


def test_feedback_lineage_tracks_dispatch_while_physical_fence_waits(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig)
    executor.on_local_path(wire(executor))
    first = executor.path
    bridge._local_fence.arm(executor.session_id, first)
    executor.on_local_path(wire(executor, sequence=6, kind=1, parent=5))
    executor.tick(executor.last_activity + 0.2)
    feedback = executor.feedback_publisher.publish.call_args.args[0]
    assert feedback.sequence_id == 6
    assert bridge._local_fence.path.sequence_id == 5


def test_splice_decisions_are_reported_at_once(local_rig):
    """MGG's next plan extends its newest publication until the executor
    names it: EXECUTING once accepted, REFUSED otherwise, at once (review-r0
    finding 1), including a path it cannot drive now."""
    bridge, executor, _ = local_rig
    begin(local_rig)
    publish = executor.feedback_publisher.publish
    executor.on_local_path(wire(executor))
    accepted = publish.call_args.args[0]
    assert (accepted.sequence_id, accepted.state) == (5, "executing")
    reports = publish.call_count
    executor.on_local_path(wire(executor, sequence=7, kind=1, parent=6))
    assert executor.path.sequence_id == 5  # wrong parent: refused
    assert publish.call_count == reports + 1
    refused = publish.call_args.args[0]
    assert (refused.sequence_id, refused.state) == (7, "refused")
    assert refused.session_id == executor.session_id and refused.epoch == 1
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = "no progress along the route"
    executor.on_local_path(wire(executor, sequence=8, kind=1, parent=5))
    assert bridge.splice_path.call_count == 1
    assert (publish.call_args.args[0].sequence_id, publish.call_args.args[0].state) == (
        8,
        "refused",
    )


def test_invalidation_accepts_immediate_break_without_mode_handshake(local_rig):
    bridge, executor, clients = local_rig
    begin(local_rig)
    executor.on_local_path(wire(executor))
    old_request = executor.request_id
    invalid = NS(
        session_id=executor.session_id,
        epoch=1,
        sequence_id=5,
        map_revision=12,
        reason="obstacle",
    )
    executor.on_invalidation(invalid)
    assert executor.request_id == old_request
    assert all(len(c.requests) == 1 for c in clients)
    replacement = wire(executor, sequence=6, kind=2, parent=5, revision=12)
    executor.on_local_path(replacement)
    assert bridge.splice_path.call_count == 2
    assert executor.path.sequence_id == 6


def test_segment_end_keeps_request_and_accepts_next_start(local_rig):
    bridge, executor, clients = local_rig
    begin(local_rig)
    executor.on_local_path(wire(executor))
    old_request = executor.request_id
    executor.controller_finished("succeeded", "")
    assert executor.request_id == old_request
    assert all(len(c.requests) == 1 for c in clients)
    assert executor.feedback_publisher.publish.call_args.args[0].state == "idle"
    executor.on_local_path(wire(executor, sequence=6))
    assert executor.path.sequence_id == 6


@pytest.mark.parametrize(
    "reason", ["yielding to peer robot_1", "waiting for peer robot_1 to depart first"]
)
def test_real_sim_bridge_failure_holds_delayed_extension(
    local_rig, sim_module, monkeypatch, reason
):
    from unittest.mock import patch
    from adapters.test.test_adapter_sim_goals import _local_bridge, _LocalHandle
    from adapters.peer_separation import is_peer_stop

    assert is_peer_stop(reason)
    bridge, _ = _local_bridge(sim_module, monkeypatch)
    _, executor, clients = local_rig
    executor.bridge = bridge
    bridge.local_executor = executor
    bridge._local_motion_sample = Mock(return_value=((0.0, 0.0), 0.0, 0.0))
    bridge.navigation_frame = "odom"
    bridge._terrain_trip_recorder = Mock(return_value=None)
    bridge._attitude_sample = Mock(return_value=None)
    executor.begin("FOLLOW_ROUTE", 4, goal={"x": 8.0}, tolerance_m=0.3)
    accept(clients)
    response = Future()
    bridge.path_client.send_goal_async.return_value = response
    with patch("adapters.exploration.follow_path_goal", return_value=Mock()):
        executor.on_local_path(wire(executor))
    response.set_result(_LocalHandle())
    assert bridge._cancel_route(4, reason, "peer stop")
    with patch.object(bridge, "splice_path", return_value=4) as splice:
        executor.on_local_path(wire(executor, sequence=6, kind=1, parent=5))
        splice.assert_not_called()
    assert bridge.nav_status == "failed"
    assert executor.path is None
    # Retired at once (IDLE), and the delayed extension refused explicitly.
    last = [c.args[0] for c in executor.feedback_publisher.publish.call_args_list[-2:]]
    assert [(r.state, r.sequence_id) for r in last] == [("idle", 0), ("refused", 6)]


def test_bridge_failure_recovery_waits_for_tilt_and_bounds_stalls(
    local_rig, monkeypatch
):
    bridge, executor, clients = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    bridge.cfg["planning"] = {
        "controller_replan_max_attempts": 1,
        "controller_replan_backoff_s": 0.25,
    }
    bridge.tilt_retreat_status = Mock(return_value="active")
    bridge.stop_tilt_retreat = Mock()
    begin(local_rig)
    executor.on_local_path(wire(executor))
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = "no progress along the route"
    executor.on_local_path(wire(executor, sequence=6, kind=1, parent=5))
    assert bridge.splice_path.call_count == 1
    clock[0] += 2
    executor.on_local_path(wire(executor, sequence=7))
    assert bridge.splice_path.call_count == 1
    bridge.stop_tilt_retreat.assert_not_called()
    bridge.tilt_retreat_status.return_value = "finished"
    executor.tick(clock[0])
    executor.on_local_path(wire(executor, sequence=8))
    assert bridge.splice_path.call_count == 2
    # A second failure exhausts the one retry, even while the pose rocks >5 cm.
    bridge.nav_status = "failed"
    bridge._local_motion_sample.return_value = ((0.2, 0.0), 0.0, 0.0)
    executor.tick(clock[0] + 1)
    assert not executor.active and bridge.nav_status == "failed"
    assert "exhausted" in executor.reason


def test_priority_wait_hold_ends_but_cannot_repeat_without_bound(
    local_rig, monkeypatch
):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    bridge.cfg["planning"] = {
        "controller_replan_max_attempts": 0,
        "peer_priority_wait_max_s": 1.0,
        "peer_yield_hold_s": 0.5,
        "peer_yield_max_consecutive": 0,
    }
    begin(local_rig)
    executor.on_local_path(wire(executor))
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = "waiting for peer robot_1 to depart first"
    executor.tick(clock[0])
    assert executor.active
    executor.on_local_path(wire(executor, sequence=6))
    assert bridge.splice_path.call_count == 1
    clock[0] += 1.1
    executor.tick(clock[0])
    executor.on_local_path(wire(executor, sequence=7))
    assert bridge.splice_path.call_count == 2
    bridge.nav_status = "failed"
    executor.tick(clock[0])
    # Beyond its allowance a wait is an ordinary peer stop, bounded by the
    # peer stops, never by the movement retries.
    assert not executor.active
    assert "peer stops without progress" in executor.reason
    assert executor._retry_count == 0


@pytest.mark.parametrize("hardware", [False, True])
def test_real_exploration_operator_start_and_stop_cleanup(
    local_rig, sim_module, hardware_module, monkeypatch, hardware
):
    from adapters.continuous_exploration import ContinuousExploration

    if hardware:
        from adapters.test.test_adapter_ros2 import _local_hardware

        bridge, _ = _local_hardware(hardware_module, monkeypatch)
    else:
        from adapters.test.test_adapter_sim_goals import _local_bridge

        bridge, _ = _local_bridge(sim_module, monkeypatch)
        bridge._stop_tilt_retreat = Mock()
    _, executor, clients = local_rig
    bridge.local_executor = executor
    executor.bridge = bridge
    explorer = ContinuousExploration(bridge, {})
    bridge.exploration = explorer
    bridge._pending_drive = (0.2, 0.1)
    bridge.goal, bridge.planned_path = {"x": 8.0}, [{"x": 8.0}]
    old_generation = bridge._goal_generation
    explorer.start()
    assert bridge._goal_generation > old_generation
    assert bridge._pending_drive is None
    assert bridge.goal is None and bridge.planned_path == []
    if not hardware:
        bridge._stop_tilt_retreat.assert_called()
    accept(clients)
    bridge.goal, bridge.planned_path = {"x": 8.0}, [{"x": 8.0}]
    explorer.stop()
    assert bridge.nav_status != "active"
    assert bridge.goal is None and bridge.planned_path == []
    assert executor.session_id is None


@pytest.mark.parametrize("retreat", ["active", "terminal"])
def test_recovery_cannot_outlive_deadline_or_terminal_tilt(
    local_rig, monkeypatch, retreat
):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    bridge.cfg["planning"] = {"controller_replan_deadline_s": 1.0}
    bridge.tilt_retreat_status = Mock(return_value=retreat)
    bridge.stop_tilt_retreat = Mock()
    begin(local_rig)
    executor.on_local_path(wire(executor))
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = "no progress along the route"
    executor.tick(clock[0])
    clock[0] += 2.0
    executor.tick(clock[0])
    assert not executor.active
    bridge.stop_tilt_retreat.assert_called_once()
    assert bridge.nav_status == "failed"


def test_sim_tilt_recovery_budget_uses_local_objective_owner(
    local_rig, sim_module, monkeypatch
):
    from adapters.test.test_adapter_sim_goals import _local_bridge

    bridge, _ = _local_bridge(sim_module, monkeypatch)
    _, executor, clients = local_rig
    bridge.local_executor = executor
    executor.bridge = bridge
    executor.begin("FOLLOW_ROUTE", 4, goal={"x": 8.0})
    accept(clients)
    assert bridge._tilt_retreat_recovery(4) is True
    executor._retry_count = executor._retry_limit
    assert bridge._tilt_retreat_recovery(4) is False
    assert bridge._tilt_retreat_recovery(3) is None


@pytest.mark.parametrize("result_status", [5, 6, 99, None])
def test_non_success_local_result_delegates_to_bridge(local_rig, result_status):
    from adapters.local_execution import local_controller_result

    bridge, executor, _ = local_rig
    begin(local_rig)
    executor.on_local_path(wire(executor))
    bridge._local_fence.arm(executor.session_id, executor.path)
    result = Future()
    if result_status is None:
        result.set_exception(RuntimeError("result unavailable"))
    else:
        result.set_result(NS(status=result_status, result=NS(error_msg="")))
    assert local_controller_result(bridge, result) is False
    assert executor.active  # The bridge must first record and classify the failure.
    if result_status == 5:
        delayed_extension = wire(executor, sequence=6, kind=1, parent=5)
        # The bridge records an external CANCELED without changing generation.
        bridge.nav_status = "cancelled"
        bridge.splice_path.reset_mock()
        executor.tick(executor.last_activity + 0.2)
        assert not executor.active
        assert executor.session_id is None and executor.path is None
        assert executor.reason == "controller cancelled"
        executor.on_local_path(delayed_extension)
        bridge.splice_path.assert_not_called()


@pytest.mark.parametrize(
    "hardware, tilt_deg", [(False, 0), (False, 10), (False, 35), (True, 0)]
)
def test_real_splice_typed_abort_preserves_bridge_failure_handling(
    local_rig, sim_module, hardware_module, monkeypatch, hardware, tilt_deg
):
    import math
    from unittest.mock import patch

    goal_status = NS(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    monkeypatch.setattr(sim_module, "GoalStatus", goal_status)
    monkeypatch.setattr(sys.modules["action_msgs.msg"], "GoalStatus", goal_status)
    if hardware:
        from adapters.test.test_adapter_ros2 import _local_hardware, _LocalHandle

        bridge, _ = _local_hardware(hardware_module, monkeypatch)
        bridge._odom_frame = "odom"
    else:
        from adapters.test.test_adapter_sim_goals import _local_bridge, _LocalHandle

        bridge, _ = _local_bridge(sim_module, monkeypatch)
        bridge.cfg.update(tilt_limit_deg=25, tilt_terminal_deg=30)
        zones = Mock(frame="odom")
        bridge._terrain_trip_recorder = Mock(return_value=zones)
        bridge._route_progress_pose = Mock(return_value={"x": 0.0, "y": 0.0})
        tipped = NS(
            x=0.0,
            y=0.0,
            roll=math.radians(tilt_deg),
            pitch=0.0,
            tilt=math.radians(tilt_deg),
        )
        # The route begins level (one asked past the terminal tilt is refused).
        bridge._attitude_sample = Mock(
            return_value=NS(x=0.0, y=0.0, roll=0.0, pitch=0.0, tilt=0.0)
        )
        bridge._begin_tilt_retreat = Mock(return_value=True)
    _, executor, clients = local_rig
    bridge.local_executor = executor
    executor.bridge = bridge
    bridge.navigation_frame = "odom"
    bridge._local_motion_sample = Mock(return_value=((0.0, 0.0), 0.0, 0.0))
    executor.begin("FOLLOW_ROUTE", 4, goal={"x": 8.0}, tolerance_m=0.3)
    accept(clients)
    if not hardware:
        bridge._attitude_sample.return_value = tipped  # it tips under way
    response = Future()
    bridge.path_client.send_goal_async.return_value = response
    with patch("adapters.exploration.follow_path_goal", return_value=Mock()):
        executor.on_local_path(wire(executor))
    handle = _LocalHandle()
    response.set_result(handle)
    handle.result.set_result(
        NS(
            status=6,
            result=NS(error_code=105, FAILED_TO_MAKE_PROGRESS=105, error_msg=""),
        )
    )
    assert bridge.nav_status == "failed"
    assert executor.active  # Bridge owns classification before the executor polls.
    if tilt_deg == 35:
        assert "terminal limit" in bridge._nav_failure_reason
        bridge._begin_tilt_retreat.assert_not_called()
    else:
        assert "Failed to make progress" in bridge._nav_failure_reason
        assert "error_code=105" in bridge._nav_failure_reason
    if tilt_deg == 35:
        zones.record_trip.assert_called_once()
    if tilt_deg == 10:  # merely tilted: an ordinary stall, no zone, no retreat
        zones.record_trip.assert_not_called()
        bridge._begin_tilt_retreat.assert_not_called()
    executor.tick(executor.last_activity + 0.2)
    if tilt_deg == 35:
        assert not executor.active
    else:
        assert executor.active and executor._recovering
        assert executor._retry_count == 1


def fail_and_recover(rig, clock, reason, *, x=0.0):
    """One controller failure with ``reason`` at ``x``; True while the
    executor recovers, after which a replacement path is dispatched."""
    bridge, executor, _ = rig
    bridge._local_motion_sample.return_value = ((x, 0.0), 0.0, 0.0)
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = reason
    executor.tick(clock[0])
    if not executor.active:
        return False
    assert executor._recovering
    clock[0] += 10.0  # past every hold
    executor.tick(clock[0])
    assert not executor._recovering
    executor.on_local_path(wire(executor, sequence=executor.splicer._sequence + 1))
    return True


def test_peer_yield_spends_peer_bounds_not_movement_retries(local_rig, monkeypatch):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    bridge.cfg["planning"] = {
        "controller_replan_max_attempts": 0,
        "peer_yield_max_consecutive": 1,
    }
    begin(local_rig)
    executor.on_local_path(wire(executor))
    assert fail_and_recover(local_rig, clock, "yielding to peer robot_1")
    assert executor._retry_count == 0 and executor._peer_waited_s == 0.0
    assert executor._peer_consecutive == executor._peer_total == 1
    assert not fail_and_recover(local_rig, clock, "yielding to peer robot_1")
    assert "2 peer stops without progress" in executor.reason


def test_peer_yield_holds_without_a_movement_retry(local_rig, monkeypatch):
    bridge, executor, _ = local_rig
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: 100.0)
    begin(local_rig)
    executor.on_local_path(wire(executor))
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = "yielding to peer robot_1"
    executor.tick(100.0)
    assert executor.active and executor._recovering
    assert executor._retry_count == 0 and executor._peer_consecutive == 1
    executor.on_local_path(wire(executor, sequence=6))
    assert bridge.splice_path.call_count == 1


@pytest.mark.parametrize(
    "reason",
    [
        "Controller patience exceeded; error_code=104",
        "error_code=104",
        "No valid control",
        "Failed to make progress; error_code=105",
        DISCARDED_GOAL,
    ],
)
def test_recoverable_controller_failure_is_retried(local_rig, monkeypatch, reason):
    """p1a-acc-2 robot_1: MPPI's patience (104) ended the session at once."""
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig)
    executor.on_local_path(wire(executor))
    assert fail_and_recover(local_rig, clock, reason)
    assert executor.active and executor._retry_count == 1
    assert bridge.splice_path.call_count == 2


def test_collision_veto_reports_blocked_to_mgg(local_rig, monkeypatch):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig)
    executor.on_local_path(wire(executor))
    executor.controller_finished(
        "failed", "RegulatedPurePursuitController detected collision ahead!"
    )
    states = [
        call.args[0].state
        for call in executor.feedback_publisher.publish.call_args_list
    ]
    assert "blocked" in states
    assert executor.active and executor._recovering


def test_repeated_unspecified_abort_reports_blocked_on_second_failure(
    local_rig, monkeypatch
):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig)
    executor.on_local_path(wire(executor, sequence=5))
    assert fail_and_recover(local_rig, clock, DISCARDED_GOAL)
    first_states = [
        call.args[0].state
        for call in executor.feedback_publisher.publish.call_args_list
    ]
    assert "blocked" not in first_states
    executor.feedback_publisher.publish.reset_mock()
    executor.controller_finished("failed", DISCARDED_GOAL)
    second_states = [
        call.args[0].state
        for call in executor.feedback_publisher.publish.call_args_list
    ]
    assert "blocked" in second_states


def test_unrecoverable_controller_failure_still_ends_the_session(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig)
    executor.on_local_path(wire(executor))
    bridge.nav_status = "failed"
    bridge._nav_failure_reason = "terrain tilt 35° past the 30° terminal limit"
    executor.tick(executor.last_activity + 0.2)
    assert not executor.active
    assert executor.reason == bridge._nav_failure_reason


def test_retry_budget_resets_on_progress_and_per_guidance_target(
    local_rig, monkeypatch
):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    bridge.cfg["exploration"] = {
        "controller_replan_max_attempts": 1,
        "peer_yield_max_consecutive": 1,
        "peer_yield_max_total": 2,
    }
    begin(local_rig, "EXPLORE")
    executor.on_local_path(wire(executor))
    patience = "Controller patience exceeded; error_code=104"
    assert fail_and_recover(local_rig, clock, patience)
    assert executor._retry_count == 1
    # Driving RECOVERY_PROGRESS_M from where recovery began restores it.
    bridge._local_motion_sample.return_value = ((1.0, 0.0), 0.0, 0.0)
    executor.tick(clock[0])
    assert executor._retry_count == 0
    assert fail_and_recover(local_rig, clock, patience, x=1.0)
    # Progress resets the consecutive peer stops, not their total.
    assert fail_and_recover(local_rig, clock, "yielding to peer robot_1", x=1.0)
    bridge._local_motion_sample.return_value = ((2.0, 0.0), 0.0, 0.0)
    executor.tick(clock[0])
    assert executor._peer_consecutive == 0 and executor._peer_total == 1
    assert fail_and_recover(local_rig, clock, "yielding to peer robot_1", x=2.0)
    bridge._local_motion_sample.return_value = ((3.0, 0.0), 0.0, 0.0)
    executor.tick(clock[0])
    assert not fail_and_recover(local_rig, clock, "yielding to peer robot_1", x=3.0)
    assert "3 peer stops for this route" in executor.reason

    # A new guidance target is a new route with a fresh budget.
    bridge.nav_status = "active"  # the bridge's next goal
    begin(local_rig, "EXPLORE")
    executor.on_local_path(wire(executor))
    assert fail_and_recover(local_rig, clock, patience)
    assert fail_and_recover(local_rig, clock, "yielding to peer robot_1")
    assert executor._retry_count == 1 and executor._peer_total == 1
    executor.on_guidance(
        NS(
            session_id=executor.session_id,
            sequence_id=1,
            kind=1,
            header=NS(frame_id="map"),
            target=NS(x=12.0, y=0.0, z=0.0),
            route=[],
        )
    )
    assert executor._retry_count == 0
    assert executor._peer_consecutive == executor._peer_total == 0
    assert fail_and_recover(local_rig, clock, patience)


def test_explore_route_events_once_per_guidance_target(local_rig):
    from adapters.exploration_telemetry import capture_events

    _, executor, _ = local_rig

    def guidance(sequence, kind=1, x=12.0):
        return NS(
            session_id=executor.session_id,
            sequence_id=sequence,
            kind=kind,
            header=NS(frame_id="map"),
            target=NS(x=x, y=0.0, z=0.0),
            route=[NS(x=0.0, y=0.0, z=0.0), NS(x=6.0, y=0.0, z=0.0)],
        )

    with capture_events() as events:
        begin(local_rig, "EXPLORE")
        executor.on_guidance(guidance(1))
        executor.on_local_path(wire(executor))
        executor.on_local_path(wire(executor, sequence=6, kind=1, parent=5))
        executor.on_guidance(guidance(2))  # The same target: the same route.
        executor.on_guidance(guidance(3, x=20.0))  # A new target supersedes it.
        executor.on_guidance(guidance(4, kind=2))  # COMPLETE ends it.
        executor.end("stop")
        assert executor.events.flush()
    routes = [
        (
            e["payload"]["route_id"],
            e["payload"]["phase"],
            e["payload"]["route_length_m"],
        )
        for e in events
        if e["kind"] == "local_exec"
    ]
    assert [phase for _, phase, _ in routes] == [
        "started",
        "cancelled",
        "started",
        "cancelled",
    ]
    assert routes[0][0] == routes[1][0] != routes[2][0] == routes[3][0]
    assert [length for *_, length in routes] == [12.0, 12.0, 20.0, 20.0]
    splices = [e["payload"] for e in events if e["kind"] == "splice"]
    assert [(p["route_id"], p["outcome"]) for p in splices] == [
        (routes[0][0], "accepted"),
        (routes[0][0], "accepted"),
    ]


@pytest.mark.parametrize(
    "robot_type, old, new",
    [
        ("bunker", (-5.5, -1.5, 1.1), (-5.5, -1.5, 1.7)),
        ("spot", (0.5, 5.1, 0.9), (0.5, 5.1, 1.3)),
    ],
)
def test_ground_guidance_height_hint_keeps_route_and_recovery_budget(
    local_rig, robot_type, old, new
):
    # Closed runtime23 robot0@105s and robot3@177s: only the global free
    # representative's height changed. Native LocalPlanner reprojects the
    # target at the same XY onto its current observed ground.
    from adapters.exploration_telemetry import capture_events

    bridge, executor, _ = local_rig
    bridge.robot_type = robot_type
    received = []
    executor.on_guidance_changed = received.append

    def guidance(sequence, point):
        return NS(
            session_id=executor.session_id,
            sequence_id=sequence,
            kind=1,
            header=NS(frame_id="map"),
            target=NS(x=point[0], y=point[1], z=point[2]),
            route=[NS(x=point[0], y=point[1], z=point[2])],
        )

    with capture_events() as events:
        begin(local_rig, "EXPLORE")
        first = guidance(1, old)
        executor.on_guidance(first)
        route_id = executor.route_id
        executor._retry_count = 2
        executor._peer_consecutive = 1
        executor._peer_total = 3
        successor = guidance(2, new)
        executor.on_guidance(successor)
        assert executor.route_id == route_id
        assert executor._retry_count == 2
        assert (executor._peer_consecutive, executor._peer_total) == (1, 3)
        # The original XYZ guidance is delivered intact; no geometric rewrite.
        assert received == [first, successor]
        assert successor.target.z == new[2]
        assert successor.route[0].z == new[2]
        assert executor.events.flush()
        phases = [e["payload"]["phase"] for e in events if e["kind"] == "local_exec"]
        assert phases == ["started"]
        moved = guidance(3, (new[0] + 0.2, new[1], new[2]))
        executor.on_guidance(moved)
        assert executor.route_id != route_id
        assert executor._retry_count == executor._peer_total == 0
        executor.end("stop")
        assert executor.events.flush()
    assert [e["payload"]["phase"] for e in events if e["kind"] == "local_exec"] == [
        "started",
        "cancelled",
        "started",
        "cancelled",
    ]


@pytest.mark.parametrize("robot_type", ["drone", "iridia_drone"])
def test_aerial_guidance_height_change_is_still_a_new_target(local_rig, robot_type):
    bridge, executor, _ = local_rig
    bridge.robot_type = robot_type
    begin(local_rig, "EXPLORE")
    for sequence, height in [(1, 1.1), (2, 1.7)]:
        executor.on_guidance(
            NS(
                session_id=executor.session_id,
                sequence_id=sequence,
                kind=1,
                header=NS(frame_id="map"),
                target=NS(x=1.0, y=2.0, z=height),
                route=[],
            )
        )
        if sequence == 1:
            first_route = executor.route_id
            executor._retry_count = 2
    assert executor.route_id != first_route
    assert executor._retry_count == 0


def test_ground_guidance_frame_change_still_starts_a_new_route(local_rig):
    _, executor, _ = local_rig
    begin(local_rig, "EXPLORE")
    for sequence, frame in [(1, "map"), (2, "corrected_map")]:
        executor.on_guidance(
            NS(
                session_id=executor.session_id,
                sequence_id=sequence,
                kind=1,
                header=NS(frame_id=frame),
                target=NS(x=1.0, y=2.0, z=0.1),
                route=[],
            )
        )
        if sequence == 1:
            first_route = executor.route_id
    assert executor.route_id != first_route


def turn_wire(executor, yaw):
    msg = wire(executor, points=[0, 0], prefix=1, commit=0.0)
    msg.poses[1].orientation = NS(
        x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)
    )
    return msg


def test_turn_on_the_spot_is_driven_here(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig)
    yaw = [0.0]
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": yaw[0]}
    bridge.pub_cmd = Mock()
    executor.on_local_path(turn_wire(executor, 1.0))
    assert not bridge.splice_path.called and executor.path is not None
    executor.tick(time.monotonic())
    assert bridge.pub_cmd.publish.call_args[0][0].angular.z == 0.85
    yaw[0] = 0.9
    executor.tick(time.monotonic())
    # Turned: the segment retires and MGG plans on from the new heading.
    assert executor.path is None and executor.active
    published = bridge.pub_cmd.publish.call_count
    executor.tick(time.monotonic())
    assert bridge.pub_cmd.publish.call_count == published


def test_turn_on_the_spot_that_never_gets_round_fails(local_rig, monkeypatch):
    bridge, executor, _ = local_rig
    now = 100.0
    monkeypatch.setattr("adapters.local_execution.time", NS(monotonic=lambda: now))
    begin(local_rig)
    yaw = [0.0]
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": yaw[0]}
    bridge.pub_cmd = Mock()
    executor.on_local_path(turn_wire(executor, -1.0))
    executor.tick(now)
    assert bridge.pub_cmd.publish.call_args[0][0].angular.z == -0.85
    # Exact eighths keep the two-second motion window at 16 steps. With
    # tenths it could span 21 steps, seven full cycles of this slipping
    # pose, triggering blocked recovery before the turn timeout.
    for step in range(1, 121):
        assert executor.active and executor.path is not None
        yaw[0] = (step % 3) * 0.5  # Slipping the other way: moving, never turned.
        now += 0.125
        executor.tick(now)
    assert bridge.nav_status == "failed" and not executor.active
    assert executor.reason == "turn on the spot timed out"


def commanded(command, motion, seconds=2.4):
    """CommandedMotion's answers, 0.2 s apart, for a robot sent ``command``
    (linear, angular) that makes ``motion``."""
    from adapters.local_execution import CommandedMotion

    watch, x, yaw, answers = CommandedMotion(), 0.0, 0.0, []
    for step in range(round(seconds / 0.2) + 1):
        answers.append(watch.blocked(step * 0.2, *command, x, 0.0, yaw))
        x, yaw = x + motion[0] * 0.2, yaw + motion[1] * 0.2
    return answers


def test_commanded_motion_tells_blocked_from_moving_and_from_waiting():
    # MGG's turn on the spot, not made: blocked once two seconds have shown it.
    assert commanded((0.0, 0.6), (0.0, 0.0))[-1]
    assert not any(commanded((0.0, 0.6), (0.0, 0.0), seconds=1.8))
    assert commanded((0.0, -0.6), (0.0, 0.0))[-1]
    # Slipping round at a third of the rate is turning.
    assert not any(commanded((0.0, 0.6), (0.0, 0.2), seconds=10))
    # Sent forward, standing; sent forward, crawling.
    assert commanded((0.5, 0.0), (0.0, 0.0))[-1]
    assert not any(commanded((0.5, 0.0), (0.15, 0.0), seconds=10))
    # An arc: either the travel or the turn made is motion.
    assert commanded((0.5, 0.6), (0.0, 0.0))[-1]
    assert not any(commanded((0.5, 0.6), (0.3, 0.0), seconds=10))
    # Sent nothing (fenced, held, waiting for a path), or next to nothing.
    assert not any(commanded((0.0, 0.0), (0.0, 0.0), seconds=10))
    assert not any(commanded((0.1, 0.0), (0.0, 0.0), seconds=10))


def test_commanded_motion_judges_rpps_turn_for_a_stalled_robot():
    # RPP clamps its turn on the spot to the measured turn rate + 3.2 rad/s^2
    # x 0.05 s: astride a rail head it sent the jammed Bunker 0.16 rad/s
    # (median of 5747 commands, rc-before-railramp-r2's bag), never judged.
    assert commanded((0.0, 0.16), (0.0, 0.0))[-1]
    # The same rate made is a slow turn.
    assert not any(commanded((0.0, 0.16), (0.0, 0.16), seconds=10))


def test_commanded_motion_does_not_flag_blocked_when_moving_linearly_below_min_travel():
    # Botman curving at ~0.13 m/s (-0.16 rad/s): 2 s travel is 0.26 m (< 0.30)
    # while turn is -0.32 rad (>= 0.30). Moving 0.22 m (85% of commanded travel)
    # must NOT be flagged blocked just because abs(travel) < BLOCKED_MIN_TRAVEL_M.
    assert not any(commanded((0.13, -0.16), (0.11, -0.025), seconds=4.0))
    # A genuinely jammed robot moving < 25% of commanded travel still triggers.
    assert commanded((0.25, 0.0), (0.05, 0.0))[-1]


def test_commanded_motion_does_not_judge_commands_that_cancel_out():
    from adapters.local_execution import CommandedMotion

    watch = CommandedMotion()
    for step in range(50):
        rate = 0.6 if step % 2 else -0.6
        assert not watch.blocked(step * 0.2, 0.0, rate, 0.0, 0.0, 0.0)


@pytest.mark.parametrize("gap", [5.4, 68.0, 313.0, -40.0])
def test_commanded_motion_judges_only_the_window_it_saw(gap):
    """fleet6-integ3-r1: "sent +161.64 m and +109.32 rad in 2 s, made 22.57 m"
    (robot_1, 779.2 s). The sample before the judged one was 68 s old: the
    tick had not run meanwhile, and the whole gap was summed as one window."""
    from adapters.local_execution import CommandedMotion

    watch, x = CommandedMotion(), 0.0
    for step in range(11):  # Driving as sent.
        assert not watch.blocked(100.0 + step * 0.2, 0.55, 0.37, x, 0.0, 0.0)
        x += 0.11
    # The next sample comes after a gap, the robot 22 m on (or the clock reset).
    now, x = 102.0 + gap, x + 22.0
    assert not watch.blocked(now, 0.55, 0.37, x, 0.0, 0.0)
    # And a robot that then stands against something is judged on two seconds.
    answers = [
        watch.blocked(now + step * 0.2, 0.55, 0.0, x, 0.0, 0.0) for step in range(1, 12)
    ]
    assert answers == [False] * 9 + [True, True]
    assert watch.window[0] == pytest.approx(1.1, abs=0.2)


def sent(bridge, clock, linear, angular):
    """Nav2's command as the fence last relayed it."""
    from adapters.local_motion_fence import bridge_local_fence
    from adapters.test.test_local_motion_fence import twist

    fence = bridge_local_fence(bridge)
    fence.last_output, fence.last_output_at = twist(linear, angular), clock[0]


def test_a_robot_that_does_not_turn_as_commanded_is_reported_blocked(
    local_rig, monkeypatch
):
    """fleet6-base-r1 robot_0: 16 minutes at the foot of SubT's ramp, sent to
    turn on the spot against planks MGG's map does not show."""
    from adapters.local_execution import BLOCKED_REASON

    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig, "EXPLORE")
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
    executor.on_local_path(wire(executor))
    reports = executor.feedback_publisher.publish
    for _ in range(10):
        clock[0] += 0.2
        sent(bridge, clock, 0.0, -0.6)
        executor.tick(clock[0])
        assert executor.path is not None
    clock[0] += 0.2
    sent(bridge, clock, 0.0, -0.6)
    executor.tick(clock[0])
    states = [
        (call.args[0].state, call.args[0].sequence_id)
        for call in reports.call_args_list
    ]
    # Told at once, before the idle report of the path given up.
    assert states[-2:] == [("blocked", 5), ("idle", 0)]
    assert executor.path is None and executor.active and executor._recovering
    assert executor._retry_count == 1
    bridge.fence_local_motion.assert_called_with(BLOCKED_REASON)
    # MGG's next start (its way back) is driven after the retry's hold.
    clock[0] += 10.0
    executor.tick(clock[0])
    executor.on_local_path(wire(executor, sequence=6))
    assert executor.path is not None and executor.path.sequence_id == 6


def test_a_robot_held_or_turning_is_not_reported_blocked(local_rig, monkeypatch):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig, "EXPLORE")
    yaw = [0.0]
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": yaw[0]}
    executor.on_local_path(wire(executor))
    reports = executor.feedback_publisher.publish
    for step in range(40):
        clock[0] += 0.2
        if step < 20:
            # Turning as sent.
            sent(bridge, clock, 0.0, 0.6)
            yaw[0] += 0.12
        elif step == 20:
            # The fence holds it: nothing relayed, an old command gone stale.
            pass
        executor.tick(clock[0])
    assert executor.path is not None and not executor._recovering
    assert all(call.args[0].state != "blocked" for call in reports.call_args_list)


def test_a_tick_that_comes_late_does_not_report_a_driving_robot_blocked(
    local_rig, monkeypatch
):
    bridge, executor, _ = local_rig
    clock, x = [100.0], [0.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig, "EXPLORE")
    bridge.map_pose = lambda: {"x": x[0], "y": 0.0, "yaw": 0.0}
    executor.on_local_path(wire(executor))
    reports = executor.feedback_publisher.publish
    for step in range(15):
        # The fourth tick comes 68 s after the third: nothing ran meanwhile.
        clock[0] += 68.0 if step == 3 else 0.2
        x[0] += 22.0 if step == 3 else 0.1
        sent(bridge, clock, 0.5, 0.0)
        executor.tick(clock[0])
    assert executor.path is not None and not executor._recovering
    assert all(call.args[0].state != "blocked" for call in reports.call_args_list)


def test_a_blocked_turn_on_the_spot_is_reported_before_its_timeout(
    local_rig, monkeypatch
):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig, "EXPLORE")
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
    bridge.pub_cmd = Mock()
    executor.on_local_path(turn_wire(executor, -1.0))
    reports = executor.feedback_publisher.publish
    for _ in range(12):
        clock[0] += 0.2
        executor.tick(clock[0])
    states = [call.args[0].state for call in reports.call_args_list]
    assert "blocked" in states
    assert executor.active and executor._recovering and executor.path is None


@pytest.mark.parametrize(
    "reason, state",
    [
        ("Failed to make progress; error_code=105", "blocked"),
        ("no progress along the route for 30 s (reached 1.8 m of 2.8 m)", "blocked"),
        (
            "tilt rising 11° in 2.0 s without progress (0.01 m; roll 11°, pitch 0°)",
            "idle",
        ),
        ("Invalid path; error_code=103", "idle"),
    ],
)
def test_every_level_no_progress_failure_is_reported_blocked(local_rig, reason, state):
    """One way out: Nav2's progress checker and the route watchdog tell MGG
    as this executor's own check does, and MGG backs the robot out along its
    track; a tilted stall is the tilt retreat's, another failure a replan."""
    _, executor, _ = local_rig
    begin(local_rig, "EXPLORE")
    executor.on_local_path(wire(executor))
    reports = executor.feedback_publisher.publish
    reports.reset_mock()
    executor.controller_finished("failed", reason)
    states = [
        (call.args[0].state, call.args[0].sequence_id)
        for call in reports.call_args_list
    ]
    assert states == ([("blocked", 5)] if state == "blocked" else []) + [("idle", 0)]


# ----------------------------------------------------------- giving way


def meeting(rig, monkeypatch, robot="robot_1", peer="robot_0", mode="FOLLOW_ROUTE"):
    """``robot`` stands at the origin facing +x with ``peer`` 2 m in front of
    it, its planner blocked: ``(clock, peer position, blocked reports)``."""
    bridge, executor, _ = rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    bridge.id = robot
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
    there = [2.0, 0.0]
    bridge.exploration = NS(
        coordinator=NS(peer_poses_in_map=lambda: {peer: (*there, clock[0])})
    )
    begin(rig, mode)
    executor.on_status(status(executor, 1, "blocked"))
    reports = executor.feedback_publisher.publish

    def blocked():
        return [
            (call.args[0].epoch, call.args[0].sequence_id)
            for call in reports.call_args_list
            if call.args[0].state == "blocked"
        ]

    return clock, there, blocked


def stand(executor, clock, seconds):
    for _ in range(round(seconds / 0.2)):
        clock[0] += 0.2
        executor.tick(clock[0])


@pytest.mark.parametrize("mode", ["FOLLOW_ROUTE", "EXPLORE"])
def test_the_higher_id_with_no_way_on_before_a_lower_id_is_reported_blocked(
    local_rig, monkeypatch, mode
):
    """Head-on where only one fits: both planners see a closed tunnel and
    both robots stood for good. The higher id is told BLOCKED, which backs it
    out along its track in MGG; no path is named (sequence 0)."""
    _, executor, _ = local_rig
    clock, _there, blocked = meeting(local_rig, monkeypatch, mode=mode)
    stand(executor, clock, 2.8)
    assert blocked() == [], "a blocked spell under 3 s passes by itself"
    stand(executor, clock, 0.4)
    assert blocked() == [(executor._epoch, 0)]
    assert executor.active and not executor._recovering, "no failure, no hold"


def test_it_gives_way_again_only_once_the_other_has_come_on(local_rig, monkeypatch):
    _, executor, _ = local_rig
    clock, there, blocked = meeting(local_rig, monkeypatch)
    stand(executor, clock, 3.2)
    assert len(blocked()) == 1
    # The other stands where it stood (it is stalled, or cannot pass yet):
    # backing out again would shuttle this robot for as long as it stands.
    stand(executor, clock, 20.0)
    assert len(blocked()) == 1
    # It has come on 0.6 m: this robot is still in its way.
    there[0] = 1.4
    stand(executor, clock, 0.4)
    assert len(blocked()) == 2


def test_the_lower_id_waits(local_rig, monkeypatch):
    _, executor, _ = local_rig
    clock, _there, blocked = meeting(
        local_rig, monkeypatch, robot="robot_0", peer="robot_1"
    )
    stand(executor, clock, 30.0)
    assert blocked() == [] and executor.active


def test_a_robot_with_a_way_on_or_still_moving_does_not_give_way(
    local_rig, monkeypatch
):
    bridge, executor, _ = local_rig
    clock, _there, blocked = meeting(local_rig, monkeypatch)
    # Still rolling: 0.1 m a tick.
    for step in range(30):
        clock[0] += 0.2
        bridge._local_motion_sample.return_value = ((0.1 * step, 0.0), 0.5, 0.0)
        executor.tick(clock[0])
    assert blocked() == []
    # Standing, but its planner has a way on.
    executor.on_status(status(executor, 2, "moving"))
    stand(executor, clock, 10.0)
    assert blocked() == []
    # Blocked again: the three seconds start from then.
    executor.on_status(status(executor, 3, "blocked"))
    stand(executor, clock, 2.8)
    assert blocked() == []
    stand(executor, clock, 0.4)
    assert len(blocked()) == 1


def test_a_robot_behind_or_far_off_or_a_drone_is_not_given_way_to(
    local_rig, monkeypatch
):
    bridge, executor, _ = local_rig
    clock, there, blocked = meeting(local_rig, monkeypatch)
    there[0] = -2.0  # behind: where the way back lies
    stand(executor, clock, 10.0)
    there[0] = 5.5  # in front, out of range
    stand(executor, clock, 10.0)
    there[0] = 2.0
    bridge._peer_separation = NS(aerial_peer_ids=frozenset({"robot_0"}))
    stand(executor, clock, 10.0)
    assert blocked() == []


def test_a_drone_gives_way_to_nobody(local_rig, monkeypatch):
    bridge, executor, _ = local_rig
    bridge.robot_type = "drone"
    clock, _there, blocked = meeting(local_rig, monkeypatch)
    stand(executor, clock, 10.0)
    assert blocked() == []


def test_a_route_with_no_robot_in_front_still_fails_after_ten_seconds(
    local_rig, monkeypatch
):
    """The way of a robot that stands with nobody before it will not change:
    a robot behind it, or one further off than 5 m, is no reason to wait."""
    bridge, executor, _ = local_rig
    clock, there, _blocked = meeting(
        local_rig, monkeypatch, robot="robot_0", peer="robot_1"
    )
    there[0] = -2.0
    stand(executor, clock, 5.0)
    there[0] = 5.5
    stand(executor, clock, 4.8)
    assert executor.active
    stand(executor, clock, 0.4)
    assert not executor.active and bridge.nav_status == "failed"
    assert executor.reason == "no way on for 10 s: checked"


@pytest.mark.parametrize(
    "robot, peer", [("robot_0", "robot_1"), ("robot_1", "robot_0")]
)
def test_a_route_with_a_robot_in_front_waits_out_the_idle_limit(
    local_rig, monkeypatch, robot, peer
):
    """Integration rule (fleet-peer with fleet-home): a robot in the way may
    move, and the lower id must wait out a back-out that can take longer
    than 10 s. The ten seconds do not run while a ground robot of any id is
    within 5 m in front; the 120 s idle limit still ends the route."""
    bridge, executor, _ = local_rig
    clock, there, _blocked = meeting(local_rig, monkeypatch, robot=robot, peer=peer)
    stand(executor, clock, 119.6)
    assert executor.active
    stand(executor, clock, 0.8)
    assert not executor.active and bridge.nav_status == "failed"
    assert executor.reason == "local execution idle for 120 s"


def test_the_ten_seconds_start_once_the_robot_in_front_has_gone(local_rig, monkeypatch):
    bridge, executor, _ = local_rig
    clock, there, _blocked = meeting(
        local_rig, monkeypatch, robot="robot_0", peer="robot_1"
    )
    stand(executor, clock, 30.0)
    there[0] = 8.0
    stand(executor, clock, 9.6)
    assert executor.active
    stand(executor, clock, 0.6)
    assert not executor.active
    assert executor.reason == "no way on for 10 s: checked"


def test_a_route_whose_planner_has_no_way_on_fails_after_ten_seconds(local_rig):
    """fleet6-base-r1 (2026-11-14): a robot standing in a no-go zone on its way
    home, and one boxed in, each stood out the 120 s idle timeout while the
    planner reported blocked in every cycle."""
    bridge, executor, _ = local_rig
    begin(local_rig)
    start = executor.last_activity
    # A blocked spell that passes (a prefix being replanned) is no failure.
    for i in range(1, 9):
        executor.on_status(status(executor, i, "blocked"))
        executor.tick(start + i)
    executor.on_status(status(executor, 9, "moving"))
    executor.tick(start + 9)
    for i in range(10, 19):
        executor.on_status(status(executor, i, "blocked"))
        executor.tick(start + i)
    assert executor.active
    # Nor is waiting for the map, or standing while the robot still moves.
    bridge._local_motion_sample.return_value = ((1.0, 0.0), 0.0, 0.0)
    executor.tick(start + 19)
    for i in range(20, 29):
        executor.on_status(status(executor, i, "waiting_for_map"))
        executor.tick(start + i)
    assert executor.active
    # No target to plan to for ten seconds: failed, with guidance's reason.
    executor.on_guidance(
        NS(
            session_id=executor.session_id,
            sequence_id=1,
            kind=0,
            reason="objective route; the route enters a no-go zone",
        )
    )
    for i in range(29, 38):
        executor.on_status(status(executor, i, "no_local_target"))
        executor.tick(start + i)
    assert executor.active
    executor.tick(start + 38)
    assert not executor.active and bridge.nav_status == "failed"
    assert executor.reason == (
        "no way on for 10 s: checked (objective route; the route enters a no-go zone)"
    )


def test_exploring_and_flying_keep_the_idle_timeout(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig, "EXPLORE")
    start = executor.last_activity
    for i in range(1, 60):
        executor.on_status(status(executor, i, "blocked"))
        executor.tick(start + i)
    assert executor.active
    executor.end("test")
    bridge.robot_type = "drone"
    begin(local_rig)
    start = executor.last_activity
    for i in range(1, 60):
        executor.on_status(status(executor, i, "blocked"))
        executor.tick(start + i)
    assert executor.active


def test_a_route_is_continued_to_a_goal_the_map_moved(local_rig):
    bridge, executor, clients = local_rig
    session = begin(local_rig)
    first = executor.request_id
    executor.on_local_path(wire(executor))
    path = executor.path
    assert executor.retarget({"x": 7.4, "y": 0.5, "frame_id": "map"})
    # the same session and path, a new request carrying the moved goal
    assert executor.session_id == session and executor.request_id != first
    assert executor.path is path and executor.active
    sent = clients[0].call_async.call_args.args[0]
    assert (sent.session_id, sent.goal.x, sent.goal.y) == (session, 7.4, 0.5)
    # not while that request is unanswered, nor for an exploration
    assert not executor.retarget({"x": 7.0, "y": 0.5, "frame_id": "map"})
    accept(clients)
    assert executor.retarget({"x": 7.0, "y": 0.5, "frame_id": "map"})
    executor.end("test")
    begin(local_rig, "EXPLORE")
    assert not executor.retarget({"x": 7.0, "y": 0.5, "frame_id": "map"})


def test_a_route_asked_past_the_terminal_tilt_is_refused_at_once(local_rig):
    """h3-g15-a1 robot_2 (SubT, 2026-11-19) stood at 35 degrees of roll when
    Home was asked: MGG had no path for it, and Home failed 11 s later as
    'no way on for 10 s: ... no_goal', the tilt unsaid."""
    from adapters.tilt_guard import AttitudeSample

    bridge, executor, clients = local_rig
    tipped = AttitudeSample(0.0, 0.0, math.radians(-35.4), math.radians(-4.0))
    bridge._attitude_sample = Mock(return_value=tipped)
    goal = {"x": 8.0, "y": 0.0, "frame_id": "map"}
    assert executor.begin("FOLLOW_ROUTE", 3, goal=goal, tolerance_m=0.3) is None
    assert not executor.active
    assert executor.reason == (
        "tilt 36° exceeds the 30° terminal limit (roll -35°, pitch -4°)"
    )
    assert not any(c.call_async.called for c in clients)  # nothing asked of MGG
    # Up to the terminal limit, the route begins (the guard handles the rest).
    bridge._attitude_sample.return_value = AttitudeSample(
        0.0, 0.0, math.radians(28.0), 0.0
    )
    assert executor.begin("FOLLOW_ROUTE", 3, goal=goal, tolerance_m=0.3)
    assert executor.active


def test_dropped_guidance_mode_reply_recovers_on_retry(local_rig):
    """If mggplanner_node respawns before answering SetLocalMode, tick() retries
    only the missing client instead of freezing forever waiting for _ready."""
    bridge, executor, clients = local_rig
    goal = {"x": 8.0, "y": 0.0, "frame_id": "map"}
    assert executor.begin("FOLLOW_ROUTE", 3, goal=goal, tolerance_m=0.3)
    # Local planner (client 0) accepts; global planner (client 1) never replies.
    clients[0].futures[-1].set_result(NS(accepted=True, reason="", epoch=1))
    assert not executor._ready
    assert clients[1].call_async.call_count == 1
    # Before 3 s: no retry yet.
    start = executor._mode_requested_at
    executor.tick(start + 2.0)
    assert clients[1].call_async.call_count == 1
    # After 3 s: missing client 1 is retried with the same session/request_id.
    executor.tick(start + 3.1)
    assert clients[1].call_async.call_count == 2
    assert clients[0].call_async.call_count == 1
    clients[1].futures[-1].set_result(NS(accepted=True, reason="", epoch=1))
    assert executor._ready
    executor.on_local_path(wire(executor))
    assert executor.path is not None


def test_silent_guidance_resyncs_respawned_planner(local_rig, monkeypatch):
    """If mggplanner_node crashes and respawns idle mid-navigation, tick() re-sends
    SetLocalPlannerMode after 5 s of guidance silence and resets _guidance_sequence
    so fresh sequence_id=1 messages from the respawned planner are accepted."""
    bridge, executor, clients = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig, "FOLLOW_ROUTE")
    assert clients[1].call_async.call_count == 1
    # Initial guidance up to sequence 18.
    executor.on_guidance(
        NS(
            session_id=executor.session_id,
            sequence_id=18,
            kind=1,
            header=NS(frame_id="map"),
            target=NS(x=18.0, y=0.0, z=0.0),
            route=[],
            reason="global route",
        )
    )
    assert executor._guidance_sequence == 18
    # Advance 4 s: no resync yet.
    clock[0] += 4.0
    executor.tick(clock[0])
    assert clients[1].call_async.call_count == 1
    # Advance past 5 s of silence: tick() re-sends mode to client 1 and resets sequence.
    clock[0] += 1.5
    executor.tick(clock[0])
    assert clients[1].call_async.call_count == 2
    assert clients[0].call_async.call_count == 1
    assert executor._guidance_sequence == 0
    # Respawned planner starts sequence_id from 1; it must be accepted.
    executor.on_guidance(
        NS(
            session_id=executor.session_id,
            sequence_id=1,
            kind=1,
            header=NS(frame_id="map"),
            target=NS(x=18.0, y=0.0, z=0.0),
            route=[],
            reason="respawned route",
        )
    )
    assert executor._guidance_sequence == 1
    assert executor._guidance_reason == "respawned route"
