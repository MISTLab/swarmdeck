"""Generation and readiness races at the simulation navigation boundary."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest


def _bridge(sim_module):
    """Build only the state used by RobotBridge's navigation methods.

    RobotBridge.__init__ starts ROS clients and timers, so these tests exercise
    the ownership protocol through a deliberately small, lock-complete bridge.
    """
    bridge = sim_module.RobotBridge.__new__(sim_module.RobotBridge)
    bridge.id = "r0"
    bridge.navigation_frame = "r0/navigation_frame"
    bridge.node = MagicMock()
    bridge.pub_cmd = MagicMock()
    bridge.goal = None
    bridge.planned_path = []
    bridge.nav_status = "idle"
    bridge.mode = "idle"
    bridge._goal_generation = 0
    bridge._goal_handle = None
    bridge._nav_quiet_unknown = False
    bridge._goal_lock = threading.RLock()
    bridge._nav_execution_enabled = False
    bridge._last_link_at = time.monotonic()
    bridge.cfg = dict(sim_module.TRANSPORT_DEFAULTS)
    bridge.path_client = MagicMock()
    bridge.path_client.server_is_ready.return_value = True
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
    bridge.exploration = None
    return bridge


def _plan(frame="r0/navigation_frame"):
    from adapters.exploration import PlannerPath, PlannerPose

    return PlannerPath(
        frame,
        1,
        (
            PlannerPose(1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(2.0, 2.5, 0.0, 0.0, 0.0, 0.1, 0.995),
        ),
    )


class _ImmediateFuture:
    def __init__(self, value):
        self._value = value

    def result(self):
        if isinstance(self._value, BaseException):
            raise self._value
        return self._value

    def add_done_callback(self, callback):
        callback(self)


def test_conditional_follow_path_submission_failure_keeps_reserved_generation(
    sim_module,
):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 7
    bridge.path_client.send_goal_async.side_effect = RuntimeError("send failed")

    with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
        result = bridge.follow_path(_plan(), expected_generation=7)

    assert result is False
    assert bridge._goal_generation == 7
    assert bridge.nav_status == "idle"
    assert bridge.mode == "idle"
    assert bridge.goal is None
    assert bridge.planned_path == []


def test_immediate_follow_path_rejection_leaves_terminal_failure(sim_module):
    bridge = _bridge(sim_module)
    rejected = MagicMock()
    rejected.accepted = False
    bridge.path_client.send_goal_async.return_value = _ImmediateFuture(rejected)

    with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
        result = bridge.follow_path(_plan())

    assert type(result) is int
    assert result == bridge._goal_generation
    assert bridge.nav_status == "failed"
    assert bridge.mode == "idle"
    assert bridge.goal is None
    assert bridge.planned_path == []


@pytest.mark.parametrize("code, message", [(4, "Failed to make progress"), (105, "")])
def test_follow_path_result_exposes_nav2_failure_reason(sim_module, code, message):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 3
    outcome = SimpleNamespace(
        status=sim_module.GoalStatus.STATUS_ABORTED,
        result=SimpleNamespace(
            error_msg=message, error_code=code, FAILED_TO_MAKE_PROGRESS=105
        ),
    )

    bridge._goal_result(_ImmediateFuture(outcome), 3)

    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason == f"Failed to make progress; error_code={code}"


def test_stale_follow_path_result_cannot_publish_failure_reason(sim_module):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 4
    outcome = SimpleNamespace(
        status=sim_module.GoalStatus.STATUS_ABORTED,
        result=SimpleNamespace(error_msg="stale", error_code=9),
    )

    bridge._goal_result(_ImmediateFuture(outcome), 3)

    assert bridge.nav_status == "idle"
    assert getattr(bridge, "_nav_failure_reason", None) is None


def test_sim_reports_controller_acceptance_and_terminal_to_exploration(sim_module):
    bridge = _bridge(sim_module)
    bridge.exploration = MagicMock()
    bridge._goal_generation = 6
    handle = MagicMock()
    handle.accepted = True
    response_future = MagicMock()
    response_future.result.return_value = handle

    bridge._goal_response(response_future, generation=6)

    bridge.exploration.controller_accepted.assert_called_once_with(6)
    bridge.exploration.controller_finished.assert_not_called()
    outcome = SimpleNamespace(
        status=sim_module.GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace()
    )
    bridge._goal_result(_ImmediateFuture(outcome), 6, handle)
    assert bridge.nav_status == "succeeded"
    bridge.exploration.controller_finished.assert_called_once_with()


def _active_goal_cancel_state(sim_module, cancel_failure=None):
    """Return a live goal plus callbacks needed to drive cancellation races."""
    bridge = _bridge(sim_module)
    bridge._goal_generation = 5
    bridge.nav_status = "active"
    handle = MagicMock()
    handle.accepted = True
    result_future = MagicMock()
    result_callbacks = []
    result_future.add_done_callback.side_effect = result_callbacks.append
    handle.get_result_async.return_value = result_future
    response_future = MagicMock()
    response_future.result.return_value = handle

    bridge._goal_response(response_future, generation=5)
    if cancel_failure == "exception":
        handle.cancel_goal_async.side_effect = RuntimeError("cancel failed")
    else:
        handle.cancel_goal_async.return_value = _ImmediateFuture(
            SimpleNamespace(return_code=1 if cancel_failure == "rejected" else 0)
        )
    bridge._cancel_nav()
    assert len(result_callbacks) == 1
    return bridge, result_callbacks[0]


def _assert_cancelled_velocity_held_while_planning(bridge, generation):
    assert bridge.set_goal_pending_if_current(generation) is True
    assert bridge.nav_status == "active"
    velocities = []
    bridge.pub_cmd = SimpleNamespace(publish=velocities.append)
    bridge._on_nav_cmd_vel(SimpleNamespace(linear=SimpleNamespace(x=0.3)))
    assert velocities == []


def test_sim_cancel_holds_velocity_without_waiting_for_terminal_result(sim_module):
    bridge, result_done = _active_goal_cancel_state(sim_module)

    _assert_cancelled_velocity_held_while_planning(bridge, 6)

    old_result = MagicMock()
    old_result.result.return_value = SimpleNamespace(
        status=sim_module.GoalStatus.STATUS_CANCELED
    )
    result_done(old_result)

    _assert_cancelled_velocity_held_while_planning(bridge, 6)


@pytest.mark.parametrize("cancel_failure", ["rejected", "exception"])
def test_sim_failed_cancel_response_cannot_drive_while_planning(
    sim_module, cancel_failure
):
    bridge, _result_done = _active_goal_cancel_state(sim_module, cancel_failure)

    _assert_cancelled_velocity_held_while_planning(bridge, 6)


def test_sim_late_accepted_goal_is_canceled_with_velocity_held_while_planning(
    sim_module,
):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 5
    late_handle = MagicMock()
    late_handle.accepted = True
    terminal_future = MagicMock()
    terminal_callbacks = []
    terminal_future.add_done_callback.side_effect = terminal_callbacks.append
    late_handle.get_result_async.return_value = terminal_future
    response_future = MagicMock()
    response_future.result.return_value = late_handle

    bridge._cancel_nav()
    assert bridge._goal_generation == 6
    bridge._goal_response(response_future, generation=5)

    late_handle.cancel_goal_async.assert_called_once_with()
    late_handle.get_result_async.assert_called_once_with()
    assert len(terminal_callbacks) == 1
    _assert_cancelled_velocity_held_while_planning(bridge, 6)

    terminal = MagicMock()
    terminal.result.return_value = SimpleNamespace(
        status=sim_module.GoalStatus.STATUS_CANCELED
    )
    terminal_callbacks[0](terminal)
    _assert_cancelled_velocity_held_while_planning(bridge, 6)


def test_unmonitored_accepted_goal_latches_unknown(sim_module):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 5
    handle = MagicMock()
    handle.accepted = True
    handle.get_result_async.side_effect = RuntimeError("result channel lost")
    response = MagicMock()
    response.result.return_value = handle

    bridge._goal_response(response, generation=5)

    assert bridge._nav_quiet_unknown is True
    handle.cancel_goal_async.assert_called_once_with()
    assert bridge.nav_status == "failed"


def test_sim_double_cancel_keeps_velocity_held_without_delaying_planning(sim_module):
    """An older unsettled action cannot drive after repeated cancellation."""
    bridge, result_done = _active_goal_cancel_state(sim_module)

    bridge._cancel_nav()
    assert bridge._goal_generation == 7
    _assert_cancelled_velocity_held_while_planning(bridge, 7)

    old_result = MagicMock()
    old_result.result.return_value = SimpleNamespace(
        status=sim_module.GoalStatus.STATUS_CANCELED
    )
    result_done(old_result)

    _assert_cancelled_velocity_held_while_planning(bridge, 7)


def test_stale_conditional_follow_path_does_not_preempt_newer_goal(sim_module):
    bridge = _bridge(sim_module)
    newer_handle = MagicMock()
    bridge._goal_generation = 9
    bridge._goal_handle = newer_handle
    bridge.goal = {"x": 8.0, "y": 9.0, "yaw": 0.2}
    bridge.planned_path = [{"x": 8.0, "y": 9.0}]
    bridge.nav_status = "active"
    bridge.mode = "nav"

    with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
        result = bridge.follow_path(_plan(), expected_generation=8)

    assert result is None
    bridge.path_client.send_goal_async.assert_not_called()
    newer_handle.cancel_goal_async.assert_not_called()
    assert bridge._goal_generation == 9
    assert bridge._goal_handle is newer_handle
    assert bridge.goal == {"x": 8.0, "y": 9.0, "yaw": 0.2}
    assert bridge.planned_path == [{"x": 8.0, "y": 9.0}]
    assert bridge.nav_status == "active"


@pytest.mark.parametrize("frame", ["r0/navigation_frame", "r0/odom"])
def test_follow_path_returns_the_accepted_owned_generation(sim_module, frame):
    bridge = _bridge(sim_module)
    plan = _plan(frame)

    with patch(
        "adapters.exploration.follow_path_goal", return_value=MagicMock()
    ) as convert:
        generation = bridge.follow_path(plan)
        convert.assert_called_once_with(plan)

    assert type(generation) is int
    assert generation == bridge._goal_generation
    assert generation > 0
    bridge.path_client.send_goal_async.assert_called_once()
    assert bridge.nav_status == "active"
    assert bridge.mode == "nav"
    assert bridge.goal["frame_id"] == frame
    assert bridge._follow_path_display == (generation, plan)


def test_stop_while_follow_path_readiness_is_pending_wins_without_blocking(sim_module):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 4
    bridge.nav_status = "active"
    bridge.mode = "nav"
    readiness_entered = threading.Event()
    release_readiness = threading.Event()
    stop_done = threading.Event()
    result = []

    def server_is_ready():
        readiness_entered.set()
        release_readiness.wait(timeout=2.0)
        return True

    bridge.path_client.server_is_ready.side_effect = server_is_ready
    worker = threading.Thread(
        target=lambda: result.append(bridge.follow_path(_plan(), expected_generation=4))
    )
    stopper = threading.Thread(target=lambda: (bridge.stop(), stop_done.set()))
    with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
        worker.start()
        try:
            assert readiness_entered.wait(timeout=2.0)
            stopper.start()
            assert stop_done.wait(timeout=1.0), "stop waited on readiness"
        finally:
            release_readiness.set()
            worker.join(timeout=2.0)
            if stopper.ident is not None:
                stopper.join(timeout=2.0)

    assert not worker.is_alive()
    assert not stopper.is_alive()
    assert result == [None]
    bridge.path_client.send_goal_async.assert_not_called()
    assert bridge.nav_status == "idle"
    assert bridge.mode == "estop"


def test_follow_path_expiry_during_readiness_prevents_send(sim_module, monkeypatch):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 6
    readiness_entered = threading.Event()
    release_readiness = threading.Event()
    result = []
    clock = {"now": 100.0}
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: clock["now"])

    def server_is_ready():
        readiness_entered.set()
        release_readiness.wait(timeout=2.0)
        clock["now"] = 106.0
        return True

    bridge.path_client.server_is_ready.side_effect = server_is_ready
    worker = threading.Thread(
        target=lambda: result.append(
            bridge.follow_path(_plan(), expected_generation=6, not_after=105.0)
        )
    )
    with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
        worker.start()
        try:
            assert readiness_entered.wait(timeout=2.0)
        finally:
            release_readiness.set()
            worker.join(timeout=2.0)

    assert not worker.is_alive()
    assert result == [None]
    bridge.path_client.send_goal_async.assert_not_called()
    assert bridge._goal_generation == 6


def test_stale_readiness_failure_preserves_estop(sim_module):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 10
    bridge.nav_status = "estop"
    bridge.mode = "idle"
    bridge.path_client.server_is_ready.return_value = False

    result = bridge.follow_path(_plan(), expected_generation=9)

    assert result is None
    bridge.path_client.send_goal_async.assert_not_called()
    assert bridge._goal_generation == 10
    assert bridge.nav_status == "estop"
    assert bridge.mode == "idle"


def test_accepted_callback_after_stop_is_canceled_without_resurrecting_state(
    sim_module,
):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 12
    bridge.nav_status = "active"
    bridge.mode = "nav"
    bridge.goal = {"x": 1.0, "y": 2.0, "yaw": 0.1}
    bridge.planned_path = [{"x": 1.0, "y": 2.0}]
    bridge.stop()
    accepted_handle = MagicMock()
    accepted_handle.accepted = True
    future = MagicMock()
    future.result.return_value = accepted_handle

    bridge._goal_response(future, generation=12)

    accepted_handle.cancel_goal_async.assert_called_once_with()
    assert bridge._goal_handle is None
    assert bridge.nav_status == "idle"
    assert bridge.mode == "estop"
    assert bridge.goal is None
    assert bridge.planned_path == []


def test_stale_conditional_cancel_and_status_cannot_change_newer_state(sim_module):
    bridge = _bridge(sim_module)
    newer_handle = MagicMock()
    bridge._goal_generation = 15
    bridge._goal_handle = newer_handle
    bridge.goal = {"x": 3.0, "y": 4.0, "yaw": 0.3}
    bridge.planned_path = [{"x": 3.0, "y": 4.0}]
    bridge.nav_status = "active"
    bridge.mode = "nav"

    assert bridge.cancel_goal_if_current(14) is None
    assert bridge.set_nav_status_if_current(14, "failed") is False
    newer_handle.cancel_goal_async.assert_not_called()
    assert bridge._goal_generation == 15
    assert bridge._goal_handle is newer_handle
    assert bridge.goal == {"x": 3.0, "y": 4.0, "yaw": 0.3}
    assert bridge.planned_path == [{"x": 3.0, "y": 4.0}]
    assert bridge.nav_status == "active"
    assert bridge.mode == "nav"


# -- goal ownership: intentionally unified with ROS 2 hardware --------------
#
# Cancellation closes the velocity relay before planning can proceed. Pending
# objectives report active without waiting for an old action's terminal result.


@pytest.mark.parametrize("pending, status", [(False, "cancelled"), (True, "active")])
def test_sim_conditional_cancel_reports_pending_as_active(sim_module, pending, status):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 3
    bridge.nav_status, bridge.mode = "active", "nav"

    assert bridge.cancel_goal_if_current(3, pending=pending) == 4

    assert bridge._goal_generation == 4
    assert bridge.nav_status == status
    assert bridge.mode == "idle"
    bridge.pub_cmd.publish.assert_called_once()


def test_sim_status_and_pending_writes_hold_velocity_after_unknown_quiet(sim_module):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 3
    bridge.nav_status = "active"
    bridge._nav_quiet_unknown = True

    assert bridge.set_nav_status_if_current(3, "failed") is True
    assert bridge.nav_status == "failed"
    _assert_cancelled_velocity_held_while_planning(bridge, 3)


def test_sim_pending_goal_reports_active(sim_module):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 3
    bridge.nav_status = "failed"

    assert bridge.set_goal_pending_if_current(2) is False
    assert bridge.nav_status == "failed"
    assert bridge.set_goal_pending_if_current(3) is True
    assert bridge.nav_status == "active"
    assert bridge.set_nav_status_if_current(3, "active") is True
    assert bridge.nav_status == "active"


@pytest.mark.parametrize(
    "event, expected_generation",
    [
        ("request_error", 5),
        ("stale_request_error", 4),
        ("unmonitored_accept", 5),
        ("stale_unmonitored_accept", 4),
        ("result_error", 5),
        ("stale_result_error", 4),
        ("unknown_status", 5),
        ("stale_unknown_status", 4),
        ("stalled_result_error", 5),
        ("stalled_unknown_status", 5),
        ("cancel_error", 5),
        ("route_cancel_error", 5),
    ],
)
def test_sim_unknown_monitoring_records_the_affected_goal(
    sim_module, event, expected_generation
):
    bridge = _bridge(sim_module)
    bridge._goal_generation = 5
    handle = MagicMock()
    handle.accepted = True
    bridge._goal_handle = handle
    bridge.nav_status = "active"
    generation = 4 if event.startswith("stale_") else 5
    error = RuntimeError("monitoring lost")

    if event.endswith("request_error"):
        bridge._goal_response(_ImmediateFuture(error), generation)
    elif event.endswith("unmonitored_accept"):
        handle.get_result_async.side_effect = error
        bridge._goal_response(_ImmediateFuture(handle), generation)
    elif event in ("cancel_error", "route_cancel_error"):
        handle.cancel_goal_async.side_effect = error
        if event == "cancel_error":
            bridge._cancel_nav()
            assert bridge._goal_generation == 6
        else:
            assert bridge._fail_route_progress(5, "no progress along the route")
    else:
        if event.startswith("stalled_"):
            bridge._retired_route_handles = [(generation, handle)]
        outcome = error if event.endswith("result_error") else SimpleNamespace(status=0)
        bridge._goal_result(_ImmediateFuture(outcome), generation, handle)

    assert bridge._nav_quiet_unknown is True
    assert getattr(bridge, "_nav_quiet_unknown_generation", None) == expected_generation


def _goal_lock_held_elsewhere(bridge):
    """Whether another thread holds ``bridge._goal_lock`` right now."""
    free = []

    def probe():
        if bridge._goal_lock.acquire(blocking=False):
            bridge._goal_lock.release()
            free.append(True)
        else:
            free.append(False)

    thread = threading.Thread(target=probe)
    thread.start()
    thread.join(timeout=2.0)
    return free == [False]


def test_stop_ends_exploration_under_the_goal_lock(sim_module):
    """An internal bridge.stop() ends exploration in the same goal-lock
    section as the cancel, so a zone-expiry restart (which starts under that
    lock) can never interleave with it (ground-escape re-review)."""
    bridge = _bridge(sim_module)
    held = []
    bridge.exploration = MagicMock()
    bridge.exploration.stop.side_effect = lambda: held.append(
        _goal_lock_held_elsewhere(bridge)
    )
    bridge.stop()
    assert held == [True]


# ------------------------------------------------- spliced local paths (v2)


class _LocalHandle:
    """A FollowPath goal handle that counts cancellations."""

    def __init__(self, cancel_future=None):
        from concurrent.futures import Future

        self.accepted = True
        self.cancel_calls = 0
        self.result = Future()
        self._cancel_future = cancel_future if cancel_future is not None else Future()

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return self._cancel_future

    def get_result_async(self):
        return self.result


def _local_bridge(sim_module, monkeypatch):
    from adapters.test.test_local_motion_fence import Twist

    monkeypatch.setattr(sim_module, "Twist", Twist)
    bridge = _bridge(sim_module)
    emitted = []
    bridge.pub_cmd = SimpleNamespace(publish=emitted.append)
    bridge.cfg["local_motion_fence"] = {
        "qualified": True,
        "max_speed_mps": 1.0,
        "deceleration_mps2": 1.0,
        "latency_s": 0.1,
    }
    bridge._pending_drive = None
    bridge._goal_generation = 4
    bridge.nav_status = "active"  # the executor reserved the generation
    bridge.mode = "nav"
    return bridge, emitted


def _local_splice(bridge, path):
    from concurrent.futures import Future

    response = Future()
    bridge.path_client.send_goal_async.return_value = response
    with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
        generation = bridge.splice_path(path, bridge._goal_generation)
    return generation, response


def _sim_pose(bridge, x, *, delay_s=0.0, clock_s=100.0):
    """Deliver the odom -> base_link TF, stamped ``delay_s`` before now."""
    from adapters.test.test_local_motion_fence import odom_tf, set_ros_clock

    set_ros_clock(bridge.node, clock_s)
    bridge._on_tf(odom_tf("r0", x, clock_s - delay_s))


def _relay(bridge, linear):
    from adapters.test.test_local_motion_fence import twist

    _sim_pose(bridge, 1.0)
    bridge._on_nav_cmd_vel(twist(linear))
    bridge.local_motion_fence_watchdog()


def _local_paths():
    from adapters.local_path import EXTEND
    from adapters.test.test_local_motion_fence import local_path_for, straight

    first = local_path_for(straight(end=10.0), commit_m=8.0)
    second = local_path_for(
        straight(start=0.75, end=10.0),
        commit_m=8.0,
        sequence=2,
        parent=1,
        kind=EXTEND,
    )
    return first, second


def _local_executing(bridge, cancel_future=None):
    first, second = _local_paths()
    handle = _LocalHandle(cancel_future)
    generation, response = _local_splice(bridge, first)
    assert generation == 4
    response.set_result(handle)
    assert bridge._goal_handle is handle
    return generation, handle, second


@pytest.mark.parametrize("trigger", ["stop", "teleop", "fence"])
def test_late_acceptance_cannot_reopen_relay(sim_module, monkeypatch, trigger):
    """Stop, teleop or an invalidation racing a splice's acceptance."""
    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    generation, first, second = _local_executing(bridge)
    _relay(bridge, 0.4)
    assert emitted[-1].linear.x == pytest.approx(0.4)
    assert _local_splice(bridge, second)[0] == generation
    in_flight = bridge.path_client.send_goal_async.return_value
    # The relay stays open while the extension is in flight.
    count = len(emitted)
    _relay(bridge, 0.35)
    assert len(emitted) == count + 1
    assert emitted[-1].linear.x == pytest.approx(0.35)

    mark = len(emitted)
    if trigger == "stop":
        bridge.stop()
    elif trigger == "teleop":
        bridge.drive(0.3, 0.0)
        mark = len(emitted)  # the operator's own command
    else:
        bridge.fence_local_motion("prefix invalidated")
    late_handle = _LocalHandle()
    in_flight.set_result(late_handle)
    for _ in range(5):
        _relay(bridge, 0.4)
    late_handle.result.set_result(
        SimpleNamespace(status=sim_module.GoalStatus.STATUS_CANCELED, result=None)
    )
    _relay(bridge, 0.4)

    emitted_after_stop = [
        value
        for command in emitted[mark:]
        for value in (command.linear.x, command.linear.y, command.angular.z)
    ]
    assert all(v == 0 for v in emitted_after_stop)
    assert late_handle.cancel_calls == 1
    assert first.cancel_calls == 1
    assert bridge._nav_execution_enabled is False
    assert bridge._goal_handle is not late_handle


def test_invalid_prefix_zeroes_before_cancel_ack(sim_module, monkeypatch):
    from concurrent.futures import Future

    from adapters.local_path import BREAK
    from adapters.test.test_local_motion_fence import ZERO, local_path_for, straight

    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    cancel_future = Future()
    generation, first, _second = _local_executing(bridge, cancel_future)
    _relay(bridge, 0.4)
    assert emitted[-1].linear.x == pytest.approx(0.4)

    bridge.fence_local_motion("prefix invalidated at revision 12")

    zero_twist = ZERO
    assert emitted[-1] == zero_twist
    assert cancel_future.done() is False
    assert first.cancel_calls == 1
    count = len(emitted)
    for _ in range(3):
        _relay(bridge, 0.4)  # the controller has not heard the cancel yet
    assert len(emitted) == count
    # Ownership is kept for the replacement; the late result changes nothing.
    first.result.set_result(
        SimpleNamespace(status=sim_module.GoalStatus.STATUS_CANCELED, result=None)
    )
    assert bridge._goal_generation == generation
    assert bridge.nav_status == "active"
    assert getattr(bridge, "_nav_failure_reason", None) is None

    # A BREAK path from the current pose reopens the relay only on acceptance.
    replacement = local_path_for(
        straight(start=1.0, end=8.0), commit_m=4.0, sequence=3, parent=1, kind=BREAK
    )
    assert _local_splice(bridge, replacement)[0] == generation
    _relay(bridge, 0.4)
    assert len(emitted) == count
    bridge.path_client.send_goal_async.return_value.set_result(_LocalHandle())
    _relay(bridge, 0.4)
    assert emitted[-1].linear.x == pytest.approx(0.4)


def test_splice_rejection_fails_the_goal_and_stops_the_executing_path(
    sim_module, monkeypatch
):
    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    generation, first, second = _local_executing(bridge)
    _relay(bridge, 0.4)
    _local_splice(bridge, second)
    rejected = _LocalHandle()
    rejected.accepted = False
    bridge.path_client.send_goal_async.return_value.set_result(rejected)

    assert bridge.nav_status == "failed"
    assert first.cancel_calls == 1
    assert emitted[-1].linear.x == 0
    _relay(bridge, 0.4)
    assert emitted[-1].linear.x == 0


def test_sim_relay_brakes_before_prefix_boundary(sim_module, monkeypatch):
    from adapters.test.test_local_motion_fence import ZERO, twist

    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    _local_executing(bridge)
    for step, (x, expected) in enumerate(((7.0, 0.4), (7.85, None), (7.97, 0.0))):
        _sim_pose(bridge, x, clock_s=100.0 + step)
        bridge._on_nav_cmd_vel(twist(0.4, 0.2))
        if expected is None:
            assert 0 < emitted[-1].linear.x < 0.4
        else:
            assert emitted[-1].linear.x == pytest.approx(expected)
    assert emitted[-1] == ZERO, "angular motion stops at the boundary too"


def test_sim_fence_treats_a_late_delivered_pose_as_stale(sim_module, monkeypatch):
    """Age counts from the TF stamp, not from when the callback ran."""
    from adapters.test.test_local_motion_fence import ZERO, odom_tf, twist

    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    _local_executing(bridge)
    _sim_pose(bridge, 1.0, delay_s=0.8, clock_s=100.0)
    bridge._on_nav_cmd_vel(twist(0.4))
    assert emitted[-1] == ZERO
    _sim_pose(bridge, 1.0, delay_s=0.0, clock_s=100.1)
    bridge._on_nav_cmd_vel(twist(0.4))
    assert emitted[-1].linear.x == pytest.approx(0.4)
    # The transport delay is part of the sample's age.
    assert bridge._local_motion_sample("r0/odom")[2] < 0.05
    _sim_pose(bridge, 1.0, delay_s=0.3, clock_s=100.5)
    assert bridge._local_motion_sample("r0/odom")[2] == pytest.approx(0.3, abs=0.05)
    # An out-of-order transform stamped before the last one is ignored.
    bridge._on_tf(odom_tf("r0", 5.0, 100.0))
    assert bridge._local_pose.value == (1.0, 0.0)


def test_sim_pose_freshness_uses_simulated_elapsed_time(sim_module, monkeypatch):
    from adapters.test.test_local_motion_fence import set_ros_clock, ZERO, twist

    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    _local_executing(bridge)
    wall = [1000.0]
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: wall[0])
    _sim_pose(bridge, 1.0, clock_s=100.0)
    wall[0] += 120.0  # A slow or paused simulator, not stale physics.
    set_ros_clock(bridge.node, 100.2)
    assert bridge._local_motion_sample("r0/odom")[2] == pytest.approx(0.2)
    bridge._on_nav_cmd_vel(twist(0.4))
    assert emitted[-1].linear.x > 0
    set_ros_clock(bridge.node, 100.6)
    bridge._on_nav_cmd_vel(twist(0.4))
    assert emitted[-1] == ZERO
    set_ros_clock(bridge.node, 99.0)  # A reset cannot reuse future-stamped data.
    assert bridge._local_motion_sample("r0/odom") is None


def test_sim_route_progress_deadline_uses_simulated_elapsed_time(
    sim_module, monkeypatch
):
    from adapters.test.test_local_motion_fence import set_ros_clock

    bridge, _ = _local_bridge(sim_module, monkeypatch)
    _local_executing(bridge)
    bridge._route_progress_pose = MagicMock(return_value={"x": 0.0, "y": 0.0})
    bridge._fail_route_progress = MagicMock(return_value=True)
    wall = [1000.0]
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: wall[0])
    set_ros_clock(bridge.node, 100.0)
    assert not bridge.route_progress_watchdog()
    wall[0] += 120.0  # Two minutes of wall time are no simulated time.
    for half in range(1, 59):  # To 129 s, seen pass half a second at a time.
        set_ros_clock(bridge.node, 100.0 + 0.5 * half)
        assert not bridge.route_progress_watchdog()
    bridge._fail_route_progress.assert_not_called()
    fired = []
    for half in range(59, 63):
        set_ros_clock(bridge.node, 100.0 + 0.5 * half)
        fired.append(bridge.route_progress_watchdog())
    assert fired.count(True) == 1
    bridge._fail_route_progress.assert_called_once()


def test_sim_route_progress_counts_on_after_clock_rewind(sim_module, monkeypatch):
    from adapters.test.test_local_motion_fence import set_ros_clock

    bridge, _ = _local_bridge(sim_module, monkeypatch)
    _local_executing(bridge)
    bridge._route_progress_pose = MagicMock(return_value={"x": 0.0, "y": 0.0})
    bridge._fail_route_progress = MagicMock(return_value=True)
    set_ros_clock(bridge.node, 100.0)
    assert not bridge.route_progress_watchdog()
    # The simulation restarts its clock: nothing was seen to pass.
    for half in range(0, 59):
        set_ros_clock(bridge.node, 10.0 + 0.5 * half)
        assert not bridge.route_progress_watchdog()
    bridge._fail_route_progress.assert_not_called()
    fired = []
    for half in range(59, 63):
        set_ros_clock(bridge.node, 10.0 + 0.5 * half)
        fired.append(bridge.route_progress_watchdog())
    assert fired.count(True) == 1
    bridge._fail_route_progress.assert_called_once()


@pytest.mark.parametrize("acceptance", ["accepted", "rejected"])
def test_splice_preempted_result_before_acceptance(sim_module, monkeypatch, acceptance):
    """Nav2 may deliver the replaced goal's result before the new acceptance."""
    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    bridge.exploration = MagicMock()
    generation, first, second = _local_executing(bridge)
    _relay(bridge, 0.4)
    _local_splice(bridge, second)
    in_flight = bridge.path_client.send_goal_async.return_value

    first.result.set_result(
        SimpleNamespace(status=sim_module.GoalStatus.STATUS_ABORTED, result=None)
    )
    assert bridge.nav_status == "active", "held until the splice resolves"
    bridge.exploration.controller_finished.assert_not_called()

    replacement = _LocalHandle()
    replacement.accepted = acceptance == "accepted"
    in_flight.set_result(replacement)
    if acceptance == "accepted":
        assert bridge.nav_status == "active"
        assert bridge._goal_handle is replacement
        assert bridge._nav_execution_enabled is True
        bridge.exploration.controller_finished.assert_not_called()
        _relay(bridge, 0.4)
        assert emitted[-1].linear.x == pytest.approx(0.4)
        assert first.cancel_calls == 0
        assert bridge._goal_generation == generation
    else:
        assert bridge.nav_status == "failed"
        bridge.exploration.controller_finished.assert_called_once_with()
        assert first.cancel_calls == 1
        _relay(bridge, 0.4)
        assert emitted[-1].linear.x == 0
    assert getattr(bridge, "_deferred_results", []) == []
    assert not getattr(bridge, "_pending_splices", ())


def test_sim_route_hold_blocks_the_fence_watchdog(sim_module, monkeypatch):
    """A held route publishes nothing, not even a re-capped command."""
    from adapters.test.test_local_motion_fence import twist

    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    _local_executing(bridge)
    _sim_pose(bridge, 7.0, clock_s=100.0)
    bridge._on_nav_cmd_vel(twist(0.4))
    count = len(emitted)
    bridge._nav_route_blocked = True
    bridge._on_nav_cmd_vel(twist(0.4))
    _sim_pose(bridge, 7.85, clock_s=100.1)
    bridge.local_motion_fence_watchdog()
    assert len(emitted) == count
    # Lifted, the watchdog waits for a fresh controller command.
    bridge._nav_route_blocked = False
    bridge.local_motion_fence_watchdog()
    assert len(emitted) == count
    bridge._on_nav_cmd_vel(twist(0.4))
    assert 0 < emitted[-1].linear.x < 0.4


def _extension(sequence, start):
    from adapters.local_path import EXTEND
    from adapters.test.test_local_motion_fence import local_path_for, straight

    return local_path_for(
        straight(start=start, end=start + 10.0),
        commit_m=8.0,
        sequence=sequence,
        parent=sequence - 1,
        kind=EXTEND,
    )


def test_splice_overlapping_extensions_keep_preemption_results_pending(
    sim_module, monkeypatch
):
    """A, then B and C sent before B's acceptance; B's result precedes C's."""
    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    bridge.exploration = MagicMock()
    generation, first, _second = _local_executing(bridge)
    _relay(bridge, 0.4)
    _local_splice(bridge, _extension(2, 0.5))
    b_response = bridge.path_client.send_goal_async.return_value
    _local_splice(bridge, _extension(3, 0.75))
    c_response = bridge.path_client.send_goal_async.return_value

    b = _LocalHandle()
    b_response.set_result(b)
    assert bridge._goal_handle is b
    preempted = SimpleNamespace(
        status=sim_module.GoalStatus.STATUS_ABORTED, result=None
    )
    first.result.set_result(preempted)
    b.result.set_result(preempted)
    assert bridge.nav_status == "active", "B's result waits for C"
    bridge.exploration.controller_finished.assert_not_called()

    c = _LocalHandle()
    c_response.set_result(c)
    assert bridge._goal_handle is c
    assert bridge.nav_status == "active"
    assert bridge._goal_generation == generation
    assert bridge._nav_execution_enabled is True
    bridge.exploration.controller_finished.assert_not_called()
    _relay(bridge, 0.4)
    assert emitted[-1].linear.x == pytest.approx(0.4)
    assert first.cancel_calls == b.cancel_calls == c.cancel_calls == 0
    assert getattr(bridge, "_deferred_results", []) == []
    assert not getattr(bridge, "_pending_splices", ())


@pytest.mark.parametrize("stale", ["STATUS_SUCCEEDED", "STATUS_ABORTED"])
def test_splice_stale_result_after_many_replacements_is_ignored(
    sim_module, monkeypatch, stale
):
    """More replacements than any bounded cache: old results still settle."""
    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    bridge.exploration = MagicMock()
    generation, first, _second = _local_executing(bridge)
    handles = [first]
    for sequence in range(2, 12):  # ten replacements, results withheld
        _local_splice(bridge, _extension(sequence, 0.05 * sequence))
        handle = _LocalHandle()
        bridge.path_client.send_goal_async.return_value.set_result(handle)
        assert bridge._goal_handle is handle
        handles.append(handle)

    for old in handles[:-1]:
        old.result.set_result(
            SimpleNamespace(status=getattr(sim_module.GoalStatus, stale), result=None)
        )

    assert bridge.nav_status == "active"
    assert bridge._goal_handle is handles[-1]
    assert bridge._goal_generation == generation
    bridge.exploration.controller_finished.assert_not_called()
    _relay(bridge, 0.4)
    assert emitted[-1].linear.x == pytest.approx(0.4)
    # The current goal's own result still ends it.
    handles[-1].result.set_result(
        SimpleNamespace(status=getattr(sim_module.GoalStatus, stale), result=None)
    )
    assert bridge.nav_status != "active"
    bridge.exploration.controller_finished.assert_called_once_with()


@pytest.mark.parametrize(
    "marks, controller",
    [
        ((False, False), "FollowPath"),
        ((True, False), "FollowReversePath"),
        ((True, True), "FollowReversePath"),
    ],
)
def test_only_a_path_mgg_marks_reverse_goes_to_the_controller_that_may_reverse(
    sim_module, marks, controller
):
    """FollowPath never reverses (nav2_params_v2.yaml): the robot backs up
    only where MGG says so, never on a path MGG marks forward."""
    local = SimpleNamespace(plan=_plan(), reverse=marks)
    goal = sim_module.RobotBridge._local_path_goal(None, local)
    assert goal.controller_id == controller
