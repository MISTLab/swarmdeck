"""Isolated recorded-projection and existing-wire recovery candidate controls."""

import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from adapters.test.test_local_execution import local_rig, begin, wire
from adapters.local_path import local_path, START
from adapters.local_motion_fence import (
    bridge_local_fence,
    local_fence_command,
    local_fence_tick,
)
from adapters.test.test_local_motion_fence import Twist
from adapters.route_progress import (
    RouteProgress,
    advance_route_progress,
    AmbiguousRouteProgress,
)

FIXTURES = json.loads(
    (
        Path(__file__).parent / "fixtures/local_ambiguity/common20-robot1.json"
    ).read_text()
)


def ns(value):
    if isinstance(value, dict):
        return NS(**{k: ns(v) for k, v in value.items()})
    if isinstance(value, list):
        return [ns(v) for v in value]
    return value


def pose(record):
    p = record["odom"]["pose"]["pose"]["position"]
    return p["x"], p["y"]


def seed(path, distance):
    spatial = planar = 0.0
    for i, (a, b) in enumerate(zip(path.poses, path.poses[1:])):
        length = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
        xy = math.dist((a.x, a.y), (b.x, b.y))
        if spatial + length >= distance and length > 0:
            return RouteProgress(i, planar + (distance - spatial) / length * xy, 0.0)
        spatial += length
        planar += xy
    raise AssertionError("recorded distance outside path")


@pytest.mark.parametrize(
    "item",
    [x for x in FIXTURES if x["robot"] == "robot_1"],
    ids=lambda x: str(x["after"]["path"]["sequence_id"]),
)
def test_recorded_splice_recovers_same_session_after_stop(local_rig, monkeypatch, item):
    bridge, executor, clients = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig)
    session, request, goal = (
        executor.session_id,
        executor.request_id,
        executor.goal.copy(),
    )
    old = ns(item["before"]["path"])
    new = ns(item["after"]["path"])
    for msg in (old, new):
        msg.session_id = session
        msg.request_id = request
        msg.epoch = 1
        msg.header.frame_id = "odom"
    old.kind = START
    old.extends_sequence_id = 0
    bridge._local_motion_sample.return_value = (pose(item["before"]), 0.0, 0.0)
    executor.on_local_path(old)
    executor.splicer._progress = seed(
        executor.path, item["screen"]["before_progress_m"]
    )
    bridge._local_motion_sample.return_value = (pose(item["after"]), 0.1, 0.0)
    bridge.fence_local_motion.reset_mock()
    executor.on_local_path(new)
    assert executor._recovering and executor.path is None
    assert (
        bridge.fence_local_motion.call_args.args[0]
        == "invalid path: ambiguous route progress"
    )
    reports = [
        c.args[0] for c in executor.feedback_publisher.publish.call_args_list[-2:]
    ]
    assert [(r.state, r.sequence_id) for r in reports] == [
        ("idle", 0),
        ("refused", new.sequence_id),
    ]
    assert executor._retry_count == 1
    # A descendant already in flight is refused while stopped recovery owns motion.
    delayed = copy.deepcopy(new)
    delayed.sequence_id += 1
    delayed.extends_sequence_id = new.sequence_id
    calls = bridge.splice_path.call_count
    executor.on_local_path(delayed)
    assert bridge.splice_path.call_count == calls
    assert executor.feedback_publisher.publish.call_args.args[0].state == "refused"
    clock[0] = 101.0
    for sample in (
        None,
        (pose(item["after"]), None, 0.0),
        (pose(item["after"]), float("nan"), 0.0),
        (pose(item["after"]), 0.1, 0.0),
        (pose(item["after"]), 0.0, 1.0),
    ):
        bridge._local_motion_sample.return_value = sample
        executor.tick(clock[0])
        assert executor._recovering
    bridge._local_motion_sample.return_value = (pose(item["after"]), 0.0, 0.0)
    executor.tick(clock[0])
    assert not executor._recovering
    # Existing native IDLE/refusal contract produces START. This adapter control
    # supplies that response at the actual stopped pose; native production is
    # independently covered by StaleFeedbackCannotMoveTheTipBack.
    x, y = pose(item["after"])
    fresh = wire(
        executor, sequence=new.sequence_id + 2, points=[x, x + 1, x + 2], commit=2.0
    )
    for p in fresh.poses:
        p.position.y = y
    executor.on_local_path(fresh)
    assert executor.path.sequence_id == fresh.sequence_id
    assert executor.splicer.observe((x, y)) == pytest.approx(0.0)
    assert (
        executor.session_id == session
        and executor.request_id == request
        and executor.goal == goal
    )
    assert executor._retry_count == 1
    executor.progress_ambiguous()
    assert executor._retry_count == 2
    clock[0] += 1
    executor.tick(clock[0])
    executor.progress_ambiguous()
    assert not executor.active and "exhausted" in executor.reason


@pytest.mark.parametrize("watchdog", [False, True])
def test_command_or_watchdog_ambiguity_cancels_before_zero_output(
    local_rig, monkeypatch, watchdog
):
    bridge, executor, _ = local_rig
    begin(local_rig)
    msg = wire(executor, points=[0, 0.2, 0.2, 0, 0], prefix=5, commit=0.7)
    for p, y in zip(msg.poses, [0, 0, 0.2, 0.2, 0.1]):
        p.position.y = y
    path = local_path(msg, "odom")
    fence = bridge_local_fence(bridge)
    fence.arm(executor.session_id, path)
    fence._progress = RouteProgress(0, 0.0, 0.0)
    executor.path = path
    bridge._local_motion_sample.return_value = ((0.0, 0.1), 0.0, 0.0)
    bridge._nav_execution_enabled = True
    bridge._nav_route_blocked = False
    bridge.pub_cmd = Mock()
    cmd = Twist()
    cmd.linear.x = 0.3
    fence.last_output = cmd
    if watchdog:
        assert local_fence_tick(bridge, 100.0)
        output = bridge.pub_cmd.publish.call_args.args[0]
    else:
        output = local_fence_command(bridge, cmd, 100.0)
    assert output.linear.x == 0.0 and output.angular.z == 0.0
    assert fence.invalidated and executor._recovering
    bridge.fence_local_motion.assert_called_once()
    assert (
        fence._progress.distance_m == 0.0
    )  # Last observation retained, NEVER returned as safe current arc.


def test_sparse_hairpin_public_projection_unchanged_local_unknown():
    points = ((0.0, 0.0), (0.2, 0.0), (0.2, 0.2), (0.0, 0.2), (0.0, 0.1))
    previous = advance_route_progress(points, (0.0, 0.0))
    assert advance_route_progress(
        points, (0.0, 0.1), previous
    ).distance_m == pytest.approx(0.7)
    with pytest.raises(AmbiguousRouteProgress):
        advance_route_progress(points, (0.0, 0.1), previous, reject_ambiguous=True)


def test_normal_dense_bent_and_sparse_straight_controls():
    points = ((0.0, 0.0), (0.2, 0.0), (0.2, 0.2), (0.0, 0.2), (0.0, 0.1))
    previous = advance_route_progress(points, points[0])
    distance = 0.0
    for a, b in zip(points, points[1:]):
        for k in range(1, 11):
            fraction = k / 10
            p = tuple(u + fraction * (v - u) for u, v in zip(a, b))
            previous = advance_route_progress(
                points, p, previous, reject_ambiguous=True
            )
            assert previous.distance_m == pytest.approx(
                distance + fraction * math.dist(a, b)
            )
        distance += math.dist(a, b)
    points = tuple((i * 0.1, 0.0) for i in range(31))
    assert advance_route_progress(
        points, (2.0, 0.03), RouteProgress(0, 0.0, 0.0), reject_ambiguous=True
    ).distance_m == pytest.approx(2.0)


def test_foreign_session_cannot_cancel_and_missing_stop_times_out(
    local_rig, monkeypatch
):
    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig)
    executor.on_local_path(wire(executor))
    bridge.fence_local_motion.reset_mock()
    foreign = wire(executor, sequence=6, kind=1, parent=5)
    foreign.session_id = "foreign"
    executor.on_local_path(foreign)
    bridge.fence_local_motion.assert_not_called()
    executor.progress_ambiguous()
    bridge._local_motion_sample.return_value = None
    clock[0] = executor._recover_deadline
    executor.tick(clock[0])
    assert not executor.active
    assert executor.reason == "local controller recovery timed out"


def test_invalidated_old_session_fence_cannot_cancel_new_session(local_rig):
    bridge, executor, _ = local_rig
    begin(local_rig)
    msg = wire(executor, points=[0, 0.2, 0.2, 0, 0], prefix=5, commit=0.7)
    for p, y in zip(msg.poses, [0, 0, 0.2, 0.2, 0.1]):
        p.position.y = y
    path = local_path(msg, "odom")
    fence = bridge_local_fence(bridge)
    fence.arm(executor.session_id, path)
    fence._progress = RouteProgress(0, 0.0, 0.0)
    fence.invalidate()
    begin(local_rig)
    bridge.fence_local_motion.reset_mock()
    bridge._local_motion_sample.return_value = ((0.0, 0.1), 0.0, 0.0)
    cmd = Twist()
    cmd.linear.x = 0.3
    assert local_fence_command(bridge, cmd).linear.x == 0.0
    bridge.fence_local_motion.assert_not_called()
    assert not executor._recovering


@pytest.mark.parametrize(
    "entry",
    json.loads(
        (
            Path(__file__).parent
            / "fixtures/local_ambiguity/native-recovery-starts.json"
        ).read_text()
    ),
    ids=lambda x: str(x["recorded_sequence"]),
)
def test_native_core_fresh_start_wire_after_existing_idle_refusal(
    local_rig, monkeypatch, entry
):
    from adapters.local_path import LocalPathSplicer

    bridge, executor, _ = local_rig
    clock = [100.0]
    monkeypatch.setattr("adapters.local_execution.time.monotonic", lambda: clock[0])
    begin(local_rig)
    fresh = ns(entry["path"])
    executor.session_id = fresh.session_id
    executor.request_id = fresh.request_id
    executor._epoch = fresh.epoch
    executor.splicer = LocalPathSplicer(fresh.session_id)
    p = fresh.poses[0].position
    xy = (p.x, p.y)
    initial = wire(
        executor,
        sequence=fresh.sequence_id - 2,
        epoch=fresh.epoch,
        points=[p.x, p.x + 1, p.x + 2],
    )
    for position in initial.poses:
        position.position.y = p.y
    bridge._local_motion_sample.return_value = (xy, 0.0, 0.0)
    executor.on_local_path(initial)
    executor.progress_ambiguous()
    delayed = copy.deepcopy(initial)
    delayed.kind = 1
    delayed.sequence_id += 1
    delayed.extends_sequence_id = initial.sequence_id
    executor.on_local_path(delayed)
    feedback = [
        call.args[0] for call in executor.feedback_publisher.publish.call_args_list[-2:]
    ]
    assert [(r.state, r.sequence_id) for r in feedback] == [
        ("idle", 0),
        ("refused", delayed.sequence_id),
    ]
    clock[0] += 1
    executor.tick(clock[0])
    executor.on_local_path(
        fresh
    )  # Exact native serialization, no identity/geometry rewrite.
    assert executor.path.sequence_id == fresh.sequence_id
    assert executor.splicer.observe(xy) == pytest.approx(0.0)
    assert bridge.splice_path.call_args.args[0] == local_path(fresh, "odom")


def test_sim_stop_requires_post_cancel_speed_not_only_fresh_pose(
    sim_module, monkeypatch
):
    from adapters.test.test_adapter_sim_goals import _local_bridge
    from adapters.local_motion_fence import StampedSample

    bridge, _ = _local_bridge(sim_module, monkeypatch)
    monkeypatch.setattr(sim_module, "ros_clock_seconds", lambda node: 10.2)
    bridge.navigation_frame = "r0/odom"
    bridge._local_pose = StampedSample((1.0, 0.0), 10.1, 100.1)
    bridge._local_speed = StampedSample((0.0,), 9.9, 99.9)
    assert bridge._local_motion_sample("r0/odom") is not None
    assert bridge._local_motion_sample("r0/odom", after=10.0) is None
    bridge._local_speed = StampedSample((0.0,), 10.1, 100.1)
    assert bridge._local_motion_sample("r0/odom", after=10.0) == (
        (1.0, 0.0),
        0.0,
        pytest.approx(0.1),
    )
    assert bridge._local_motion_sample("wrong-frame", after=10.0) is None


def test_ambiguity_cancels_inflight_controller_acceptance(
    local_rig, sim_module, monkeypatch
):
    from concurrent.futures import Future
    from unittest.mock import patch
    from adapters.test.test_adapter_sim_goals import _local_bridge, _LocalHandle

    bridge, emitted = _local_bridge(sim_module, monkeypatch)
    _, executor, clients = local_rig
    executor.bridge = bridge
    bridge.local_executor = executor
    bridge._local_motion_sample = Mock(return_value=((0.0, 0.0), 0.0, 0.0))
    bridge.navigation_frame = "odom"
    executor.begin("FOLLOW_ROUTE", 4, goal={"x": 8.0}, tolerance_m=0.3)
    from adapters.test.test_local_execution import accept

    accept(clients)
    response = Future()
    bridge.path_client.send_goal_async.return_value = response
    with patch("adapters.exploration.follow_path_goal", return_value=Mock()):
        executor.on_local_path(wire(executor))
    executor.progress_ambiguous()
    assert emitted[-1].linear.x == 0.0
    handle = _LocalHandle()
    response.set_result(handle)
    assert handle.cancel_calls == 1
    assert not bridge._nav_execution_enabled
    assert bridge._goal_handle is not handle
    assert executor._recovering


def test_prestart_ambiguity_is_inert(local_rig):
    bridge, executor, _ = local_rig
    executor.progress_ambiguous()
    assert not executor.active
    bridge.fence_local_motion.assert_not_called()


from adapters.test.test_adapter_ros2 import mod as hardware_mod


def test_hardware_stop_requires_post_cancel_actual_odom(hardware_mod, monkeypatch):
    from adapters.test.test_adapter_ros2 import _local_hardware
    from adapters.local_motion_fence import StampedSample

    bridge, _ = _local_hardware(hardware_mod, monkeypatch)
    monkeypatch.setattr(hardware_mod.time, "monotonic", lambda: 100.2)
    bridge._odom_frame = "r0/odom"
    bridge._local_pose = StampedSample((1.0, 0.0, 0.0), 10.0, 99.9)
    assert bridge._local_motion_sample("r0/odom") is not None
    assert bridge._local_motion_sample("r0/odom", after=100.0) is None
    bridge._local_pose = StampedSample((1.0, 0.0, 0.0), 10.2, 100.1)
    assert bridge._local_motion_sample("r0/odom", after=100.0) == (
        (1.0, 0.0),
        0.0,
        pytest.approx(0.1),
    )
    assert bridge._local_motion_sample("wrong-frame", after=100.0) is None
