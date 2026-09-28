"""Execution-time peer separation: stop a route before two robots meet.

Run 12 (sim ~716 s): Scout robot_2 and Spot robot_3 held endpoint leases
~50 m apart on routes through the same corridor and met head-on. Ground
truth then shows them 0.86 m apart (their half-length sum) for 25 s while
Scout was pushed backwards. MGG pins peer discs once per planning request;
nothing re-checked the driven path against moving peers. These tests cover
the pure monitor, the simulation bridge's watchdog wiring and the run-12
head-on approach between two simulated bridges.
"""

from __future__ import annotations

import math
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import pytest

from adapters.exploration import (
    PlannerPath,
    PlannerPose,
    is_physical_no_progress_failure,
)
from adapters.navigation_result import is_recoverable_controller_failure
from adapters.peer_separation import (
    DEFAULT_STOP_MARGIN_M,
    PeerSeparationMonitor,
    is_peer_yield,
    peer_yield_hold_s,
    yielded_peer,
)

SCOUT_HALF_M = 0.612 / 2.0
SPOT_HALF_M = 1.100 / 2.0
HALVES = {"robot_2": SCOUT_HALF_M, "robot_3": SPOT_HALF_M}


def _path(start, end, frame="r0/odom", step=0.25):
    count = max(2, int(round(math.dist(start, end) / step)) + 1)
    poses = tuple(
        PlannerPose(
            start[0] + (end[0] - start[0]) * i / (count - 1),
            start[1] + (end[1] - start[1]) * i / (count - 1),
            0.0,
            0.0,
            0.0,
            0.0,
            1.0,
        )
        for i in range(count)
    )
    return PlannerPath(frame, 1, poses)


def _scout():
    return PeerSeparationMonitor(SCOUT_HALF_M, HALVES)


# ------------------------------------------------------------ pure monitor


def test_default_stop_distance_is_both_half_lengths_plus_half_a_metre():
    monitor = _scout()
    assert DEFAULT_STOP_MARGIN_M == 0.5
    assert monitor.stop_distance_m("robot_3") == pytest.approx(0.306 + 0.55 + 0.5)
    # An unknown peer is assumed to be the longest platform known.
    assert monitor.stop_distance_m("robot_9") == pytest.approx(0.306 + 0.55 + 0.5)
    fixed = PeerSeparationMonitor(SCOUT_HALF_M, HALVES, stop_distance_m=2.0)
    assert fixed.stop_distance_m("robot_3") == 2.0


def test_peer_ahead_on_the_path_within_the_stop_distance_triggers():
    monitor = _scout()
    path = _path((0.0, 0.0), (5.0, 0.0))
    verdict = monitor.observe(
        10.0, {"x": 0.0, "y": 0.0}, {"robot_3": (1.2, 0.3, 9.9)}, path=path
    )
    assert verdict is not None and verdict.peer_id == "robot_3"
    assert verdict.ahead
    assert verdict.distance_m == pytest.approx(math.hypot(1.2, 0.3))
    reason = verdict.reason()
    assert reason.startswith("yielding to peer robot_3")
    assert is_peer_yield(reason) and yielded_peer(reason) == "robot_3"


def test_no_verdict_without_an_active_route_or_outside_the_stop_distance():
    monitor = _scout()
    path = _path((0.0, 0.0), (5.0, 0.0))
    here = {"x": 0.0, "y": 0.0}
    assert (
        monitor.observe(1.0, here, {"robot_3": (1.2, 0.0, 1.0)}, active=False) is None
    )
    assert monitor.observe(1.0, here, {"robot_3": (1.4, 0.0, 1.0)}, path=path) is None


def test_direction_of_travel_follows_the_path_not_the_heading():
    """A reversing robot travels along its path, whatever way it faces."""
    monitor = _scout()
    reverse = _path((0.0, 0.0), (-5.0, 0.0))
    facing_away = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    verdict = monitor.observe(
        1.0, facing_away, {"robot_3": (-1.2, 0.0, 1.0)}, path=reverse
    )
    assert verdict is not None and verdict.ahead
    assert (
        _scout().observe(1.0, facing_away, {"robot_3": (1.2, 0.0, 1.0)}, path=reverse)
        is None
    )


def test_heading_is_the_direction_of_travel_without_a_usable_path():
    monitor = _scout()
    verdict = monitor.observe(
        1.0, {"x": 0.0, "y": 0.0, "yaw": math.pi / 2}, {"robot_3": (0.0, 1.2, 1.0)}
    )
    assert verdict is not None and verdict.ahead


def test_peer_outside_the_sixty_degree_cone_triggers_only_while_closing():
    path = _path((0.0, 0.0), (5.0, 0.0))
    beside = (0.3, 1.2)  # ~76 degrees off the direction of travel
    monitor = _scout()
    for step in range(10):
        verdict = monitor.observe(
            0.1 * step,
            {"x": 0.0, "y": 0.0},
            {"robot_3": (*beside, 0.1 * step)},
            path=path,
        )
        assert verdict is None, "a stationary peer abeam is not closing"
    # The same peer now drives towards the robot.
    verdict = None
    for step in range(10, 20):
        y = beside[1] - 0.03 * (step - 9)
        verdict = monitor.observe(
            0.1 * step,
            {"x": 0.0, "y": 0.0},
            {"robot_3": (0.3, y, 0.1 * step)},
            path=path,
        )
        if verdict is not None:
            break
    assert verdict is not None and verdict.closing and not verdict.ahead


def test_a_receding_peer_behind_does_not_trigger():
    monitor = _scout()
    path = _path((0.0, 0.0), (10.0, 0.0))
    for step in range(40):
        t = 0.05 * step
        x = 0.6 * t
        peer_x = x - 1.0 - 0.6 * t  # behind, driving the other way
        verdict = monitor.observe(
            t, {"x": x, "y": 0.0}, {"robot_3": (peer_x, 0.0, t)}, path=path
        )
        assert verdict is None


def test_a_closing_peer_behind_triggers():
    """A peer catching up from behind is closing the gap."""
    monitor = _scout()
    path = _path((0.0, 0.0), (10.0, 0.0))
    verdict = None
    for step in range(40):
        t = 0.05 * step
        verdict = monitor.observe(
            t, {"x": 0.0, "y": 0.0}, {"robot_3": (-2.0 + 0.6 * t, 0.0, t)}, path=path
        )
        if verdict is not None:
            break
    assert verdict is not None and verdict.closing and not verdict.ahead


def test_stale_peer_poses_are_ignored():
    monitor = _scout()
    path = _path((0.0, 0.0), (5.0, 0.0))
    stale = {"robot_3": (1.0, 0.0, 6.9)}
    assert monitor.observe(10.0, {"x": 0.0, "y": 0.0}, stale, path=path) is None
    fresh = {"robot_3": (1.0, 0.0, 7.1)}
    assert monitor.observe(10.0, {"x": 0.0, "y": 0.0}, fresh, path=path) is not None


def test_nearest_triggering_peer_is_reported():
    monitor = _scout()
    path = _path((0.0, 0.0), (5.0, 0.0))
    peers = {"robot_1": (1.3, 0.0, 1.0), "robot_3": (1.0, 0.0, 1.0)}
    verdict = monitor.observe(1.0, {"x": 0.0, "y": 0.0}, peers, path=path)
    assert verdict.peer_id == "robot_3"


def test_yield_reason_is_neither_a_stall_nor_a_controller_failure():
    reason = "yielding to peer robot_3 (1.30 m ahead; stop distance 1.36 m)"
    assert is_peer_yield(reason)
    assert not is_physical_no_progress_failure(reason)
    assert not is_recoverable_controller_failure(reason)
    assert not is_peer_yield("no progress along the route for 30 s")
    assert not is_peer_yield(None)
    assert yielded_peer("Failed to make progress") is None


def test_lower_robot_id_holds_longer_so_the_other_replans_first():
    assert peer_yield_hold_s("robot_3", "robot_2", 2.0) == 2.0
    assert peer_yield_hold_s("robot_2", "robot_3", 2.0) == 4.0
    # Numeric order, not string order.
    assert peer_yield_hold_s("robot_10", "robot_9", 2.0) == 2.0
    assert peer_yield_hold_s("robot_9", "robot_10", 2.0) == 4.0
    assert peer_yield_hold_s("robot_2", None, 2.0) == 2.0


def test_coordinator_peer_poses_keep_ids_and_receipt_times_in_the_robots_frame():
    from adapters.peer_coordination import PeerCoordinator, deployment_transform

    coordinator = PeerCoordinator.__new__(PeerCoordinator)
    coordinator.clock = lambda: 100.0
    coordinator.deployment_from_map = deployment_transform(
        {"x": 10.0, "y": 0.0, "yaw": math.pi / 2}
    )
    coordinator.peer_positions = {
        "robot_1": (10.0, 2.0, 99.0),
        "robot_2": (0.0, 0.0, 96.0),  # silent for 4 s
    }
    poses = coordinator.peer_poses_in_map()
    assert list(poses) == ["robot_1"]
    assert poses["robot_1"] == pytest.approx((2.0, 0.0, 99.0))
    assert coordinator.peer_positions_in_map() == [pytest.approx((2.0, 0.0))]
    coordinator.deployment_from_map = None
    assert coordinator.peer_poses_in_map() == {}


# ------------------------------------------------------ simulation bridges


class _PeerFeed:
    """A coordinator's peer poses: each robot's position as last published.

    Coordination publishes every 0.5 s, from the 0.2 s exploration tick, so a
    received pose is up to 0.6 s old.
    """

    PERIOD_S = 0.6

    def __init__(self, clock):
        self.clock = clock
        self.published = {}
        self.bridges = {}

    def add(self, bridge, phase):
        self.bridges[bridge.id] = (bridge, phase)

    def tick(self):
        now = self.clock[0]
        for robot, (bridge, phase) in self.bridges.items():
            last = self.published.get(robot)
            due = phase if last is None else last[2] + self.PERIOD_S
            if now + 1e-9 >= due:
                pose = bridge.pose
                self.published[robot] = (pose["x"], pose["y"], now)

    def coordinator_for(self, robot):
        return NS(
            peer_poses_in_map=lambda: {
                peer: value
                for peer, value in self.published.items()
                if peer != robot and self.clock[0] - value[2] <= 3.0
            }
        )


def _bridge_for(sim_module, robot, platform_half, pose, path, feed):
    from test_route_progress import _sim_bridge, _submit

    bridge = _sim_bridge(sim_module, route_progress_timeout_s=0)
    bridge.id = robot
    bridge.navigation_frame = f"{robot}/odom"
    bridge.pose = dict(pose)
    bridge._odom_to_base = None
    bridge._odom_topic_pose = bridge.pose
    bridge._peer_separation = PeerSeparationMonitor(platform_half, HALVES)
    bridge.exploration = NS(
        coordinator=feed.coordinator_for(robot),
        controller_accepted=lambda _generation: None,
        controller_finished=lambda: None,
        active=False,
    )
    generation, handle = _submit(bridge, path)
    return bridge, generation, handle


@pytest.fixture
def clock(sim_module, monkeypatch):
    clock = [1000.0]
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: clock[0])
    return clock


@pytest.mark.parametrize("phase", [0.0, 0.1, 0.25, 0.4, 0.55])
@pytest.mark.parametrize("gap", [6.0, 6.13, 6.27])
def test_run12_head_on_approach_stops_both_robots_before_contact(
    sim_module, clock, phase, gap
):
    """Scout robot_2 and Spot robot_3 driving at each other at 0.6 m/s."""
    feed = _PeerFeed(clock)
    scout, scout_gen, scout_handle = _bridge_for(
        sim_module,
        "robot_2",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        _path((0.0, 0.0), (12.0, 0.0), frame="robot_2/odom"),
        feed,
    )
    spot, spot_gen, spot_handle = _bridge_for(
        sim_module,
        "robot_3",
        SPOT_HALF_M,
        {"x": gap, "y": 0.0, "yaw": math.pi},
        _path((gap, 0.0), (gap - 12.0, 0.0), frame="robot_3/odom"),
        feed,
    )
    feed.add(scout, clock[0])
    feed.add(spot, clock[0] + phase)
    closest = math.inf
    for _ in range(400):  # 20 s at the 20 Hz watchdog rate
        clock[0] += 0.05
        feed.tick()
        for bridge in (scout, spot):
            bridge.note_link_activity()
            bridge._watchdogs()
        # The controller drives only while its goal is active; a cancelled
        # goal and a zero Twist stop the robot.
        if scout.nav_status == "active":
            scout.pose["x"] += 0.6 * 0.05
        if spot.nav_status == "active":
            spot.pose["x"] -= 0.6 * 0.05
        closest = min(closest, spot.pose["x"] - scout.pose["x"])
    assert closest > SCOUT_HALF_M + SPOT_HALF_M
    assert closest < SCOUT_HALF_M + SPOT_HALF_M + DEFAULT_STOP_MARGIN_M
    for bridge, generation, handle, peer in (
        (scout, scout_gen, scout_handle, "robot_3"),
        (spot, spot_gen, spot_handle, "robot_2"),
    ):
        assert bridge.nav_status == "failed"
        assert yielded_peer(bridge._nav_failure_reason) == peer
        handle.cancel_goal_async.assert_called_once()
        assert bridge._goal_generation == generation, "recovery keeps ownership"
        # A yield never reverses: no wedge escape, no tilt retreat.
        assert bridge._escape_from is None and bridge.mode == "idle"
        zero = [
            c
            for c in bridge.pub_cmd.publish.call_args_list
            if getattr(getattr(c.args[0], "linear", None), "x", 0.0) == 0.0
        ]
        assert zero, "the cancellation publishes a zero Twist"
        assert not any(
            getattr(getattr(c.args[0], "linear", None), "x", 0.0) < 0.0
            for c in bridge.pub_cmd.publish.call_args_list
        )


def test_sim_watchdog_ignores_peers_without_an_active_route(sim_module, clock):
    feed = _PeerFeed(clock)
    bridge, _generation, handle = _bridge_for(
        sim_module,
        "robot_2",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        _path((0.0, 0.0), (5.0, 0.0), frame="robot_2/odom"),
        feed,
    )
    feed.published["robot_3"] = (1.0, 0.0, clock[0])
    bridge.cancel()
    bridge.note_link_activity()
    bridge._watchdogs()
    handle.cancel_goal_async.assert_called_once()  # by cancel(), not a yield
    assert bridge.nav_status == "cancelled"


def test_sim_watchdog_without_a_monitor_or_coordinator_is_inert(sim_module, clock):
    from test_route_progress import _plan, _sim_bridge, _submit

    bridge = _sim_bridge(sim_module, route_progress_timeout_s=0)
    _generation, handle = _submit(bridge, _plan())
    bridge._watchdogs()  # No _peer_separation at all.
    bridge._peer_separation = PeerSeparationMonitor(SCOUT_HALF_M, HALVES)
    bridge._watchdogs()  # No exploration coordinator: no peer poses.
    handle.cancel_goal_async.assert_not_called()
    assert bridge.nav_status == "active"


def test_late_cancelled_result_does_not_relabel_the_yield(sim_module, clock):
    feed = _PeerFeed(clock)
    bridge, generation, handle = _bridge_for(
        sim_module,
        "robot_2",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        _path((0.0, 0.0), (5.0, 0.0), frame="robot_2/odom"),
        feed,
    )
    feed.published["robot_3"] = (1.0, 0.0, clock[0])
    bridge.note_link_activity()
    bridge._watchdogs()
    reason = bridge._nav_failure_reason
    assert is_peer_yield(reason)
    outcome = NS(status=sim_module.GoalStatus.STATUS_CANCELED, result=None)
    from test_route_progress import _ImmediateFuture

    bridge._goal_result(_ImmediateFuture(outcome), generation, handle)
    assert bridge.nav_status == "failed" and bridge._nav_failure_reason == reason


def test_an_earlier_yields_late_cancel_cannot_relabel_a_later_yield(sim_module, clock):
    """H1 yields; its replacement H2, same goal generation, yields too; then
    H1's CANCELED result arrives late. Both results settle quietly."""
    from test_route_progress import _ImmediateFuture, _submit

    feed = _PeerFeed(clock)
    bridge, generation, first = _bridge_for(
        sim_module,
        "robot_2",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        _path((0.0, 0.0), (5.0, 0.0), frame="robot_2/odom"),
        feed,
    )
    feed.published["robot_3"] = (0.5, 0.0, clock[0])
    bridge.note_link_activity()
    bridge._watchdogs()
    assert is_peer_yield(bridge._nav_failure_reason)
    first.cancel_goal_async.assert_called_once()

    replanned, second = _submit(
        bridge,
        _path((0.0, 0.0), (5.0, 0.5), frame="robot_2/odom"),
        expected_generation=generation,
    )
    assert replanned == generation
    clock[0] += 0.05
    feed.published["robot_3"] = (0.5, 0.0, clock[0])
    bridge._watchdogs()
    assert bridge.nav_status == "failed"
    later = bridge._nav_failure_reason
    assert is_peer_yield(later)
    second.cancel_goal_async.assert_called_once()

    cancelled = NS(status=sim_module.GoalStatus.STATUS_CANCELED, result=None)
    bridge._goal_result(_ImmediateFuture(cancelled), generation, first)
    assert bridge.nav_status == "failed" and bridge._nav_failure_reason == later
    bridge._goal_result(_ImmediateFuture(cancelled), generation, second)
    assert bridge.nav_status == "failed" and bridge._nav_failure_reason == later
    assert not bridge._nav_quiet_unknown
    assert bridge._retired_route_handles == []


def test_retired_route_handles_are_a_small_set_of_the_current_generation(
    sim_module,
):
    from test_route_progress import _sim_bridge

    bridge = _sim_bridge(sim_module)
    bridge._retire_route_handle(4, "old")
    handles = [f"h{index}" for index in range(10)]
    for handle in handles:
        bridge._retire_route_handle(5, handle)
    limit = sim_module.MAX_RETIRED_ROUTE_HANDLES
    assert bridge._retired_route_handles == [(5, h) for h in handles[-limit:]]
    assert bridge._settle_retired_route_handle(handles[-1])
    assert not bridge._settle_retired_route_handle(handles[-1])
    assert not bridge._settle_retired_route_handle("old")


def test_a_tilted_yield_is_not_relabelled_as_terrain_evidence(sim_module):
    from test_tilt_guard import _sim_attitude, _sim_route

    bridge, generation, _handle = _sim_route(sim_module)
    zones = MagicMock()
    bridge.exploration = NS(
        terrain_exclusions=zones, controller_finished=lambda: None, active=True
    )
    _sim_attitude(bridge, roll_deg=12)
    reason = "yielding to peer robot_3 (1.20 m, ahead; stop distance 1.36 m)"
    bridge._finish_goal("failed", generation, reason=reason)
    assert bridge._nav_failure_reason == reason
    assert bridge._escape_from is None and bridge.mode == "idle"
    zones.record_trip.assert_not_called()


def test_build_bridges_hands_every_bridge_the_fleet_half_lengths(sim_module):
    fleet = sim_module.fleet_half_lengths("robot_", ["scout_mini", "spot"])
    assert fleet == {
        "robot_0": pytest.approx(0.306),
        "robot_1": pytest.approx(0.55),
    }
