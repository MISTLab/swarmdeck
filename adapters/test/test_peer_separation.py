"""Execution-time peer separation: stop a route before two robots meet.

Run 12 (sim ~716 s): Scout robot_2 and Spot robot_3 held endpoint leases
~50 m apart on routes through the same corridor and met head-on. Ground
truth then shows them 0.86 m apart (their half-length sum) for 25 s while
Scout was pushed backwards. Nothing re-checked the driven path against
moving peers. These tests cover the pure monitor, the simulation bridge's
watchdog wiring, the run-12 head-on approach between two simulated bridges,
and which of two robots in each other's way gives way.
"""

from __future__ import annotations

import math
import re
from pathlib import Path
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
    DEFAULT_BRAKE_DECEL_MPS2,
    DEFAULT_GAP_MARGIN_M,
    PeerSeparationMonitor,
    is_peer_stop,
    is_peer_yield,
    is_priority_wait,
    peer_yield_hold_s,
    robot_in_front,
    robot_to_give_way_to,
    yielded_peer,
)

SCOUT_HALF_M = 0.612 / 2.0
SPOT_HALF_M = 1.100 / 2.0
BUNKER_HALF_M = 1.023 / 2.0
HALVES = {"robot_2": SCOUT_HALF_M, "robot_3": SPOT_HALF_M}
CONTACT_M = SCOUT_HALF_M + SPOT_HALF_M  # 0.856, run 12's standstill gap
REQUIRED_M = CONTACT_M + 0.1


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


# The fleet speed most scenarios below are written at. The simulated
# platforms' own, 1.5 m/s, is what the bridge hands its monitor
# (test_each_ground_platform_gets_a_monitor_configured_from_exploration).
MAX_SPEED_MPS = 0.6


def _monitor(half, halves, **kwargs):
    kwargs.setdefault("max_speed_mps", MAX_SPEED_MPS)
    return PeerSeparationMonitor(half, halves, **kwargs)


def _scout(halves=HALVES, **kwargs):
    # robot_9 outranks every peer below, so departure priority is not in play
    # unless a test names another id.
    kwargs.setdefault("robot_id", "robot_9")
    return _monitor(SCOUT_HALF_M, halves, **kwargs)


def _run(
    monitor,
    own,
    velocity,
    peers,
    *,
    path=None,
    seconds=8.0,
    period=0.6,
    history_s=0.0,
    certified_route=False,
):
    """Drive the monitor at 20 Hz: the robot from ``own`` at ``velocity``, each
    peer ``id -> t -> (x, y)`` published every ``period`` seconds. With
    ``history_s``, the robot first stands that long without a route while
    the peers publish. ``certified_route`` is passed on to every observe.

    Returns (first verdict or None, time of it, robot position then).
    """
    published = {}
    dt = 0.05
    standing = {"x": own[0], "y": own[1]}
    t = -history_s
    while t < -1e-9:
        for robot, where in peers.items():
            published[robot] = (*where(t), t)
        monitor.observe(t, standing, dict(published), active=False)
        t += period
    here = None
    for step in range(int(round(seconds / dt)) + 1):
        t = step * dt
        for robot, where in peers.items():
            if robot not in published or t - published[robot][2] >= period - 1e-9:
                published[robot] = (*where(t), t)
        here = {
            "x": own[0] + velocity[0] * t,
            "y": own[1] + velocity[1] * t,
            "yaw": math.atan2(velocity[1], velocity[0]),
        }
        verdict = monitor.observe(
            t, here, dict(published), path=path, certified_route=certified_route
        )
        if verdict is not None:
            return verdict, t, here
    return None, t, here


def _parked(x, y):
    return lambda t: (x, y)


# ------------------------------------------------------------ pure monitor


def test_required_gap_is_both_half_lengths_plus_the_margin_or_the_override():
    monitor = _scout()
    assert DEFAULT_GAP_MARGIN_M == 0.1
    assert DEFAULT_BRAKE_DECEL_MPS2 == 0.5
    assert monitor.required_gap_m("robot_3") == pytest.approx(REQUIRED_M)
    # An unknown peer is assumed to be the longest platform known.
    assert monitor.required_gap_m("robot_9") == pytest.approx(REQUIRED_M)
    fixed = _scout(stop_distance_m=2.0)
    assert fixed.required_gap_m("robot_3") == 2.0


def test_a_parked_peer_on_the_path_stops_the_robot_its_stopping_distance_early():
    """0.6 m/s at 0.5 m/s^2: 0.36 m of braking plus 0.06 m of latency."""
    path = _path((0.0, 0.0), (10.0, 0.0))
    verdict, _t, here = _run(
        _scout(), (0.0, 0.0), (0.6, 0.0), {"robot_3": _parked(6.0, 0.0)}, path=path
    )
    assert verdict is not None and verdict.peer_id == "robot_3"
    assert verdict.speed_mps == pytest.approx(0.6)
    assert verdict.horizon_s == pytest.approx(verdict.pose_age_s + 0.1 + 1.2)
    assert verdict.required_gap_m == pytest.approx(REQUIRED_M)
    assert verdict.predicted_gap_m < REQUIRED_M
    stopped_at = verdict.current_gap_m - 0.6 * 0.1 - 0.6**2 / (2 * 0.5)
    assert stopped_at >= REQUIRED_M - 0.05
    assert verdict.current_gap_m == pytest.approx(6.0 - here["x"])


@pytest.mark.parametrize("lateral", [1.0, 1.2])
def test_a_parked_peer_abeam_of_the_route_does_not_stop_it(lateral):
    """Review I-1: the route keeps 1.0-1.2 m from Spot's centre, more than the
    0.956 m required: stopping on it would only spend the movement budget."""
    path = _path((-4.0, 0.0), (4.0, 0.0))
    verdict, _t, here = _run(
        _scout(),
        (-4.0, 0.0),
        (0.6, 0.0),
        {"robot_3": _parked(0.0, lateral)},
        path=path,
        seconds=13.0,
    )
    assert verdict is None
    assert here["x"] > 3.5


P1A_HALVES = {"robot_1": BUNKER_HALF_M, "robot_3": SPOT_HALF_M}


@pytest.mark.parametrize("certified", [False, True])
def test_a_certified_route_passes_a_parked_bunker_inside_the_half_length_gap(
    certified,
):
    """p1a-acc-2 robot_3 (Spot) yielded three times to robot_1 (Bunker),
    parked: predicted gap 1.14 m < 1.16 m required, 1.83 m now, until its
    recovery ran out. MGG had certified that route around robot_1's
    observed body: v2 has no peer disc, so a parked peer is an obstacle."""
    spot = _monitor(SPOT_HALF_M, P1A_HALVES, robot_id="robot_3")
    assert spot.required_gap_m("robot_1") == pytest.approx(1.1615)
    path = _path((-3.0, 0.0), (3.0, 0.0))
    verdict, _t, here = _run(
        spot,
        (-3.0, 0.0),
        (0.3, 0.0),
        {"robot_1": _parked(0.0, 1.12)},
        path=path,
        seconds=18.0,
        history_s=1.5,
        certified_route=certified,
    )
    if certified:
        assert verdict is None and here["x"] > 2.0
    else:  # Legacy, without a certificate around the peer: unchanged.
        assert verdict is not None and verdict.peer_id == "robot_1"


@pytest.mark.parametrize("third_parked", [False, True])
@pytest.mark.parametrize("certified", [False, True])
def test_a_certified_route_departs_past_a_parked_higher_id(certified, third_parked):
    """review-r0 finding 2: departure priority held a lower id at rest beside
    a parked higher id, for good while a third parked robot near that one
    kept refreshing its gating. A certified route waits for neither."""
    bunker = _monitor(BUNKER_HALF_M, P1A_HALVES, robot_id="robot_1")
    peers = {"robot_3": _parked(0.0, 1.3)}
    if third_parked:
        peers["robot_5"] = _parked(0.0, 2.4)
    verdict, _t, here = _run(
        bunker,
        (0.0, 0.0),
        (0.3, 0.0),
        peers,
        path=_path((0.0, 0.0), (4.0, 0.0)),
        seconds=12.0,
        history_s=1.5,
        certified_route=certified,
    )
    if certified:
        assert verdict is None and here["x"] > 3.0
    else:  # Legacy: the lower id waits its turn.
        assert verdict is not None and verdict.priority_wait_s is not None


def test_a_certified_route_still_yields_to_a_moving_or_unknown_peer():
    path = _path((-3.0, 0.0), (3.0, 0.0))
    approaching, _t, _here = _run(
        _monitor(SPOT_HALF_M, P1A_HALVES, robot_id="robot_3"),
        (-3.0, 0.0),
        (0.3, 0.0),
        {"robot_1": lambda t: (0.0, max(1.12, 4.0 - 0.3 * t))},
        path=path,
        seconds=18.0,
        history_s=1.5,
        certified_route=True,
    )
    assert approaching is not None and approaching.peer_id == "robot_1"
    head_on, _t, _here = _run(
        _monitor(SPOT_HALF_M, P1A_HALVES, robot_id="robot_3"),
        (-3.0, 0.0),
        (0.3, 0.0),
        {"robot_1": lambda t: (3.0 - 0.3 * t, 0.0)},
        path=path,
        history_s=1.5,
        certified_route=True,
    )
    assert head_on is not None and head_on.peer_id == "robot_1"
    # A single pose: its velocity is unknown, so it is no parked peer.
    unknown, _t, _here = _run(
        _monitor(SPOT_HALF_M, P1A_HALVES, robot_id="robot_3"),
        (-3.0, 0.0),
        (0.3, 0.0),
        {"robot_1": _parked(1.0, 0.0)},
        path=path,
        period=100.0,
        certified_route=True,
    )
    assert unknown is not None and unknown.peer_id == "robot_1"


def test_a_peer_of_unknown_velocity_widens_the_gap_by_its_age_at_top_speed():
    monitor = _scout()
    path = _path((-0.5, 0.0), (4.0, 0.0))
    here = {"x": -0.5, "y": 0.0}
    # Passing 1.2 m under a peer seen once, 0.5 s ago: it may have come
    # 0.3 m closer.
    verdict = monitor.observe(10.0, here, {"robot_3": (0.0, 1.2, 9.5)}, path=path)
    assert verdict is not None
    assert verdict.required_gap_m == pytest.approx(REQUIRED_M + 0.3)
    # Once a second pose shows it standing, the plain gap applies.
    assert monitor.observe(10.1, here, {"robot_3": (0.0, 1.2, 10.1)}, path=path) is None


def test_a_stale_pose_is_extrapolated_to_now():
    """The last pose says 1.14 m, but at 0.6 m/s, 0.5 s later it is 0.84 m."""
    monitor = _scout()
    here = {"x": 0.0, "y": 0.0}
    assert monitor.observe(9.0, here, {"robot_3": (1.5, 0.0, 8.9)}) is None
    verdict = monitor.observe(10.0, here, {"robot_3": (1.14, 0.0, 9.5)})
    assert verdict is not None
    assert verdict.current_gap_m == pytest.approx(0.84)
    assert verdict.pose_age_s == pytest.approx(0.5)


def test_a_peer_crossing_the_path_stops_the_robot():
    path = _path((-6.0, 0.0), (8.0, 0.0))
    # Both reach (1, 0) after 11.67 s at 0.6 m/s.
    verdict, t, here = _run(
        _scout(),
        (-6.0, 0.0),
        (0.6, 0.0),
        {"robot_3": lambda t: (1.0, -7.0 + 0.6 * t)},
        path=path,
        seconds=14.0,
    )
    assert verdict is not None and verdict.peer_id == "robot_3"
    assert verdict.current_gap_m > REQUIRED_M


def test_a_receding_peer_behind_does_not_stop_the_robot():
    path = _path((0.0, 0.0), (10.0, 0.0))
    verdict, _t, _here = _run(
        _scout(),
        (0.0, 0.0),
        (0.6, 0.0),
        {"robot_3": lambda t: (-1.2 - 0.6 * t, 0.0)},
        path=path,
        seconds=5.0,
    )
    assert verdict is None


def test_a_peer_catching_up_from_behind_stops_the_robot():
    path = _path((0.0, 0.0), (20.0, 0.0))
    verdict, _t, _here = _run(
        _scout(),
        (0.0, 0.0),
        (0.3, 0.0),
        {"robot_3": lambda t: (-3.0 + 0.9 * t, 0.0)},
        path=path,
        seconds=10.0,
    )
    assert verdict is not None and verdict.peer_id == "robot_3"


def test_prediction_follows_the_path_not_the_heading():
    """A reversing robot travels along its path, whatever way it faces."""
    reverse = _path((0.0, 0.0), (-8.0, 0.0))
    for peer_x, stops in ((-3.0, True), (3.0, False)):
        monitor = _scout()
        verdict = None
        for step in range(60):
            t = 0.05 * step
            here = {"x": -0.6 * t, "y": 0.0, "yaw": 0.0}  # facing +x
            verdict = (
                monitor.observe(
                    t,
                    here,
                    {"robot_3": (peer_x, 0.0, 0.6 * (step // 12))},
                    path=reverse,
                )
                or verdict
            )
        assert (verdict is not None) is stops


def test_heading_is_the_prediction_without_a_usable_path():
    monitor = _scout()
    verdict = None
    for step in range(30):
        t = 0.05 * step
        here = {"x": 0.0, "y": 0.6 * t, "yaw": math.pi / 2}
        verdict = verdict or monitor.observe(
            t, here, {"robot_3": (0.0, 2.2, 0.6 * (step // 12))}
        )
    assert verdict is not None


def test_no_verdict_without_an_active_route_and_stale_poses_are_ignored():
    monitor = _scout()
    here = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    assert (
        monitor.observe(10.0, here, {"robot_3": (0.5, 0.0, 10.0)}, active=False) is None
    )
    assert monitor.observe(10.0, here, {"robot_3": (0.5, 0.0, 6.9)}) is None
    assert monitor.observe(10.0, here, {"robot_3": (0.5, 0.0, 7.1)}) is not None


def test_the_peer_predicted_closest_to_contact_is_reported():
    monitor = _scout()
    here = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    peers = {"robot_1": (1.1, 0.85, 10.0), "robot_3": (1.4, 0.0, 10.0)}
    verdict = monitor.observe(10.0, here, peers)
    assert verdict.peer_id == "robot_3"
    reason = verdict.reason()
    assert reason.startswith("yielding to peer robot_3 (predicted gap 0.62 m")
    # At a standstill the robot is predicted at 0.6 m/s: 0.1 + 0.6 / 0.5.
    assert "horizon 1.30 s" in reason and "pose age 0.00 s" in reason
    assert is_peer_yield(reason) and yielded_peer(reason) == "robot_3"


def test_yield_reason_is_neither_a_stall_nor_a_controller_failure():
    reason = (
        "yielding to peer robot_3 (predicted gap 0.95 m < 0.96 m within horizon "
        "1.60 s; now 2.31 m, pose age 0.30 s, speed 0.60 m/s)"
    )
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


def test_ids_equal_in_natural_order_are_still_strictly_ordered():
    """Review r3 P2: robot_1 and robot_01 share a natural key. The original
    string breaks the tie, so exactly one of them outranks the other."""
    from adapters.peer_separation import robot_id_order

    assert robot_id_order("robot_1") != robot_id_order("robot_01")
    holds = sorted(
        [
            peer_yield_hold_s("robot_1", "robot_01"),
            peer_yield_hold_s("robot_01", "robot_1"),
        ]
    )
    assert holds == [2.0, 4.0]
    one = _scout(robot_id="robot_1")
    zero_one = _scout(robot_id="robot_01")
    assert one._outranks("robot_01") != zero_one._outranks("robot_1")
    # The natural order still decides first.
    assert robot_id_order("robot_9") < robot_id_order("robot_10")
    assert robot_id_order("robot_01") < robot_id_order("robot_2")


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


def _bridge_for(sim_module, robot, platform_half, pose, path, feed, submit=True):
    from test_route_progress import _sim_bridge, _submit

    bridge = _sim_bridge(sim_module, route_progress_timeout_s=0)
    bridge.id = robot
    bridge.navigation_frame = f"{robot}/odom"
    bridge.pose = dict(pose)
    bridge._odom_to_base = None
    bridge._odom_topic_pose = bridge.pose
    bridge._peer_separation = _monitor(platform_half, HALVES, robot_id=robot)
    bridge.exploration = NS(
        coordinator=feed.coordinator_for(robot),
        controller_accepted=lambda _generation: None,
        controller_finished=lambda: None,
        active=False,
    )
    if not submit:
        return bridge, None, None
    generation, handle = _submit(bridge, path)
    return bridge, generation, handle


class _Parked:
    """A peer that only stands and publishes its pose."""

    def __init__(self, robot, x, y):
        self.id = robot
        self.pose = {"x": x, "y": y, "yaw": 0.0}


@pytest.fixture
def clock(sim_module, monkeypatch):
    clock = [1000.0]
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: clock[0])
    return clock


class _Driver:
    """Simulated motion: 0.6 m/s along the route while the goal is active,
    then deceleration at ``brake`` m/s^2 once it is cancelled."""

    def __init__(self, bridge, heading, brake=DEFAULT_BRAKE_DECEL_MPS2, speed=0.6):
        self.bridge, self.heading, self.brake = bridge, heading, brake
        self.speed, self.cruise = 0.0, speed

    def step(self, dt=0.05):
        if self.bridge.nav_status == "active":
            self.speed = self.cruise
        else:
            self.speed = max(0.0, self.speed - self.brake * dt)
        self.bridge.pose["x"] += math.cos(self.heading) * self.speed * dt
        self.bridge.pose["y"] += math.sin(self.heading) * self.speed * dt


def _tick(clock, feed, bridges, drivers, dt=0.05):
    clock[0] += dt
    feed.tick()
    for bridge in bridges:
        bridge.note_link_activity()
        bridge._watchdogs()
    for driver in drivers:
        driver.step(dt)


HEAD_ON_MINIMA = {}


@pytest.mark.parametrize("phase", [0.0, 0.1, 0.25, 0.4, 0.55])
@pytest.mark.parametrize("gap", [6.0, 6.13, 6.27])
def test_run12_head_on_with_stale_poses_and_braking_keeps_the_robots_apart(
    sim_module, clock, phase, gap
):
    """Scout robot_2 and Spot robot_3 at 0.6 m/s each. Each sees the other's
    pose as published every 0.6 s, and brakes at 0.5 m/s^2 after its goal is
    cancelled."""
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
    drivers = [_Driver(scout, 0.0), _Driver(spot, math.pi)]
    closest = math.inf
    for _ in range(400):  # 20 s at the 20 Hz watchdog rate
        _tick(clock, feed, (scout, spot), drivers)
        closest = min(closest, spot.pose["x"] - scout.pose["x"])
    HEAD_ON_MINIMA[(phase, gap)] = closest
    assert closest >= CONTACT_M
    assert all(driver.speed == 0.0 for driver in drivers)
    for bridge, generation, handle, peer in (
        (scout, scout_gen, scout_handle, "robot_3"),
        (spot, spot_gen, spot_handle, "robot_2"),
    ):
        assert bridge.nav_status == "failed"
        assert yielded_peer(bridge._nav_failure_reason) == peer
        handle.cancel_goal_async.assert_called_once()
        assert bridge._goal_generation == generation, "recovery keeps ownership"
        # A yield never reverses: no tilt retreat.
        assert bridge.mode == "idle"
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
        # The yield's log line carries what run 13 needs to judge braking.
        warned = " ".join(
            str(c.args[0]) for c in bridge.node.get_logger().warn.call_args_list
        )
        assert "yielding to peer" in warned and "predicted gap" in warned
        assert "horizon" in warned and "pose age" in warned


def _complete_when_arrived(bridge, generation, goal):
    """The controller reports success once the robot reaches the route end."""
    if bridge.nav_status != "active":
        return
    if math.dist((bridge.pose["x"], bridge.pose["y"]), goal) < 0.05:
        bridge._finish_goal("succeeded", generation)


@pytest.mark.parametrize("lateral", [1.0, 1.2])
def test_scout_passes_a_parked_spot_abeam_and_completes_its_route(
    sim_module, clock, lateral
):
    """Review I-1's corridor: Scout east along y=0, Spot parked beside it."""
    feed = _PeerFeed(clock)
    goal = (4.0, 0.0)
    scout, generation, handle = _bridge_for(
        sim_module,
        "robot_2",
        SCOUT_HALF_M,
        {"x": -4.0, "y": 0.0, "yaw": 0.0},
        _path((-4.0, 0.0), goal, frame="robot_2/odom"),
        feed,
    )
    feed.add(_Parked("robot_3", 0.0, lateral), clock[0])
    driver = _Driver(scout, 0.0)
    for _ in range(400):
        _tick(clock, feed, (scout,), (driver,))
        _complete_when_arrived(scout, generation, goal)
    assert scout.nav_status == "succeeded", scout._nav_failure_reason
    handle.cancel_goal_async.assert_not_called()
    assert not is_peer_yield(scout._nav_failure_reason)


@pytest.mark.parametrize("spacing", [2.0, 2.4, 2.8])
def test_a_staged_robot_departs_past_its_staged_neighbours(sim_module, clock, spacing):
    """Staging: a Bunker leaves east between two peers staged diagonally
    ahead of it, ``spacing`` metres away, which stay put."""
    feed = _PeerFeed(clock)
    goal = (8.0, 0.0)
    bunker, _, _ = _bridge_for(
        sim_module,
        "robot_0",
        BUNKER_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        None,
        feed,
        submit=False,
    )
    side = spacing / math.sqrt(2.0)
    feed.add(_Parked("robot_3", side, side), clock[0])
    feed.add(_Parked("robot_1", side, -side), clock[0] + 0.3)
    feed.add(bunker, clock[0] + 0.1)
    driver = _Driver(bunker, 0.0)
    for _ in range(40):  # standing at staging for 2 s before departure
        _tick(clock, feed, (bunker,), (driver,))
    from test_route_progress import _submit

    generation, handle = _submit(bunker, _path((0.0, 0.0), goal, frame="robot_0/odom"))
    for _ in range(400):
        _tick(clock, feed, (bunker,), (driver,))
        _complete_when_arrived(bunker, generation, goal)
    assert bunker.nav_status == "succeeded", bunker._nav_failure_reason
    handle.cancel_goal_async.assert_not_called()


def test_a_peer_crossing_the_route_still_stops_the_robot(sim_module, clock):
    """Spot crosses Scout's route without yielding; Scout stops and brakes."""
    feed = _PeerFeed(clock)
    scout, generation, handle = _bridge_for(
        sim_module,
        "robot_2",
        SCOUT_HALF_M,
        {"x": -6.0, "y": 0.0, "yaw": 0.0},
        _path((-6.0, 0.0), (8.0, 0.0), frame="robot_2/odom"),
        feed,
    )
    crossing = _Parked("robot_3", 1.0, -7.0)
    feed.add(scout, clock[0])
    feed.add(crossing, clock[0] + 0.3)
    drivers = [
        _Driver(scout, 0.0),
        _Driver(NS(nav_status="active", pose=crossing.pose), math.pi / 2),
    ]
    closest = math.inf
    for _ in range(600):
        _tick(clock, feed, (scout,), drivers)
        closest = min(
            closest,
            math.dist(
                (scout.pose["x"], scout.pose["y"]),
                (crossing.pose["x"], crossing.pose["y"]),
            ),
        )
    assert scout.nav_status == "failed"
    assert yielded_peer(scout._nav_failure_reason) == "robot_3"
    handle.cancel_goal_async.assert_called_once()
    assert closest >= CONTACT_M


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


@pytest.mark.parametrize("armed", [None, False, True])
def test_sim_watchdog_certifies_only_an_armed_local_path(sim_module, clock, armed):
    feed = _PeerFeed(clock)
    bridge, _generation, _handle = _bridge_for(
        sim_module,
        "robot_2",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        _path((0.0, 0.0), (5.0, 0.0), frame="robot_2/odom"),
        feed,
    )
    bridge._local_fence = None if armed is None else NS(armed=armed)
    bridge._peer_separation = MagicMock()
    bridge._peer_separation.observe.return_value = None
    bridge.peer_separation_watchdog()
    kwargs = bridge._peer_separation.observe.call_args.kwargs
    assert kwargs["certified_route"] is bool(armed)


def test_sim_watchdog_without_a_monitor_or_coordinator_is_inert(sim_module, clock):
    from test_route_progress import _plan, _sim_bridge, _submit

    bridge = _sim_bridge(sim_module, route_progress_timeout_s=0)
    _generation, handle = _submit(bridge, _plan())
    bridge._watchdogs()  # No _peer_separation at all.
    bridge._peer_separation = _monitor(SCOUT_HALF_M, HALVES)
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
    feed.published["robot_3"] = (0.5, 0.0, clock[0])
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
    assert bridge.mode == "idle"
    zones.record_trip.assert_not_called()


def test_build_bridges_hands_every_bridge_the_fleet_half_lengths(sim_module):
    fleet = sim_module.fleet_half_lengths("robot_", ["scout_mini", "spot"])
    assert fleet == {
        "robot_0": pytest.approx(0.306),
        "robot_1": pytest.approx(0.55),
    }


def test_each_ground_platform_gets_a_monitor_configured_from_exploration(
    sim_module,
):
    fleet = sim_module.fleet_half_lengths("robot_", ["scout_mini", "spot"])
    scout = sim_module.robot_spec("scout_mini")
    default = sim_module.peer_separation_monitor(scout, fleet, {})
    # Both half-lengths (0.856 m) and the 0.1 m margin.
    assert default.required_gap_m("robot_1") == pytest.approx(0.956)
    assert (
        default.brake_decel_mps2
        == sim_module.RobotBridge.LOCAL_FENCE_LIMITS["deceleration_mps2"]
    )
    assert default.brake_decel_mps2 == 1.5
    # The fastest a robot drives is the platforms' own limit, which is what
    # Nav2 drives them at: the monitor's 0.6 m/s stayed when they went to 1.5.
    assert default.max_speed_mps == 1.5
    assert (
        default.max_speed_mps
        == sim_module.RobotBridge.LOCAL_FENCE_LIMITS["max_speed_mps"]
    )
    nav2 = (
        Path(__file__).resolve().parents[2]
        / "swarmdeck_ros/src/swarmdeck_nav/config/nav2_params_v2.yaml"
    ).read_text()
    assert set(re.findall(r"desired_linear_vel: ([0-9.]+)", nav2)) == {"1.5"}
    assert default.close_band_m == pytest.approx(1.5 * (0.6 + 0.1) + 1.5**2 / (2 * 1.5))
    tuned = sim_module.peer_separation_monitor(
        scout,
        fleet,
        {
            "peer_gap_margin_m": 0.03,
            "peer_brake_decel_mps2": 1.2,
            "peer_stop_distance_m": None,
        },
    )
    assert tuned.required_gap_m("robot_1") == pytest.approx(0.306 + 0.55 + 0.03)
    assert tuned.brake_decel_mps2 == 1.2
    fixed = sim_module.peer_separation_monitor(
        scout, fleet, {"peer_stop_distance_m": 1.5}
    )
    assert fixed.required_gap_m("robot_1") == 1.5
    aerial = NS(length=0.5, flight=object())
    assert sim_module.peer_separation_monitor(aerial, fleet, {}) is None


def test_the_required_gap_is_both_half_lengths_and_the_margin():
    scout = _monitor(SCOUT_HALF_M, HALVES)
    assert scout.required_gap_m("robot_3") == pytest.approx(CONTACT_M + 0.1)
    assert scout.required_gap_m("robot_2") == pytest.approx(2 * SCOUT_HALF_M + 0.1)
    assert _monitor(SCOUT_HALF_M, HALVES, margin_m=0.0).required_gap_m(
        "robot_3"
    ) == pytest.approx(CONTACT_M)
    # The explicit override still replaces the gap.
    fixed = _monitor(SCOUT_HALF_M, HALVES, stop_distance_m=2.0)
    assert fixed.required_gap_m("robot_3") == 2.0


def test_the_monitor_has_no_default_speed():
    """The fastest a robot drives comes from its platform, or not at all."""
    with pytest.raises(TypeError):
        PeerSeparationMonitor(SCOUT_HALF_M, HALVES)
    for speed in (0.0, -1.0, math.nan, None):
        with pytest.raises(ValueError, match="max_speed_mps"):
            PeerSeparationMonitor(SCOUT_HALF_M, HALVES, max_speed_mps=speed)


def test_a_peer_heard_once_is_bounded_at_the_speed_the_robots_drive():
    """A peer of unknown velocity (one pose, 0.6 s old) the route passes 1.7 m
    from: at 1.5 m/s it may be 0.9 m nearer by now, inside the 0.956 m gap.
    At the 0.6 m/s the monitor assumed while the robots drove 1.5 m/s it
    counted as 0.36 m nearer at most, and the route went on."""
    path = _path((-3.0, 0.0), (3.0, 0.0))
    peers = {"robot_3": (0.0, 1.7, 9.4)}
    at_speed = _scout(max_speed_mps=1.5)
    verdict = at_speed.observe(10.0, {"x": -3.0, "y": 0.0}, peers, path=path)
    assert verdict is not None and verdict.peer_id == "robot_3"
    assert verdict.required_gap_m == pytest.approx(REQUIRED_M + 0.6 * 1.5)
    stale = _scout(max_speed_mps=0.6)
    assert stale.observe(10.0, {"x": -3.0, "y": 0.0}, peers, path=path) is None


# ------------------------------------------------------------ giving way


def test_a_robot_gives_way_to_the_nearest_lower_id_in_front_of_it():
    pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    peers = {
        "robot_0": (2.5, 0.3, 10.0),  # in front, lower id
        "robot_1": (1.5, -0.2, 10.0),  # in front, lower id, nearer
        "robot_3": (1.0, 0.0, 10.0),  # in front, higher id: it gives way
    }
    assert robot_to_give_way_to("robot_2", pose, peers) == ("robot_1", (1.5, -0.2))
    # The lowest id gives way to nobody.
    assert robot_to_give_way_to("robot_0", pose, peers) is None
    # Natural order: robot_9 is lower than robot_10.
    assert robot_to_give_way_to("robot_10", pose, {"robot_9": (1.0, 0.0, 10.0)})


@pytest.mark.parametrize(
    "peer, gives_way",
    [
        ((4.9, 0.0), True),
        ((5.1, 0.0), False),  # beyond GIVE_WAY_RANGE_M
        ((0.1, 2.0), True),  # abeam, just in front
        ((-0.1, 2.0), False),  # just behind: where the way back lies
        ((-2.0, 0.0), False),  # behind
    ],
)
def test_only_a_robot_in_front_and_within_range_is_given_way_to(peer, gives_way):
    pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    found = robot_to_give_way_to("robot_1", pose, {"robot_0": (*peer, 10.0)})
    assert (found is not None) == gives_way
    # Turned about, front and back change places.
    turned = {"x": 0.0, "y": 0.0, "yaw": math.pi}
    mirrored = robot_to_give_way_to(
        "robot_1", turned, {"robot_0": (-peer[0], -peer[1], 10.0)}
    )
    assert (mirrored is not None) == gives_way


def test_a_drone_or_a_robot_without_a_heading_gives_way_to_nobody():
    peers = {"robot_0": (2.0, 0.0, 10.0)}
    pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    assert robot_to_give_way_to("robot_1", pose, peers, {"robot_0"}) is None
    assert robot_to_give_way_to("robot_1", {"x": 0.0, "y": 0.0}, peers) is None
    assert robot_to_give_way_to("robot_1", pose, {}) is None


def test_a_robot_in_front_is_one_of_any_id_and_the_nearest():
    """What a route waits for (the 10 s no-way-on clock of
    adapters/local_execution.py): giving way keeps its lower-id comparison."""
    pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    peers = {
        "robot_0": (3.0, 0.0, 10.0),
        "robot_3": (1.0, 0.0, 10.0),  # higher id, nearer
        "robot_4": (-0.5, 0.0, 10.0),  # behind
    }
    assert robot_in_front(pose, peers) == ("robot_3", (1.0, 0.0))
    assert robot_to_give_way_to("robot_2", pose, peers) == ("robot_0", (3.0, 0.0))
    assert robot_in_front(pose, peers, {"robot_3"}) == ("robot_0", (3.0, 0.0))
    assert robot_in_front(pose, {"robot_3": (5.1, 0.0, 10.0)}) is None
    assert robot_in_front({"x": 0.0, "y": 0.0}, peers) is None


# ------------------------------------------- through exploration's recovery


class _FakeCoordinator:
    """Peer coordination for exploration: every reservation granted, and the
    feed's peer poses for the bridge's monitor."""

    def __init__(self, feed, robot):
        self.peer_poses_in_map = feed.coordinator_for(robot).peer_poses_in_map
        self.last_decision_reason = "reservation granted"

    def reserve(self, _plan, _generation):
        return "granted"

    def tick(self):
        pass

    def release(self, _generation):
        pass


def _exploring_bridge(sim_module, feed, robot, half, pose, halves=HALVES):
    """A simulated robot whose MGG exploration drives it with a real monitor."""
    from adapters.test.test_exploration import rig
    from test_route_progress import _accepted_handle, _ImmediateFuture

    bridge, _generation, _handle = _bridge_for(
        sim_module, robot, half, pose, None, feed, submit=False
    )
    bridge._peer_separation = _monitor(half, halves, robot_id=robot)
    bridge.node.get_clock().now().nanoseconds = 1_000_000_000
    _mock_bridge, explorer = rig()
    explorer.bridge = bridge
    explorer.frame = f"{robot}/odom"
    explorer.coordinator = _FakeCoordinator(feed, robot)
    bridge.exploration = explorer
    bridge.path_client.send_goal_async.side_effect = lambda _goal: _ImmediateFuture(
        _accepted_handle()
    )
    return bridge, explorer


class _FakeMgg:
    """Answers every start and replan with a straight route from where the
    robot stands to ``goal``, as MGG would for an unchanged corridor."""

    def __init__(self, bridge, explorer, goal):
        from concurrent.futures import Future

        self.bridge, self.explorer, self.goal = bridge, explorer, goal
        self.stamp = 1
        self.routes = 0
        explorer.start_client.call_async.side_effect = lambda _r: Future()
        explorer.replan_client.call_async.side_effect = lambda _r: Future()

    def serve(self):
        from unittest.mock import patch

        from adapters.test.test_exploration import path as planner_msg

        pending = self.explorer.pending
        if pending is None or pending.done():
            return
        pending.set_result(NS(success=True, message=""))
        # Planner captures use the live simulation clock, including warmup.
        self.stamp = max(
            self.stamp + 1,
            math.ceil(self.bridge.node.get_clock().now().nanoseconds / 1e9),
        )
        here = (self.bridge.pose["x"], self.bridge.pose["y"])
        count = max(2, int(math.dist(here, self.goal) / 0.25) + 1)
        points = [
            (
                here[0] + (self.goal[0] - here[0]) * i / (count - 1),
                here[1] + (self.goal[1] - here[1]) * i / (count - 1),
                0.0,
            )
            for i in range(count)
        ]
        with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
            self.explorer.on_path(
                planner_msg(
                    frame=f"{self.bridge.id}/odom", stamp=self.stamp, points=points
                )
            )
        self.routes += 1


def _explore_to(clock, feed, bridge, explorer, goal, *, warm_up_s, seconds=40.0):
    """Stand ``warm_up_s``, then explore.

    Returns (arrived, collision yields, departure-priority waits, routes).
    """
    driver = _Driver(bridge, 0.0)
    for _ in range(int(round(warm_up_s / 0.05))):
        _tick(clock, feed, (bridge,), (driver,))
    mgg = _FakeMgg(bridge, explorer, goal)
    explorer.start()
    yields = waits = 0
    for _ in range(int(round(seconds / 0.05))):
        mgg.serve()
        was = bridge.nav_status
        _tick(clock, feed, (bridge,), (driver,))
        if was == "active" and bridge.nav_status == "failed":
            yields += is_peer_yield(bridge._nav_failure_reason)
            waits += is_priority_wait(bridge._nav_failure_reason)
        explorer.tick()
        if bridge.nav_status == "active" and (
            math.dist((bridge.pose["x"], bridge.pose["y"]), goal) < 0.05
        ):
            bridge._finish_goal("succeeded", bridge._goal_generation)
            return True, yields, waits, mgg.routes
        assert explorer.active, (explorer.status, explorer.reason)
    return False, yields, waits, mgg.routes


@pytest.mark.parametrize(
    "robot, half, lateral",
    [
        # A Scout passing a stationary Spot 0.96 m away, and a Bunker passing
        # one 1.17 m away: just outside the required gap.
        ("robot_2", SCOUT_HALF_M, 0.96),
        ("robot_0", BUNKER_HALF_M, 1.17),
    ],
)
@pytest.mark.parametrize("start_x", [-4.0, -0.1])
def test_a_pass_at_the_required_gap_beside_a_stationary_spot_completes(
    sim_module, clock, robot, half, lateral, start_x
):
    feed = _PeerFeed(clock)
    bridge, explorer = _exploring_bridge(
        sim_module, feed, robot, half, {"x": start_x, "y": 0.0, "yaw": 0.0}
    )
    spot = _Parked("robot_3", 0.0, lateral)
    feed.add(spot, clock[0])
    feed.add(bridge, clock[0] + 0.2)
    arrived, yields, waits, routes = _explore_to(
        clock, feed, bridge, explorer, (4.0, 0.0), warm_up_s=2.0
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    # From afar the pass is yield-free. Starting at rest beside the Spot, the
    # lower id first waits its turn once (not a failure), then passes.
    assert yields == 0 and waits == (1 if start_x > -1.0 else 0)
    assert routes == 1 + waits
    assert explorer.controller_replan_attempts == 0


@pytest.mark.parametrize("spacing", [2.0, 2.4, 2.8])
def test_cold_start_departure_past_a_staged_spot_recovers_and_completes(
    sim_module, clock, spacing
):
    """Review r1: a Bunker departs at once, with only the staged Spot's first
    pose, whose unknown velocity widens the gap. It may yield once; the hold
    brings the second pose, and the fresh plan completes within the budget."""
    feed = _PeerFeed(clock)
    bridge, explorer = _exploring_bridge(
        sim_module,
        feed,
        "robot_0",
        BUNKER_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    side = spacing / math.sqrt(2.0)
    feed.add(_Parked("robot_3", side, side), clock[0] + 0.05)
    feed.add(bridge, clock[0] + 0.05)
    arrived, yields, waits, routes = _explore_to(
        clock, feed, bridge, explorer, (8.0, 0.0), warm_up_s=0.0
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    assert yields + waits <= 1 and routes == 1 + yields + waits
    assert explorer.active
    # A yield is a peer stop, never a physical movement attempt.
    assert explorer.controller_replan_attempts == 0


def test_cold_start_single_pose_yield_holds_then_completes(sim_module, clock):
    """The same recovery when the first pose certainly stops the robot: a
    staged Spot the route passes 1.2 m from, seen once, 0.3 s before
    departure: 1.2 m is below the widened gap, above the plain one."""
    feed = _PeerFeed(clock)
    bridge, explorer = _exploring_bridge(
        sim_module,
        feed,
        "robot_0",
        BUNKER_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    feed.add(_Parked("robot_3", 0.6, 1.2), clock[0] + 0.05)
    feed.add(bridge, clock[0] + 0.05)
    arrived, yields, waits, routes = _explore_to(
        clock, feed, bridge, explorer, (8.0, 0.0), warm_up_s=0.3
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    assert yields + waits == 1 and routes == 2
    # A yield is a peer stop, never a physical movement attempt.
    assert explorer.controller_replan_attempts == 0


# ------------------------------------------- starting inside the gap (2b)


def test_at_a_standstill_the_robot_is_predicted_at_full_speed():
    """Odometry needs 0.2 s of motion to measure a speed; until then the
    robot is taken to reach 0.6 m/s, so a route toward a peer 1.2 m ahead
    stops before it starts."""
    monitor = _scout()
    path = _path((0.0, 0.0), (5.0, 0.0))
    verdict = monitor.observe(
        10.0, {"x": 0.0, "y": 0.0}, {"robot_3": (1.2, 0.0, 10.0)}, path=path
    )
    assert verdict is not None
    assert verdict.horizon_s == pytest.approx(0.1 + 0.6 / 0.5)
    assert verdict.speed_mps == 0.0
    assert verdict.current_gap_m == pytest.approx(1.2)


@pytest.mark.parametrize(
    "peer, goal",
    [
        ((-0.85, 0.0), (4.0, 0.0)),  # driving directly away
        ((0.0, 0.85), (4.0, 0.0)),  # tangent: the distance only grows
    ],
)
def test_inside_the_gap_a_route_that_does_not_close_proceeds(peer, goal):
    """MGG's own sweep rule: motion that does not bring the robot closer is
    admitted, however close it starts."""
    monitor = _scout()
    path = _path((0.0, 0.0), goal)
    verdict, _t, here = _run(
        monitor,
        (0.0, 0.0),
        (0.6, 0.0),
        {"robot_3": _parked(*peer)},
        path=path,
        history_s=1.2,
    )
    assert verdict is None and here["x"] > 3.5


def test_inside_the_gap_a_route_closing_by_less_than_the_tolerance_proceeds():
    """0.9 m from the Spot, passing 0.015 m closer, at 0.885 m."""
    monitor = _scout()
    x = -math.sqrt(0.9**2 - 0.885**2)
    path = _path((x, 0.0), (4.0, 0.0))
    here = {"x": x, "y": 0.0}
    # The Spot's standing is known: two poses before the route starts.
    monitor.observe(-0.6, here, {"robot_3": (0.0, 0.885, -0.6)}, active=False)
    verdict = None
    for step in range(2):
        verdict = verdict or monitor.observe(
            0.6 * step, here, {"robot_3": (0.0, 0.885, 0.6 * step)}, path=path
        )
    assert verdict is None


def test_below_the_half_length_sum_any_approach_stops():
    """The physical floor: 0.86 m from the Spot, a pass whose closest point
    is 0.85 m, only 0.01 m nearer, still stops."""
    monitor = _scout()
    x = -math.sqrt(0.86**2 - 0.85**2)
    path = _path((x, 0.0), (4.0, 0.0))
    verdict = None
    for step in range(2):
        verdict = verdict or monitor.observe(
            0.6 * step,
            {"x": x, "y": 0.0},
            {"robot_3": (0.0, 0.85, 0.6 * step)},
            path=path,
        )
    assert verdict is not None
    assert verdict.predicted_gap_m == pytest.approx(0.85, abs=0.01)
    assert verdict.predicted_gap_m > verdict.current_gap_m - 0.02


@pytest.mark.parametrize(
    "peer, goal",
    [
        ((-0.85, 0.0), (4.0, 0.0)),  # driving directly away
        ((0.0, 0.85), (4.0, 0.0)),  # tangent
    ],
)
def test_scout_parked_beside_an_idle_spot_departs_after_one_settle_period(
    sim_module, clock, peer, goal
):
    """Review round 2 residual 2 and round 3: a Scout parked 0.85 m from a
    stationary Spot (a higher robot id) leaves along a route that does not
    bring it closer. As the lower id departing from rest inside the close
    zone it first waits: one yield, the 4 s hold, then the route completes."""
    feed = _PeerFeed(clock)
    bridge, explorer = _exploring_bridge(
        sim_module,
        feed,
        "robot_2",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    feed.add(_Parked("robot_3", *peer), clock[0])
    feed.add(bridge, clock[0] + 0.2)
    arrived, yields, waits, routes = _explore_to(
        clock, feed, bridge, explorer, goal, warm_up_s=2.0
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    assert yields == 0 and waits == 1 and routes == 2
    assert explorer.controller_replan_attempts == 0, "waiting is not a failure"


@pytest.mark.parametrize(
    "peer, goal",
    [
        ((-0.85, 0.0), (4.0, 0.0)),  # driving directly away
        ((0.0, 0.85), (4.0, 0.0)),  # tangent
    ],
)
def test_the_higher_id_departs_from_beside_a_stationary_peer_at_once(
    sim_module, clock, peer, goal
):
    """The same departure by the higher id (Spot robot_3 beside a stationary
    Scout robot_2): it relies on the known-stationary peer, no yield."""
    feed = _PeerFeed(clock)
    bridge, explorer = _exploring_bridge(
        sim_module,
        feed,
        "robot_3",
        SPOT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    feed.add(_Parked("robot_2", *peer), clock[0])
    feed.add(bridge, clock[0] + 0.2)
    arrived, yields, waits, routes = _explore_to(
        clock, feed, bridge, explorer, goal, warm_up_s=2.0
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    assert yields == 0 and waits == 0 and routes == 1


@pytest.mark.parametrize("distance", [0.85, 1.2])
def test_route_toward_a_close_spot_stops_on_its_first_tick(sim_module, clock, distance):
    """From a standstill, before odometry shows any speed."""
    feed = _PeerFeed(clock)
    bridge, generation, handle = _bridge_for(
        sim_module,
        "robot_2",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        _path((0.0, 0.0), (5.0, 0.0), frame="robot_2/odom"),
        feed,
    )
    feed.add(_Parked("robot_3", distance, 0.0), clock[0])
    feed.add(bridge, clock[0])
    driver = _Driver(bridge, 0.0)
    _tick(clock, feed, (bridge,), (driver,))
    assert bridge.nav_status == "failed"
    assert yielded_peer(bridge._nav_failure_reason) == "robot_3"
    handle.cancel_goal_async.assert_called_once()
    assert bridge.pose["x"] == 0.0, "stopped before it moved"


# --------------------------------------- close-zone departures (round 3)

SCOUT_HALVES = {
    "robot_0": SCOUT_HALF_M,
    "robot_1": SCOUT_HALF_M,
    "robot_2": SCOUT_HALF_M,
}


class _PathDriver:
    """Simulated motion along the executing route: 0.6 m/s while the goal is
    active, then braking at ``brake`` m/s^2 along the same route once it is
    cancelled. Stops dead on arrival."""

    def __init__(self, bridge, brake=DEFAULT_BRAKE_DECEL_MPS2, speed=0.6):
        self.bridge, self.brake, self.cruise = bridge, brake, speed
        self.speed = 0.0
        self.points = None
        self.travelled = 0.0

    def step(self, dt=0.05):
        from adapters.route_progress import route_points

        retained = getattr(self.bridge, "_follow_path_display", None)
        if self.bridge.nav_status == "active" and isinstance(retained, tuple):
            points = route_points(retained[1])
            if points != self.points:
                self.points, self.travelled = points, 0.0
            self.speed = self.cruise
        else:
            self.speed = max(0.0, self.speed - self.brake * dt)
        if not self.points or self.speed <= 0.0:
            return
        self.travelled += self.speed * dt
        remaining = self.travelled
        for a, b in zip(self.points, self.points[1:]):
            length = math.dist(a, b)
            if remaining <= length:
                f = remaining / length if length else 1.0
                x, y = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
                break
            remaining -= length
        else:
            x, y = self.points[-1]
            self.speed = 0.0
        self.bridge.pose["x"], self.bridge.pose["y"] = x, y


def _mgg_route_clear(points, peers, reach):
    """MGG's peer-body sweep rule (MolaMap::discSetBlocksSweep): no segment
    comes within ``reach`` of a peer's centre, unless it starts inside that
    reach and does not bring the body closer."""
    for a, b in zip(points, points[1:]):
        ax, ay = a
        dx, dy = b[0] - ax, b[1] - ay
        length_sq = dx * dx + dy * dy
        for px, py in peers:
            t = 0.0
            if length_sq > 1e-12:
                t = min(1.0, max(0.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
            closest = math.hypot(px - (ax + t * dx), py - (ay + t * dy))
            if closest >= reach:
                continue
            at_start = math.hypot(px - ax, py - ay)
            if at_start < reach and closest >= at_start - 1e-9:
                continue
            return False
    return True


def _densify(points, step=0.1):
    dense = [points[0]]
    for a in points[1:]:
        start = dense[-1]
        count = max(1, int(math.dist(start, a) / step))
        dense += [
            (
                start[0] + (a[0] - start[0]) * i / count,
                start[1] + (a[1] - start[1]) * i / count,
            )
            for i in range(1, count + 1)
        ]
    return dense


class _ViaMgg(_FakeMgg):
    """A stand-in for MGG with its peer pin: answers every start and replan
    with a route from where the robot stands through the ``via`` points, or,
    when that passes a peer body (``peers()``, MGG's ``reach``), the
    shortest detour through one intermediate waypoint that does not. With
    no such route it keeps the request pending, as MGG retrying "no path"."""

    def __init__(self, bridge, explorer, via, peers, reach):
        super().__init__(bridge, explorer, via[-1])
        self.via, self.peers, self.reach = list(via), peers, reach

    def _route(self):
        here = (self.bridge.pose["x"], self.bridge.pose["y"])
        peers = self.peers()
        direct = [here] + [a for a in self.via if math.dist(here, a) > 0.01]
        if _mgg_route_clear(direct, peers, self.reach):
            return direct
        best = None
        goal = self.via[-1]
        for i in range(-16, 17):
            for j in range(-16, 17):
                w = (here[0] + 0.25 * i, here[1] + 0.25 * j)
                route = [here, w, goal]
                if not _mgg_route_clear(route, peers, self.reach):
                    continue
                length = math.dist(here, w) + math.dist(w, goal)
                if best is None or length < best[0]:
                    best = (length, route)
        return None if best is None else best[1]

    def serve(self):
        from unittest.mock import patch

        from adapters.test.test_exploration import path as planner_msg

        pending = self.explorer.pending
        if pending is None or pending.done():
            return
        route = self._route()
        if route is None:
            return
        pending.set_result(NS(success=True, message=""))
        # Planner captures use the live simulation clock, including warmup.
        self.stamp = max(
            self.stamp + 1,
            math.ceil(self.bridge.node.get_clock().now().nanoseconds / 1e9),
        )
        points = _densify(route)
        with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
            self.explorer.on_path(
                planner_msg(
                    frame=f"{self.bridge.id}/odom",
                    stamp=self.stamp,
                    points=[(x, y, 0.0) for x, y in points],
                )
            )
        self.routes += 1


def _fleet_departure(
    sim_module,
    clock,
    robots,
    *,
    parked_s,
    seconds=40.0,
    strict=True,
    phases=None,
    start_after=None,
):
    """``robots``: id -> (start (x, y), via points). Every robot stands
    ``parked_s`` publishing, then all start exploring at the same instant.

    ``start_after`` delays some robots' exploration start (id -> seconds
    after the common start).

    Returns (per-robot (arrived, collision yields, departure-priority waits,
    routes, departed_at), closest
    centre distance between any two robots throughout).
    """
    feed = _PeerFeed(clock)
    fleet = {}
    for index, (robot, (start, via)) in enumerate(sorted(robots.items())):
        bridge, explorer = _exploring_bridge(
            sim_module,
            feed,
            robot,
            SCOUT_HALF_M,
            {"x": start[0], "y": start[1], "yaw": math.pi / 2},
            halves=SCOUT_HALVES,
        )
        phase = 0.2 * index if phases is None else phases[index]
        feed.add(bridge, clock[0] + phase)
        fleet[robot] = {
            "bridge": bridge,
            "explorer": explorer,
            "driver": _PathDriver(bridge),
            "via": via,
            "start": start,
            "yields": 0,
            "waits": 0,
            "arrived": False,
            "departed": None,
        }
    bridges = [entry["bridge"] for entry in fleet.values()]
    drivers = [entry["driver"] for entry in fleet.values()]
    for _ in range(int(round(parked_s / 0.05))):
        _tick(clock, feed, bridges, drivers)
    delays = dict(start_after or {})
    for robot, entry in fleet.items():
        others = [e["bridge"] for r, e in fleet.items() if r != robot]
        entry["mgg"] = _ViaMgg(
            entry["bridge"],
            entry["explorer"],
            entry["via"],
            lambda others=others: [(b.pose["x"], b.pose["y"]) for b in others],
            0.931,
        )
        entry["started"] = False
    started = clock[0]
    for robot, entry in fleet.items():
        if delays.get(robot, 0.0) <= 0.0:
            entry["explorer"].start()
            entry["started"] = True
    closest = math.inf
    for _ in range(int(round(seconds / 0.05))):
        for robot, entry in fleet.items():
            if not entry["started"] and clock[0] - started >= delays[robot] - 1e-9:
                entry["explorer"].start()
                entry["started"] = True
        was = {}
        for robot, entry in fleet.items():
            if entry["started"] and not entry["arrived"]:
                entry["mgg"].serve()
            was[robot] = entry["bridge"].nav_status
        _tick(clock, feed, bridges, drivers)
        for robot, entry in fleet.items():
            bridge = entry["bridge"]
            if entry["arrived"] or not entry["started"]:
                continue
            if was[robot] == "active" and bridge.nav_status == "failed":
                entry["yields"] += is_peer_yield(bridge._nav_failure_reason)
                entry["waits"] += is_priority_wait(bridge._nav_failure_reason)
            if entry["departed"] is None and (
                math.dist((bridge.pose["x"], bridge.pose["y"]), entry["start"]) > 0.05
            ):
                entry["departed"] = clock[0] - started
            entry["explorer"].tick()
            if bridge.nav_status == "active" and (
                math.dist((bridge.pose["x"], bridge.pose["y"]), entry["via"][-1]) < 0.05
            ):
                bridge._finish_goal("succeeded", bridge._goal_generation)
                entry["driver"].speed = 0.0
                entry["arrived"] = True
            assert not strict or entry["explorer"].active or entry["arrived"], (
                robot,
                entry["explorer"].status,
                entry["explorer"].reason,
            )
        for a, b in [(a, b) for a in bridges for b in bridges if a.id < b.id]:
            closest = min(
                closest,
                math.dist((a.pose["x"], a.pose["y"]), (b.pose["x"], b.pose["y"])),
            )
        if all(entry["arrived"] for entry in fleet.values()):
            break
    outcome = {
        robot: (
            entry["arrived"],
            entry["yields"],
            entry["waits"],
            entry["mgg"].routes,
            entry["departed"],
        )
        for robot, entry in fleet.items()
    }
    return outcome, closest


def _converging_curves(spacing):
    """Review r2: two robots ``spacing`` apart drive north 0.62 m, turn 45°
    inward, cross, and go on to distant, different endpoints."""
    half = spacing / 2.0
    diagonal = 1.0 / math.sqrt(2.0)
    robots = {}
    for robot, x0, inward in (("robot_0", -half, 1.0), ("robot_1", half, -1.0)):
        turn = (x0, 0.62)
        far = (x0 + inward * 6.0 * diagonal, 0.62 + 6.0 * diagonal)
        robots[robot] = ((x0, 0.0), [turn, far])
    return robots


def test_close_zone_band_is_what_a_peer_from_rest_closes_before_a_stop():
    """v_max (publication period + latency) + v_max^2 / (2 a_brake)."""
    monitor = _scout()
    assert monitor.close_band_m == pytest.approx(0.6 * (0.6 + 0.1) + 0.36)
    softer = _scout(brake_decel_mps2=0.3, publication_period_s=1.0)
    assert softer.close_band_m == pytest.approx(0.6 * 1.1 + 0.36 / 0.6)


def _standing_peer(monitor, peer, at, since=0.0, period=0.6):
    """Feed ``monitor`` a peer standing at ``at`` from ``since`` to ``since + 3``
    s, with the robot inactive and at rest."""
    here = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    t = since
    while t <= since + 3.0 + 1e-9:
        monitor.observe(t, here, {peer: (*at, t)}, active=False)
        t += period
    return t - period


def test_departing_from_rest_the_lower_id_waits_for_the_settle_period():
    path = _path((0.0, 0.0), (4.0, 0.0))
    here = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    low = _scout(robot_id="robot_2")
    seen = _standing_peer(low, "robot_3", (-0.85, 0.0))
    peers = {"robot_3": (-0.85, 0.0, seen)}
    verdict = low.observe(seen, here, peers, path=path)
    assert verdict is not None and verdict.peer_id == "robot_3"
    reason = verdict.reason()
    assert reason.startswith("waiting for peer robot_3 to depart")
    assert is_priority_wait(reason) and is_peer_stop(reason)
    assert not is_peer_yield(reason) and yielded_peer(reason) == "robot_3"
    # Still waiting 3.9 s after it first wanted to go ...
    peers = {"robot_3": (-0.85, 0.0, seen + 3.6)}
    assert low.observe(seen + 3.9, here, peers, path=path) is not None
    # ... and free to leave once the peer stood still 4 s since then.
    peers = {"robot_3": (-0.85, 0.0, seen + 4.2)}
    assert low.observe(seen + 4.2, here, peers, path=path) is None


def test_departing_from_rest_the_higher_id_relies_on_a_known_stationary_peer():
    path = _path((0.0, 0.0), (4.0, 0.0))
    here = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    high = _scout(robot_id="robot_3", halves={"robot_2": SCOUT_HALF_M})
    seen = _standing_peer(high, "robot_2", (-0.70, 0.0))
    assert high.observe(seen, here, {"robot_2": (-0.70, 0.0, seen)}, path=path) is None
    # Not with a stale pose (older than one publication period) ...
    stale = _scout(robot_id="robot_3", halves={"robot_2": SCOUT_HALF_M})
    seen = _standing_peer(stale, "robot_2", (-0.70, 0.0))
    peers = {"robot_2": (-0.70, 0.0, seen)}
    assert stale.observe(seen + 0.7, here, peers, path=path) is not None
    # ... nor with a single pose, whose velocity is unknown.
    fresh = _scout(robot_id="robot_3", halves={"robot_2": SCOUT_HALF_M})
    assert fresh.observe(5.0, here, {"robot_2": (-0.70, 0.0, 5.0)}, path=path)


def test_a_moving_peer_restarts_the_settle_period():
    path = _path((0.0, 0.0), (4.0, 0.0))
    here = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    low = _scout(robot_id="robot_2")
    seen = _standing_peer(low, "robot_3", (-0.85, 0.0))
    assert low.observe(seen, here, {"robot_3": (-0.85, 0.0, seen)}, path=path)
    # The peer shuffles 0.1 m and stands again: its stillness starts anew.
    t = seen + 0.6
    low.observe(t, here, {"robot_3": (-0.95, 0.0, t)}, path=path)
    for step in range(1, 7):
        t = seen + 0.6 + 0.6 * step
        stopped = low.observe(t, here, {"robot_3": (-0.95, 0.0, t)}, path=path)
    assert t - seen > 4.0 and stopped is not None
    t += 0.6
    assert low.observe(t, here, {"robot_3": (-0.95, 0.0, t)}, path=path) is None


def test_intent_resets_after_the_route_has_been_gone_15_s_or_the_peer_left():
    path = _path((0.0, 0.0), (4.0, 0.0))
    here = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    low = _scout(robot_id="robot_2")
    seen = _standing_peer(low, "robot_3", (-0.85, 0.0))
    assert low.observe(seen, here, {"robot_3": (-0.85, 0.0, seen)}, path=path)
    # 15.1 s with no active route: the next departure waits a full period.
    t = seen
    while t < seen + 15.1:
        t += 0.6
        low.observe(t, here, {"robot_3": (-0.85, 0.0, t)}, active=False)
    assert low.observe(t, here, {"robot_3": (-0.85, 0.0, t)}, path=path)
    assert low.observe(t + 3.9, here, {"robot_3": (-0.85, 0.0, t + 3.6)}, path=path)
    assert (
        low.observe(t + 4.2, here, {"robot_3": (-0.85, 0.0, t + 4.2)}, path=path)
        is None
    )


def test_a_peers_stillness_while_it_waits_for_a_higher_id_does_not_count():
    """robot_0 waits for robot_1, which stands still only because robot_2
    is beside it. robot_0's wait runs from when robot_2 left robot_1's close
    zone, not from when robot_0 first wanted to go."""
    path = _path((0.0, 0.0), (0.0, 4.0))
    here = {"x": 0.0, "y": 0.0, "yaw": math.pi / 2}
    low = _scout(robot_id="robot_0", halves=SCOUT_HALVES)
    t = 0.0
    while t <= 3.0 + 1e-9:
        peers = {"robot_1": (0.8, 0.0, t), "robot_2": (1.6, 0.0, t)}
        low.observe(t, here, peers, active=False)
        t += 0.6
    assert low.observe(
        t, here, {"robot_1": (0.8, 0.0, t), "robot_2": (1.6, 0.0, t)}, path=path
    )
    wanted = t
    # robot_2 drives off; `last_in` is when it was last seen in robot_1's
    # close zone.
    last_in = wanted
    while t < wanted + 6.0:
        t += 0.6
        x2 = 1.6 + 0.6 * (t - wanted)
        if x2 - 0.8 < 0.712 + low.close_band_m:
            last_in = t
        peers = {"robot_1": (0.8, 0.0, t), "robot_2": (x2, 0.0, t)}
        verdict = low.observe(t, here, peers, path=path)
        if t < last_in + 4.0 - 1e-9:
            assert verdict is not None and verdict.peer_id == "robot_1", t
    assert last_in > wanted, "robot_1 was gated after robot_0 wanted to go"
    assert t >= last_in + 4.0 and verdict is None


def test_a_moving_robot_is_not_held_by_departure_priority():
    """A lower-id Scout driving past a parked Spot is not departing from rest."""
    path = _path((-4.0, 0.0), (4.0, 0.0))
    verdict, _t, here = _run(
        _scout(robot_id="robot_2"),
        (-4.0, 0.0),
        (0.6, 0.0),
        {"robot_3": _parked(0.0, 0.97)},
        path=path,
        seconds=13.0,
    )
    assert verdict is None and here["x"] > 3.5


# ----------------------------------------------- simultaneous departures


SPACINGS = [round(0.65 + 0.05 * i, 2) for i in range(20)]  # 0.65 ... 1.60
PHASE_PAIRS = [(0.0, 0.0), (0.5, 0.5), (0.0, 0.3), (0.3, 0.0)]
DEPARTURE_MINIMA = {}


@pytest.mark.parametrize("phases", PHASE_PAIRS)
@pytest.mark.parametrize("spacing", SPACINGS)
def test_two_scouts_departing_on_converging_curves_never_touch(
    sim_module, clock, spacing, phases
):
    """Review r2's counterexample, as two exploring simulated bridges: parked
    10 s, both given routes at the same instant, north 0.62 m, then 45°
    inward across each other's path. Poses every 0.6 s, braking 0.5 m/s^2."""
    outcome, closest = _fleet_departure(
        sim_module,
        clock,
        _converging_curves(spacing),
        parked_s=10.0,
        phases=list(phases),
    )
    DEPARTURE_MINIMA[(spacing, phases)] = closest
    assert closest >= 2 * SCOUT_HALF_M
    for robot, (arrived, yields, waits, routes, _departed) in outcome.items():
        assert arrived, (robot, outcome)
        assert yields <= 2 and routes == yields + waits + 1
    zone = 0.712 + 0.78
    if spacing < zone:
        # The higher id leaves at once; the lower one waits its turn once,
        # leaves after it, and completes. No collision-predicted yields.
        assert outcome["robot_1"][4] < outcome["robot_0"][4]
        assert outcome["robot_1"][1:3] == (0, 0)
        assert outcome["robot_0"][1:3] == (0, 1)


def test_three_close_robots_started_at_once_leave_in_descending_id_order(
    sim_module, clock
):
    """robot_0, robot_1 and robot_2 0.8 m apart, all routes converging on one
    point 1.4 m ahead, all started together. robot_1's stillness while it
    waits for robot_2 does not settle robot_0's wait for robot_1."""
    diagonal = 1.0 / math.sqrt(2.0)
    robots = {
        "robot_0": (
            (-0.8, 0.0),
            [(-0.8, 0.62), (-0.8 + 6 * diagonal, 0.62 + 6 * diagonal)],
        ),
        "robot_1": ((0.0, 0.0), [(0.0, 6.0)]),
        "robot_2": (
            (0.8, 0.0),
            [(0.8, 0.62), (0.8 - 6 * diagonal, 0.62 + 6 * diagonal)],
        ),
    }
    outcome, closest = _fleet_departure(
        sim_module, clock, robots, parked_s=10.0, seconds=60.0
    )
    DEPARTURE_MINIMA[("three", None)] = closest
    assert closest >= 2 * SCOUT_HALF_M
    departed = {robot: result[4] for robot, result in outcome.items()}
    assert departed["robot_2"] < departed["robot_1"] < departed["robot_0"]
    for robot, (arrived, yields, waits, routes, _departed) in outcome.items():
        assert arrived, (robot, outcome)
        assert yields == 0 and routes == waits + 1
    assert outcome["robot_2"][2] == 0 and outcome["robot_1"][2] >= 1


def test_four_close_robots_started_at_once_all_complete_in_descending_order(
    sim_module, clock
):
    """ids 0-3 in a row 0.8 m apart, the outer two crossing the inner two's
    routes. robot_0 waits for three turns: waits are not failures, so no
    movement budget runs out."""
    diagonal = 1.0 / math.sqrt(2.0)
    robots = {
        "robot_0": (
            (-1.2, 0.0),
            [(-1.2, 0.62), (-1.2 + 6 * diagonal, 0.62 + 6 * diagonal)],
        ),
        "robot_1": ((-0.4, 0.0), [(-0.4, 6.0)]),
        "robot_2": ((0.4, 0.0), [(0.4, 6.0)]),
        "robot_3": (
            (1.2, 0.0),
            [(1.2, 0.62), (1.2 - 6 * diagonal, 0.62 + 6 * diagonal)],
        ),
    }
    outcome, closest = _fleet_departure(
        sim_module, clock, robots, parked_s=10.0, seconds=90.0
    )
    DEPARTURE_MINIMA[("four", None)] = closest
    assert closest >= 2 * SCOUT_HALF_M
    departed = [outcome[f"robot_{i}"][4] for i in range(3, -1, -1)]
    assert departed == sorted(departed) and len(set(departed)) == 4, outcome
    for robot, (arrived, yields, waits, routes, _departed) in outcome.items():
        assert arrived, (robot, outcome)
        assert yields == 0 and routes == waits + 1
    assert outcome["robot_0"][2] >= 2


def test_a_route_turning_back_toward_a_stationary_peer_is_stopped(sim_module, clock):
    """Review r2's third check: the higher id leaves a stationary peer 0.85 m
    away along a route that first opens the gap, then turns back across the
    peer. The prediction stops it before the turn, and braking keeps it off."""
    feed = _PeerFeed(clock)
    peer = _Parked("robot_0", -0.85, 0.0)
    bridge, _generation, handle = _bridge_for(
        sim_module,
        "robot_1",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        None,
        feed,
        submit=False,
    )
    bridge._peer_separation = _monitor(SCOUT_HALF_M, SCOUT_HALVES, robot_id="robot_1")
    feed.add(peer, clock[0])
    feed.add(bridge, clock[0] + 0.2)
    driver = _PathDriver(bridge)
    for _ in range(40):
        _tick(clock, feed, (bridge,), (driver,))
    from test_route_progress import _submit

    route = PlannerPath(
        "robot_1/odom",
        1,
        tuple(
            PlannerPose(x, y, 0.0, 0.0, 0.0, 0.0, 1.0)
            for x, y in [(0.0, 0.0), (0.4, 0.0), (0.4, 0.3), (-2.0, 0.3)]
        ),
    )
    generation, handle = _submit(bridge, route)
    closest = math.inf
    moved = 0.0
    for _ in range(200):
        _tick(clock, feed, (bridge,), (driver,))
        here = (bridge.pose["x"], bridge.pose["y"])
        closest = min(closest, math.dist(here, (peer.pose["x"], peer.pose["y"])))
        moved = max(moved, here[0])
    assert moved > 0.2, "the opening leg is driven"
    assert bridge.nav_status == "failed"
    assert yielded_peer(bridge._nav_failure_reason) == "robot_0"
    handle.cancel_goal_async.assert_called_once()
    assert closest >= 2 * SCOUT_HALF_M


def test_waiting_for_a_peer_that_keeps_moving_nearby_is_capped(sim_module, clock):
    """A lower-id Scout at rest while a Spot keeps driving to and fro beside
    it: it waits its turn, uncounted, for 30 s of holds, then each further
    wait is a counted peer stop and exploration ends blocked."""
    feed = _PeerFeed(clock)
    bridge, explorer = _exploring_bridge(
        sim_module,
        feed,
        "robot_2",
        SCOUT_HALF_M,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    spot = _Parked("robot_3", -1.0, 1.0)
    feed.add(spot, clock[0])
    feed.add(bridge, clock[0] + 0.2)
    driver = _Driver(bridge, 0.0)
    shuttle = [0.3]

    def move_spot():
        spot.pose["x"] += shuttle[0] * 0.05
        if abs(spot.pose["x"]) >= 1.0:
            shuttle[0] = -shuttle[0]

    for _ in range(40):
        move_spot()
        _tick(clock, feed, (bridge,), (driver,))
    mgg = _FakeMgg(bridge, explorer, (4.0, 0.0))
    explorer.start()
    started = clock[0]
    waits = 0
    for _ in range(int(80.0 / 0.05)):
        mgg.serve()
        move_spot()
        was = bridge.nav_status
        _tick(clock, feed, (bridge,), (driver,))
        if was == "active" and bridge.nav_status == "failed":
            assert is_priority_wait(bridge._nav_failure_reason)
            waits += 1
        explorer.tick()
        if not explorer.active:
            break
    assert not explorer.active and explorer.status == "blocked"
    assert "waiting for peer robot_3 to depart" in explorer.reason
    assert "after 7 peer stops without progress" in explorer.reason
    assert clock[0] - started > 30.0
    # Eight uncounted 4 s holds reach the 30 s cap, then six counted peer
    # stops; the seventh blocks.
    assert waits == 8 + 7
    assert bridge.pose["x"] == 0.0, "never moved"


@pytest.mark.xfail(
    strict=True,
    reason=(
        "Review r3 P0, waived as a documented residual: an asynchronous start "
        "of the higher id just as the lower id's settle expires. Needs a "
        "departure-intent protocol and higher-rate peer state (follow-up)."
    ),
)
@pytest.mark.parametrize(
    "offset, phases",
    [(4.1, (0.4, 0.4)), (4.5, (0.2, 0.4)), (4.55, (0.2, 0.4))],
)
def test_higher_id_starting_as_the_lower_ids_settle_expires_keeps_apart(
    sim_module, clock, offset, phases
):
    """The follow-up's target. Two Scouts 0.70 m apart on the converging
    curves; only robot_0 (the lower id) gets a route at first and waits its
    turn; robot_1 gets its first route ``offset`` s later, just as robot_0's
    settle expires. Both see the other standing and leave together; a sweep
    of 306 offsets/phases/spacings put 12 below the 0.612 m floor (worst
    0.537 m)."""
    _outcome, closest = _fleet_departure(
        sim_module,
        clock,
        _converging_curves(0.70),
        parked_s=10.0,
        seconds=30.0,
        phases=list(phases),
        start_after={"robot_1": offset},
    )
    assert closest >= 2 * SCOUT_HALF_M


# ------------------------------------------------------------ aerial peers

# A drone scout: peer poses are 2-D and carry no flight state, so the
# monitor cannot tell a drone hovering over the route from one on the ground
# in the way. Aerial peers are not watched at all; a flying drone keeps clear
# of the ground robots itself (EGO-Planner).
DRONE_ID = "robot_4"
DRONE_HALVES = {**HALVES, "robot_0": SCOUT_HALF_M, DRONE_ID: 0.25}


@pytest.mark.parametrize(
    "hover",
    [
        (1.0, 0.0),  # over the route, 1 m ahead of the robot
        (3.0, 0.0),  # over the route, further on
        (0.0, 1.0),  # beside the robot's start, 1 m off the route
        (3.0, 0.5),  # beside the route, 0.5 m off it
    ],
)
def test_a_drone_hovering_over_or_beside_the_route_causes_no_yield_or_wait(hover):
    """robot_0, the lowest id, leaves from rest past a hovering drone. A
    ground peer standing there would stop it or make it wait its turn."""
    path = _path((0.0, 0.0), (6.0, 0.0))

    def drive(monitor):
        return _run(
            monitor,
            (0.0, 0.0),
            (0.6, 0.0),
            {DRONE_ID: _parked(*hover)},
            path=path,
            seconds=10.0,
            history_s=3.0,
        )

    as_ground, _t, _here = drive(_scout(DRONE_HALVES, robot_id="robot_0"))
    assert as_ground is not None and is_peer_stop(as_ground.reason())
    monitor = _scout(DRONE_HALVES, robot_id="robot_0", aerial_peer_ids={DRONE_ID})
    verdict, _t, here = drive(monitor)
    assert verdict is None and here["x"] == pytest.approx(6.0)


def test_a_hovering_drone_takes_no_part_in_departure_priority():
    """robot_0 waits its turn for robot_1, a stationary Scout, which has the
    drone robot_2 hovering beside it the whole time. A ground robot_2 there
    would keep robot_1 gated (it may be standing only to wait for robot_2),
    and robot_0 would never go; the drone does not, so robot_0 leaves after
    one settle period."""
    path = _path((0.0, 0.0), (0.0, 4.0))
    here = {"x": 0.0, "y": 0.0, "yaw": math.pi / 2}

    def wait_until_free(monitor, seconds=12.0):
        t = 0.0
        while t <= 3.0 + 1e-9:
            peers = {"robot_1": (0.8, 0.0, t), "robot_2": (1.6, 0.0, t)}
            monitor.observe(t, here, peers, active=False)
            t += 0.6
        wanted = t
        while t < wanted + seconds:
            peers = {"robot_1": (0.8, 0.0, t), "robot_2": (1.6, 0.0, t)}
            verdict = monitor.observe(t, here, peers, path=path)
            if verdict is None:
                return t - wanted
            assert verdict.peer_id == "robot_1" and verdict.priority_wait_s
            t += 0.6
        return None

    assert wait_until_free(_scout(robot_id="robot_0", halves=SCOUT_HALVES)) is None
    monitor = _scout(
        robot_id="robot_0", halves=SCOUT_HALVES, aerial_peer_ids={"robot_2"}
    )
    waited = wait_until_free(monitor)
    assert waited is not None and 4.0 - 1e-9 <= waited <= 4.0 + 0.6


def test_fleet_aerial_ids_and_monitors_of_a_fleet_with_a_drone(sim_module, monkeypatch):
    """build_bridges hands every bridge the fleet's aerial ids: a ground
    robot's monitor ignores the drone, and the drone has no monitor (and no
    tilt retreat: its spec carries ``flight``)."""
    import sys
    import types

    class DroneBridge(sim_module.RobotBridge):
        """The real one needs MGG's messages; RobotBridge decides both."""

        def __init__(self, *args, fleet_cfg=None, **kwargs):
            super().__init__(*args, **kwargs)

    monkeypatch.setitem(
        sys.modules, "drone_bridge", types.SimpleNamespace(DroneBridge=DroneBridge)
    )
    platforms = ["scout_mini", "drone", "spot"]
    assert sim_module.fleet_aerial_ids("robot_", platforms) == {"robot_1"}
    scout, drone, spot = sim_module.build_bridges(
        MagicMock(), "http://backend", "robot_", platforms, {}, {}
    )
    for ground in (scout, spot):
        assert ground._peer_separation.aerial_peer_ids == {"robot_1"}
        assert ground._peer_separation.robot_id == ground.id
    assert drone._peer_separation is None
    assert drone._tilt_retreat is None


def test_sim_scout_drives_under_a_hovering_drone_and_completes(sim_module, clock):
    """The watchdog end to end: the drone robot_4 hovers over the middle of
    Scout robot_0's route, its pose published like any peer's."""
    feed = _PeerFeed(clock)
    goal = (4.0, 0.0)
    scout, generation, handle = _bridge_for(
        sim_module,
        "robot_0",
        SCOUT_HALF_M,
        {"x": -4.0, "y": 0.0, "yaw": 0.0},
        _path((-4.0, 0.0), goal, frame="robot_0/odom"),
        feed,
    )
    scout._peer_separation = sim_module.peer_separation_monitor(
        sim_module.robot_spec("scout_mini"),
        DRONE_HALVES,
        {},
        "robot_0",
        aerial_peer_ids=frozenset({DRONE_ID}),
    )
    feed.add(_Parked(DRONE_ID, 0.0, 0.0), clock[0])
    feed.add(scout, clock[0] + 0.2)
    driver = _Driver(scout, 0.0)
    for _ in range(400):
        _tick(clock, feed, (scout,), (driver,))
        _complete_when_arrived(scout, generation, goal)
    assert scout.nav_status == "succeeded", scout._nav_failure_reason
    handle.cancel_goal_async.assert_not_called()
