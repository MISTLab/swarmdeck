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
    DEFAULT_BRAKE_DECEL_MPS2,
    DEFAULT_GAP_MARGIN_M,
    PeerSeparationMonitor,
    is_peer_yield,
    peer_yield_hold_s,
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


def _scout(**kwargs):
    return PeerSeparationMonitor(SCOUT_HALF_M, HALVES, **kwargs)


def _run(monitor, own, velocity, peers, *, path=None, seconds=8.0, period=0.6):
    """Drive the monitor at 20 Hz: the robot from ``own`` at ``velocity``, each
    peer ``id -> t -> (x, y)`` published every ``period`` seconds.

    Returns (first verdict or None, time of it, robot position then).
    """
    published = {}
    dt = 0.05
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
        verdict = monitor.observe(t, here, dict(published), path=path)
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
    0.956 m required; MGG's peer pin can keep such a route, so stopping on it
    would only spend the movement budget."""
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
    # As the bridge builds it: the margin bounded by MGG's peer clearance.
    bridge._peer_separation = PeerSeparationMonitor(
        platform_half, HALVES, pin_clearance_m=0.6 + platform_half + 0.025
    )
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
    assert bridge._escape_from is None and bridge.mode == "idle"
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
    # MGG keeps a Scout 0.6 + 0.662 / 2 = 0.931 m from a peer's centre, so
    # of the 0.1 m margin over the 0.856 m half-lengths only 0.055 m remains.
    assert default.pin_clearance_m == pytest.approx(0.931)
    assert default.required_gap_m("robot_1") == pytest.approx(0.911)
    assert default.brake_decel_mps2 == 0.5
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


def test_margin_is_what_mgg_peer_clearance_leaves_over_the_half_lengths():
    """margin = clamp(pin clearance - half-length sum - 0.02, 0, 0.1)."""
    scout = PeerSeparationMonitor(SCOUT_HALF_M, HALVES, pin_clearance_m=0.931)
    assert scout.required_gap_m("robot_3") == pytest.approx(0.931 - 0.02)
    assert scout.required_gap_m("robot_2") == pytest.approx(2 * SCOUT_HALF_M + 0.1)
    bunker = PeerSeparationMonitor(BUNKER_HALF_M, HALVES, pin_clearance_m=1.1365)
    assert bunker.required_gap_m("robot_3") == pytest.approx(1.1365 - 0.02)
    # Never below the physical half-length sum, however small the clearance.
    tight = PeerSeparationMonitor(SCOUT_HALF_M, HALVES, pin_clearance_m=0.5)
    assert tight.required_gap_m("robot_3") == pytest.approx(CONTACT_M)
    # The explicit override still replaces the gap.
    fixed = PeerSeparationMonitor(
        SCOUT_HALF_M, HALVES, pin_clearance_m=0.931, stop_distance_m=2.0
    )
    assert fixed.required_gap_m("robot_3") == 2.0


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


def _exploring_bridge(sim_module, feed, robot, half, pin_clearance, pose):
    """A simulated robot whose MGG exploration drives it with a real monitor."""
    from adapters.test.test_exploration import rig
    from test_route_progress import _accepted_handle, _ImmediateFuture

    bridge, _generation, _handle = _bridge_for(
        sim_module, robot, half, pose, None, feed, submit=False
    )
    bridge._peer_separation = PeerSeparationMonitor(
        half, HALVES, pin_clearance_m=pin_clearance
    )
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
        self.stamp += 1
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
    """Stand ``warm_up_s``, then explore; True once the robot arrives."""
    driver = _Driver(bridge, 0.0)
    for _ in range(int(round(warm_up_s / 0.05))):
        _tick(clock, feed, (bridge,), (driver,))
    mgg = _FakeMgg(bridge, explorer, goal)
    explorer.start()
    yields = 0
    for _ in range(int(round(seconds / 0.05))):
        mgg.serve()
        was = bridge.nav_status
        _tick(clock, feed, (bridge,), (driver,))
        if (
            was == "active"
            and bridge.nav_status == "failed"
            and is_peer_yield(bridge._nav_failure_reason)
        ):
            yields += 1
        explorer.tick()
        if bridge.nav_status == "active" and (
            math.dist((bridge.pose["x"], bridge.pose["y"]), goal) < 0.05
        ):
            bridge._finish_goal("succeeded", bridge._goal_generation)
            return True, yields, mgg.routes
        assert explorer.active, (explorer.status, explorer.reason)
    return False, yields, mgg.routes


@pytest.mark.parametrize(
    "robot, half, pin, lateral",
    [
        # Review r1: a Scout passing a stationary Spot 0.93 m away, and a
        # Bunker passing one 1.15 m away; MGG admits both routes.
        ("robot_2", SCOUT_HALF_M, 0.931, 0.93),
        ("robot_0", BUNKER_HALF_M, 1.1365, 1.15),
    ],
)
@pytest.mark.parametrize("start_x", [-4.0, -0.1])
def test_mgg_valid_pass_beside_a_stationary_spot_completes(
    sim_module, clock, robot, half, pin, lateral, start_x
):
    feed = _PeerFeed(clock)
    bridge, explorer = _exploring_bridge(
        sim_module, feed, robot, half, pin, {"x": start_x, "y": 0.0, "yaw": 0.0}
    )
    spot = _Parked("robot_3", 0.0, lateral)
    feed.add(spot, clock[0])
    feed.add(bridge, clock[0] + 0.2)
    arrived, yields, routes = _explore_to(
        clock, feed, bridge, explorer, (4.0, 0.0), warm_up_s=2.0
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    assert yields == 0 and routes == 1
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
        1.1365,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    side = spacing / math.sqrt(2.0)
    feed.add(_Parked("robot_3", side, side), clock[0] + 0.05)
    feed.add(bridge, clock[0] + 0.05)
    arrived, yields, routes = _explore_to(
        clock, feed, bridge, explorer, (8.0, 0.0), warm_up_s=0.0
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    assert yields <= 1 and routes == 1 + yields
    assert explorer.active
    assert explorer.controller_replan_attempts == yields
    assert yields <= explorer.controller_replan_max_attempts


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
        1.1365,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    feed.add(_Parked("robot_3", 0.6, 1.2), clock[0] + 0.05)
    feed.add(bridge, clock[0] + 0.05)
    arrived, yields, routes = _explore_to(
        clock, feed, bridge, explorer, (8.0, 0.0), warm_up_s=0.3
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    assert yields == 1 and routes == 2
    assert explorer.controller_replan_attempts == 1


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
    monitor = _scout(pin_clearance_m=0.931)
    path = _path((0.0, 0.0), goal)
    verdict, _t, here = _run(
        monitor, (0.0, 0.0), (0.6, 0.0), {"robot_3": _parked(*peer)}, path=path
    )
    assert verdict is None and here["x"] > 3.5


def test_inside_the_gap_a_route_closing_by_less_than_the_tolerance_proceeds():
    """0.9 m from the Spot, passing 0.015 m closer, at 0.885 m."""
    monitor = _scout(pin_clearance_m=0.931)
    x = -math.sqrt(0.9**2 - 0.885**2)
    path = _path((x, 0.0), (4.0, 0.0))
    verdict = None
    for step in range(2):
        verdict = verdict or monitor.observe(
            0.6 * step,
            {"x": x, "y": 0.0},
            {"robot_3": (0.0, 0.885, 0.6 * step)},
            path=path,
        )
    assert verdict is None


def test_below_the_half_length_sum_any_approach_stops():
    """The physical floor: 0.86 m from the Spot, a pass whose closest point
    is 0.85 m, only 0.01 m nearer, still stops."""
    monitor = _scout(pin_clearance_m=0.931)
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
def test_scout_parked_inside_the_gap_departs_and_completes(
    sim_module, clock, peer, goal
):
    """Review round 2 residual 2: a Scout parked 0.85 m from a stationary Spot
    leaves along a route that does not bring it closer."""
    feed = _PeerFeed(clock)
    bridge, explorer = _exploring_bridge(
        sim_module,
        feed,
        "robot_2",
        SCOUT_HALF_M,
        0.931,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    feed.add(_Parked("robot_3", *peer), clock[0])
    feed.add(bridge, clock[0] + 0.2)
    arrived, yields, routes = _explore_to(
        clock, feed, bridge, explorer, goal, warm_up_s=2.0
    )
    assert arrived, (bridge.nav_status, bridge._nav_failure_reason, explorer.reason)
    assert yields == 0 and routes == 1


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
