"""The simulated drone's adapter, without a ROS graph."""

import importlib
import math
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from adapters.drone_battery import DroneBattery
from adapters.drone_config import BatteryConfig, DroneConfig
from adapters.drone_teleop import TeleopSetpoint
from adapters.ego_route import EgoRoute
from adapters.exploration import PlannerPath, PlannerPose
from adapters.flight_state import FLYING, LANDED, LANDING, RETURNING
from adapters.flight_supervisor import LANDED_REASON, FlightSupervisor, Hold
from adapters.drone_clearance import ObstacleCells
from adapters.landing_ground import GroundPatchMap, LandingCheck


@pytest.fixture(scope="module")
def drone_module(sim_module):
    module = importlib.import_module("drone_bridge")
    yield module
    import sys

    sys.modules.pop("drone_bridge", None)


def make_bridge(drone_module, sim_module, state=FLYING):
    bridge = drone_module.DroneBridge.__new__(drone_module.DroneBridge)
    bridge.id = "robot_4"
    bridge.robot_type = "iridia_drone"
    bridge.t0 = time.monotonic()
    bridge.navigation_frame = "robot_4/odom"
    bridge.node = MagicMock()
    bridge.node._swarmdeck_shared_subscriptions = {}
    bridge.goal = None
    bridge.planned_path = []
    bridge.nav_status = "idle"
    bridge.mode = "idle"
    bridge.battery = None
    bridge._goal_generation = 0
    bridge._goal_handle = None
    bridge._goal_lock = threading.RLock()
    bridge._nav_execution_enabled = False
    bridge._nav_failure_reason = None
    bridge._nav_quiet_unknown = False
    bridge._last_link_at = time.monotonic()
    bridge._pending_drive = None
    bridge.cfg = dict(sim_module.TRANSPORT_DEFAULTS)
    bridge.exploration = None
    bridge.pub_cmd = MagicMock()
    config = DroneConfig()
    battery = DroneBattery(config.battery, config.cruise_mps)
    bridge.flight_config = config
    bridge.battery_model = battery
    # Use the same clock as _flight_tick. A host booted less than 1000 s
    # ago would otherwise drain the battery on the first synthetic tick.
    bridge.supervisor = FlightSupervisor(config, battery, drone_module.time.monotonic())
    bridge.supervisor._machine.state = state
    bridge.ground = GroundPatchMap()
    bridge.obstacles = ObstacleCells()
    bridge.clearance_unresolved = 0
    bridge._level_ground = None
    bridge.lidar_z = -0.08
    bridge._latest_points = None
    bridge._latest_points_at = None
    from adapters.drone_retreat import BreadcrumbRetreat

    bridge._retreat = BreadcrumbRetreat()
    bridge._ego_state = "WAIT_TARGET"
    bridge._armed = state != LANDED
    bridge._colliding = False
    bridge._setpoints_lost = False
    bridge._velocity = (0.0, 0.0, 0.0)
    bridge._climb_filter = drone_module.ClimbRateFilter()
    bridge._climb_mps = 0.0
    bridge._odom_at = time.monotonic()
    bridge._setpoint_status = None
    bridge._waiting_since = None
    bridge.in_fleet = state != LANDED
    bridge._pad = (0.0, 0.0, 0.125)
    bridge._home_route_m = None
    bridge._home_probe = None
    bridge._next_home_probe = 0.0
    bridge._objectives = {}
    bridge._route_objective = None
    bridge._return_generation = None
    bridge._return_retry_generation = None
    bridge.teleop = TeleopSetpoint()
    bridge._teleop_command = None
    bridge._last_drive_at = 0.0
    bridge.map_pose = lambda: {"x": 1.0, "y": 2.0, "z": 1.3, "yaw": 0.5}
    bridge.pub_flight_state = MagicMock()
    bridge._flight_state_sent = state
    bridge._reach_sent = None
    bridge._region_active = False
    bridge._mgg_requests = ()
    bridge._region = None
    bridge._awaited_since = None
    bridge._start_retry = None
    from adapters.drone_blocked import BlockedExplorationRetry

    bridge._blocked_retry = BlockedExplorationRetry()
    bridge._operator_epochs = __import__("itertools").count(1)
    bridge.operator_epoch = 0
    bridge._blocked_epoch = None
    bridge._blocked_hold_block = None
    bridge._blocked_restart = None
    bridge._blocked_restarts_failed = 0
    bridge._blocked_restart_failed = None
    bridge._occupied_start_ban = None
    bridge._occupied_starts = 0
    bridge._short_of_goal_s = 0.0
    bridge._settling_s = 0.0
    bridge._route_counters = dict(
        clearance_refusals=0,
        failed_sites=0,
        arrival_d2=0,
        arrival_0_5m=0,
        arrival_stopped_short=0,
        intermediate=0,
        ego_resends=0,
        ego_handshake_resends=0,
        lookahead_requests=0,
        continuations=0,
        continuations_refused=0,
        continuations_same_target=0,
    )
    bridge._last_ego_event = None
    # Every bridge that leaves the fleet or ticks the flight reaches MGG's
    # services and the reach topic.
    for name in (
        "_publish_source",
        "_publish_setpoint",
        "_publish_arm",
        "_send_ego_goal",
        "_publish_ego_cancel",
        "_reset_route_watchdog",
        "_call_leave_fleet",
        "_call_region",
        "_call_target",
        "_publish_reach",
    ):
        setattr(bridge, name, MagicMock())
    return bridge


def odometry(x, y, z, vx=0.0, vy=0.0, vz=0.0):
    """An odometry message as the ARGoS bridge sends it (level, body twist)."""
    from types import SimpleNamespace as NS

    return NS(
        pose=NS(
            pose=NS(
                position=NS(x=x, y=y, z=z),
                orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        ),
        twist=NS(twist=NS(linear=NS(x=vx, y=vy, z=vz))),
    )


def plan():
    return PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(9.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
        ),
    )


def test_a_path_becomes_ego_goals_flown_by_ego(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    generation = bridge.follow_path(plan())
    assert generation == bridge._goal_generation == 1
    assert bridge.nav_status == "active"
    assert isinstance(bridge._goal_handle, EgoRoute)
    bridge._send_ego_goal.assert_called_once_with((5.0, 2.0, 1.3))
    bridge._publish_source.assert_called_with("ego")
    assert bridge.goal["x"] == 9.0 and bridge.goal["frame_id"] == "robot_4/odom"


def test_scouting_flies_within_the_height_band(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    xs, ys = np.meshgrid(np.arange(-2.0, 12.0, 0.1), np.arange(-2.0, 6.0, 0.1))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    bridge.ground.add_points(floor, (5.0, 2.0, 5.0))
    high = PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, 4.0, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(9.0, 2.0, 4.0, 0.0, 0.0, 0.0, 1.0),
        ),
    )
    bridge.follow_path(high)
    # Only the final scouting goal is held to the band (fix round 6: MGG's
    # route is not reshaped; EGO keeps its own band); the band is the
    # drone's height above the ground, as its telemetry's height_m, with
    # base_link 0.125 m above its underside (fix round 3).
    bridge._send_ego_goal.assert_called_once_with((5.0, 2.0, 4.0))
    assert bridge._goal_handle.waypoints[-1] == (9.0, 2.0, 2.475)


@pytest.mark.parametrize("objective", ["explore", "navigate", "return_home"])
def test_identified_geometry_keeps_altitude_despite_false_wall_floor(
    drone_module, sim_module, objective
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.exploration = SimpleNamespace(
        identified=True, controller_accepted=MagicMock()
    )
    # The recorded wall-ring estimator rose with the hovering drone. It must
    # not manufacture a climb from an already admitted v2 endpoint.
    bridge._level_ground = 1.87
    bridge._objectives[0] = objective
    bridge._goal_generation = 0
    generation = bridge.follow_path(plan(), expected_generation=0)
    assert generation is not None and generation is not False
    assert bridge._goal_handle.waypoints[-1] == (9.0, 2.0, 1.3)
    bridge._send_ego_goal.assert_called_once_with((5.0, 2.0, 1.3))


def test_goal_while_landed_is_refused_with_take_off_first(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge._objectives[0] = "navigate"
    assert bridge.follow_path(plan(), expected_generation=0) is False
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason == LANDED_REASON
    bridge._send_ego_goal.assert_not_called()


def test_arrival_hovers_and_reports_success(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    bridge._ego_state = "EXEC_TRAJ"
    bridge.map_pose = lambda: {"x": 4.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    bridge._send_ego_goal.assert_called_with((9.0, 2.0, 1.3))
    bridge.map_pose = lambda: {"x": 8.8, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    assert bridge.nav_status == "succeeded" and bridge._goal_handle is None
    bridge._publish_setpoint.assert_called_with(Hold(8.8, 2.0, 1.3, 0.0))
    bridge._publish_source.assert_called_with("adapter")


@pytest.mark.parametrize(
    "objective, link, arrives",
    [
        ("explore", "ordered", True),
        ("navigate", "ordered", False),
        # Review r0 #4: legacy's "current" is a state-change heuristic, not
        # ordered attribution; its routes keep the 0.5 m arrival.
        ("explore", "legacy", False),
    ],
)
def test_a_scouting_route_arrives_where_ego_stopped_short(
    drone_module, sim_module, objective, link, arrives
):
    """diag-drone4 §1.2: EGO stopped 0.5-1.4 m short and the route re-sent
    its goal every 3 s. A scouting route arrives where EGO waits within its
    no-replan radius, the drone settled, when EGO's state is attributed to
    the goal (ordered commands); an operator's goal still arrives only
    within 0.5 m of where it was asked for."""
    from itertools import count

    from adapters.ego_link import LegacyEgoLink, OrderedEgoLink

    bridge = make_bridge(drone_module, sim_module)
    if link == "ordered":
        command = type("Command", (), {"GOAL": 1, "CANCEL": 2})
        bridge.ego_link = OrderedEgoLink(
            lambda msg: None, command, SimpleNamespace(take=count(10).__next__)
        )
    else:
        bridge.ego_link = LegacyEgoLink(lambda pose: None, lambda: None)
    bridge._objectives[0] = objective
    bridge.follow_path(plan(), expected_generation=0)
    bridge._ego_state = "EXEC_TRAJ"
    bridge.map_pose = lambda: {"x": 4.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    bridge._ego_tick()  # EGO executes the final goal
    bridge.map_pose = lambda: {"x": 8.2, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_state = "WAIT_TARGET"
    bridge._velocity = (0.5, 0.0, 0.0)
    bridge._ego_tick()
    assert bridge.nav_status == "active"  # still moving
    bridge._velocity = (0.05, 0.0, 0.0)
    bridge._ego_tick()
    assert bridge.nav_status == ("succeeded" if arrives else "active")
    assert (bridge._goal_handle is None) is arrives
    assert bridge.flight_counters()["arrival_d2"] == int(arrives)
    if arrives:
        assert bridge.flight_counters()["last_ego_event"]["branch"] == "arrival_d2"
        assert bridge.flight_counters()["last_ego_event"]["target"] == (9.0, 2.0, 1.3)


def test_an_ego_failure_fails_the_route_for_replanning(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    route = bridge._goal_handle
    route._planning_since = time.monotonic() - 10.0
    bridge._ego_state = "GEN_NEW_TRAJ"
    bridge._ego_tick()
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith("trajectory failed")


def legacy_link(bridge):
    """The bridge on a legacy EGO (goal and cancel topics), publishing into
    lists."""
    from adapters.ego_link import LegacyEgoLink

    sent, cancels = [], []
    bridge.ego_link = LegacyEgoLink(sent.append, lambda: cancels.append(True))
    del bridge._send_ego_goal, bridge._publish_ego_cancel
    bridge._pose_msg = lambda x, y, z, yaw: (x, y, z)
    return sent, cancels


def test_a_route_sent_while_ego_grinds_the_previous_goal_is_resent_not_failed(
    drone_module, sim_module, monkeypatch
):
    """Run drone-3mps (diag-drone3 §1.2): EGO kept planning route 2's goal
    past route 3's start, then took route 4's goal and a stale cancel after
    it. Neither is charged to the route: it re-sends its goal."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    sent, _cancels = legacy_link(bridge)
    bridge._on_ego_state(SimpleNamespace(data="GEN_NEW_TRAJ"))
    bridge.follow_path(plan())
    assert sent == [(5.0, 2.0, 1.3)]
    for _ in range(40):
        clock[0] += 0.1
        bridge._ego_tick()
    assert bridge.nav_status == "active", bridge._nav_failure_reason
    assert sent == [(5.0, 2.0, 1.3)] * 2
    assert bridge.flight_counters()["ego_resends"] == 1
    assert bridge.flight_counters()["last_ego_event"]["distance_m"] == pytest.approx(
        4.0
    )
    logs = " ".join(
        str(c.args[0]) for c in bridge.node.get_logger().info.call_args_list
    )
    assert "endpoint=(5.0, 2.0, 1.3), distance=4.000 m, final=False" in logs
    assert "clearance=" in logs
    # The queued goal, then the stale cancel: EGO waits, idle.
    bridge._on_ego_state(SimpleNamespace(data="WAIT_TARGET"))
    for _ in range(22):
        clock[0] += 0.1
        bridge._ego_tick()
    assert bridge.nav_status == "active"
    assert sent == [(5.0, 2.0, 1.3)] * 3
    bridge._on_ego_state(SimpleNamespace(data="EXEC_TRAJ"))
    clock[0] += 0.1
    bridge._ego_tick()
    assert bridge.nav_status == "active" and bridge._goal_handle._taken


def test_the_session_picks_the_link_to_ego(
    drone_module, sim_module, monkeypatch, tmp_path
):
    """Lane ego-exec's ordered command topic and command state by default,
    with the messages imported only then; the legacy goal/cancel topics
    when the session asks for them, without the messages."""
    import sys
    from dataclasses import replace

    from adapters.ego_link import LegacyEgoLink, OrderedEgoLink

    bridge = make_bridge(drone_module, sim_module)
    bridge.flight_config = replace(bridge.flight_config, ego_commands="legacy")
    monkeypatch.setitem(sys.modules, "traj_utils", None)
    monkeypatch.setitem(sys.modules, "traj_utils.msg", None)
    node = MagicMock()
    assert isinstance(bridge._create_ego_link(node, "/robot_4"), LegacyEgoLink)
    topics = [call.args[1] for call in node.create_publisher.call_args_list]
    assert topics == ["/robot_4/ego/goal", "/robot_4/ego/cancel"]

    messages = SimpleNamespace(PlannerCommand=MagicMock(), CommandState=object)
    monkeypatch.setitem(sys.modules, "traj_utils", SimpleNamespace(msg=messages))
    monkeypatch.setitem(sys.modules, "traj_utils.msg", messages)
    bridge = make_bridge(drone_module, sim_module)
    assert bridge.flight_config.ego_commands == "ordered"
    monkeypatch.setenv("SWARMDECK_ADAPTER_STATE_DIR", str(tmp_path))
    node = MagicMock()
    link = bridge._create_ego_link(node, "/robot_4")
    # The issued high-watermark is kept in the adapter's state directory.
    link.send_goal("pose")
    assert (tmp_path / "robot_4-ego-sequence").exists()
    assert isinstance(link, OrderedEgoLink)
    assert node.create_publisher.call_args_list[0].args[:2] == (
        messages.PlannerCommand,
        "/robot_4/ego/command",
    )
    subscription = node.create_subscription.call_args_list[0].args
    assert subscription[:3] == (
        object,
        "/robot_4/ego/planning/command_state",
        bridge._on_command_state,
    )


def side_wall(y=-2.5):
    """The SubT hangar's side wall as the drone saw it, in its odom frame."""
    xs, zs = np.meshgrid(np.arange(-2.0, 12.0, 0.1), np.arange(0.0, 3.5, 0.1))
    return np.column_stack([xs.ravel(), np.full(xs.size, y), zs.ravel()])


def beyond_the_wall(start_y=0.0):
    """Run drone-3mps route 2 (diag-drone3 §1.1): from the drone's hover to
    MGG's viewpoint 1.5 m beyond the hangar's side wall."""
    return PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(4.76, start_y, 1.3, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(3.96, -4.0, 1.55, 0.0, 0.0, 0.0, 1.0),
        ),
    )


def test_a_scouting_route_through_a_seen_wall_is_cut_before_it(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles.add_points(side_wall(), (4.76, 0.0, 1.3))
    bridge.map_pose = lambda: {"x": 4.76, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._objectives[0] = "explore"
    assert bridge.follow_path(beyond_the_wall(), expected_generation=0) == 0
    assert bridge.nav_status == "active"
    final = bridge._goal_handle.waypoints[-1]
    assert -1.6 < final[1] < -1.0  # a metre short of where it meets the wall
    bridge._send_ego_goal.assert_called_once()


def test_a_scouting_route_into_a_wall_at_hand_is_refused_unflown(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles.add_points(side_wall(), (4.76, -1.0, 1.3))
    bridge.map_pose = lambda: {"x": 4.76, "y": -1.0, "z": 1.3, "yaw": 0.0}
    bridge._objectives[0] = "explore"
    assert bridge.follow_path(beyond_the_wall(-1.0), expected_generation=0) == 0
    assert bridge.nav_status == "failed" and bridge._goal_handle is None
    assert bridge._nav_failure_reason.startswith("route refused before flight")
    from adapters.exploration import (
        is_physical_no_progress_failure,
        is_unflown_route_refusal,
    )

    assert is_unflown_route_refusal(bridge._nav_failure_reason)
    assert not is_physical_no_progress_failure(bridge._nav_failure_reason)
    bridge._send_ego_goal.assert_not_called()
    assert ("ego",) not in [c.args for c in bridge._publish_source.call_args_list]


def l_corner_walls():
    """An L corridor's inner corner: its wall along +x at y 3 up to x 8.5,
    then along +y at x 8.5, both seen floor to ceiling."""
    zs = np.arange(0.0, 3.5, 0.1)
    xs, z1 = np.meshgrid(np.arange(-2.0, 8.5, 0.1), zs)
    ys, z2 = np.meshgrid(np.arange(3.0, 12.0, 0.1), zs)
    return np.vstack(
        [
            np.column_stack([xs.ravel(), np.full(xs.size, 3.0), z1.ravel()]),
            np.column_stack([np.full(ys.size, 8.5), ys.ravel(), z2.ravel()]),
        ]
    )


def test_selector_l_corner(drone_module, sim_module, monkeypatch):
    """Exploration v2 answers a viewpoint as [pose, viewpoint]. Round an L
    corner that chord runs through the inner corner's wall: it is cut a
    metre before the wall, or refused unflown when that leaves under a
    metre, never assumed reachable; an early handover is checked the same
    and a refused one leaves the route under way to fly on."""
    from adapters.drone_clearance import first_wall_crossing
    from adapters.test.test_drone_continuity import continuity_rig

    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    bridge.obstacles.add_points(l_corner_walls(), (6.0, 0.0, 1.3))
    rig.fly(6.0, y=0.0)
    start, viewpoint = (6.0, 0.0, 1.3), (10.0, 8.0, 1.3)
    generation = bridge.follow_path(scouting_route(start, viewpoint))
    assert bridge.nav_status == "active"
    route = bridge._goal_handle
    final = route.waypoints[-1]
    wall = first_wall_crossing(
        (start, viewpoint),
        bridge.obstacles,
        touch_m=bridge.flight_config.pass_clearance_m,
    )
    cut_distance_before_wall = wall - math.dist(start, final)
    assert cut_distance_before_wall == pytest.approx(1.0, abs=0.1)
    # The selector invalidated the goal while the drone slowed for the
    # corner: the next one, from beside the inner wall, is asked for early
    # and leaves under a metre once cut.
    rig.ego(10, "EXEC_TRAJ")
    rig.fly(6.5, speed=0.1, y=1.3)
    assert bridge.lookahead_route() is None
    assert bridge.lookahead_route(early=True) is route
    goals = len(rig.goals())
    short_route_refused = (
        bridge.follow_path(
            scouting_route((6.5, 1.3, 1.3), viewpoint),
            expected_generation=generation,
            continues=route,
        )
        is False
    )
    short_route_flown = len(rig.goals()) > goals or bridge._goal_handle is not route
    assert short_route_refused and not short_route_flown
    assert bridge.nav_status == "active" and rig.cancels() == [] and not rig.held()


def banned_at(bridge, point, age_s=1.0):
    """An occupied start `age_s` ago at `point` (diag-drone4 §5 D5)."""
    bridge._occupied_start_ban = (point, time.monotonic() - age_s)


def test_after_an_occupied_start_a_route_ending_near_it_is_refused_unflown(
    drone_module, sim_module
):
    """D5: the next plan may not target within 1.5 m of the point where EGO
    found its start occupied; refused unflown, so it costs no attempt."""
    from adapters.exploration import is_unflown_route_refusal

    bridge = make_bridge(drone_module, sim_module)
    bridge._objectives[0] = "explore"
    banned_at(bridge, (9.5, 3.0, 1.3))  # 1.1 m from the end, 1 m off the path
    assert bridge.follow_path(plan(), expected_generation=0) == 0
    assert bridge.nav_status == "failed"
    assert is_unflown_route_refusal(bridge._nav_failure_reason)
    assert "occupied start" in bridge._nav_failure_reason
    bridge._send_ego_goal.assert_not_called()


def test_after_an_occupied_start_a_route_through_it_is_refused_unflown(
    drone_module, sim_module
):
    """drone-r2: the retry's straight leg passed 0.16 m from the Spot the
    last occupied start was over, 2.7 m short of its end."""
    from adapters.exploration import is_unflown_route_refusal

    bridge = make_bridge(drone_module, sim_module)
    bridge._objectives[0] = "explore"
    banned_at(bridge, (5.0, 2.3, 1.2))
    assert bridge.follow_path(plan(), expected_generation=0) == 0
    assert bridge.nav_status == "failed"
    assert is_unflown_route_refusal(bridge._nav_failure_reason)
    assert "passes" in bridge._nav_failure_reason


@pytest.mark.parametrize(
    "point, age_s",
    [
        ((5.0, 2.3, 0.7), 1.0),  # the route passes 0.6 m over it
        ((5.0, 2.8, 1.3), 1.0),  # 0.8 m beside it
        ((5.0, 2.3, 1.3), 61.0),  # the ban has expired
    ],
)
def test_a_route_clear_of_the_occupied_start_or_after_the_ban_is_flown(
    drone_module, sim_module, point, age_s
):
    bridge = make_bridge(drone_module, sim_module)
    bridge._objectives[0] = "explore"
    banned_at(bridge, point, age_s)
    assert bridge.follow_path(plan(), expected_generation=0) == 0
    assert bridge.nav_status == "active"


def test_a_route_leaving_the_occupied_start_from_over_it_is_flown(
    drone_module, sim_module
):
    """After a climb the drone hovers over the occupied start: a route away
    from there leaves the ban; it never enters it."""
    bridge = make_bridge(drone_module, sim_module)
    bridge._objectives[0] = "explore"
    banned_at(bridge, (1.0, 2.0, 0.9))
    assert bridge.follow_path(plan(), expected_generation=0) == 0
    assert bridge.nav_status == "active"


@pytest.mark.parametrize("objective", ["navigate", "return_home"])
def test_operator_goals_and_the_way_home_ignore_the_occupied_start_ban(
    drone_module, sim_module, objective
):
    bridge = make_bridge(
        drone_module,
        sim_module,
        state=RETURNING if objective == "return_home" else FLYING,
    )
    bridge._objectives[0] = objective
    banned_at(bridge, (5.0, 2.0, 1.3))
    banned_route = plan()
    assert bridge.follow_path(banned_route, expected_generation=0) == 0
    assert bridge.nav_status == "active"


def test_an_occupied_start_sets_the_ban_and_a_scouting_success_clears_it(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    bridge._ego_tick()
    point, _at = bridge._occupied_start_ban
    assert point == (1.0, 2.0, 1.3)
    bridge._objectives[2] = "explore"
    bridge._goal_generation = 2
    bridge._ego_state = "EXEC_TRAJ"
    assert bridge.follow_path(scouting_route((4.0, 2.0, 1.3), (6.0, 2.0, 1.3)), 2) == 2
    bridge.map_pose = lambda: {"x": 6.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    assert bridge.nav_status == "succeeded"
    assert bridge._occupied_start_ban is None


def test_an_operator_route_is_not_cut_at_a_wall(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles.add_points(side_wall(), (4.76, 0.0, 1.3))
    bridge._objectives[0] = "navigate"
    assert bridge.follow_path(beyond_the_wall(), expected_generation=0) == 0
    assert bridge._goal_handle.waypoints[-1] == (3.96, -4.0, 1.55)


def test_the_relay_holds_before_ego_is_cancelled(drone_module, sim_module):
    """Lane ego-exec: EGO applies a cancel only after its current optimizer
    attempt; the adapter's hold owns the setpoints first."""
    bridge = make_bridge(drone_module, sim_module)
    order = []
    bridge._publish_source.side_effect = lambda source: order.append(source)
    bridge._publish_ego_cancel.side_effect = lambda: order.append("cancel")
    bridge.follow_path(plan())
    order.clear()
    bridge._finish_route("failed", bridge._goal_generation, "x")
    assert order.index("adapter") < order.index("cancel")
    bridge.follow_path(plan())
    order.clear()
    bridge._cancel_nav()
    assert order.index("adapter") < order.index("cancel")


def hangar_corner():
    """Floor all around the pad at (0, 0) and the back wall 2 m behind it."""
    xs, ys = np.meshgrid(np.arange(-2.0, 6.0, 0.05), np.arange(-4.0, 4.0, 0.05))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    ys, zs = np.meshgrid(np.arange(-4.0, 4.0, 0.05), np.arange(0.0, 3.5, 0.05))
    wall = np.column_stack([np.full(ys.size, -2.0), ys.ravel(), zs.ravel()])
    return np.vstack([floor, wall])


def parked_robot(x=0.6, y=0.0):
    """A Spot-sized body (1.1 x 0.5 x 0.9 m) parked beside the pad."""
    xs, ys, zs = np.meshgrid(
        np.arange(x - 0.55, x + 0.55, 0.05),
        np.arange(y - 0.25, y + 0.25, 0.05),
        np.arange(0.0, 0.9, 0.05),
    )
    body = np.column_stack([xs.ravel(), ys.ravel(), zs.ravel()])
    under = (np.abs(xs.ravel() - x) < 0.55) & (np.abs(ys.ravel() - y) < 0.25)
    return body, under


def see(bridge, cloud, sensor=(3.0, 0.0, 1.2)):
    bridge.ground.add_points(cloud, sensor)
    bridge.obstacles.add_points(cloud, sensor)


def test_the_home_site_is_the_pad_when_it_is_clear(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    see(bridge, hangar_corner())
    site = bridge._home_landing_site()
    assert site.safe and (site.x, site.y) == (0.0, 0.0)


def test_no_home_site_is_chosen_next_to_a_robot_standing_there(
    drone_module, sim_module
):
    """diag-drone3 §2.2: the Spot parked 0.6 m from the pad. Every spot
    within the home tolerance has it inside its take-off space."""
    bridge = make_bridge(drone_module, sim_module)
    body, _under = parked_robot()
    corner = hangar_corner()
    floor_away = corner[
        ~((np.abs(corner[:, 0] - 0.6) < 0.6) & (np.abs(corner[:, 1]) < 0.3))
    ]
    see(bridge, np.vstack([floor_away, body]))
    site = bridge._home_landing_site()
    assert not site.safe
    assert "within 1 m of the pad" in site.reason


def test_the_pad_is_usable_again_once_rays_show_the_robot_has_left(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    body, _under = parked_robot()
    see(bridge, np.vstack([hangar_corner(), body]))
    assert not bridge._home_landing_site().safe
    # A hovering drone: each scan from a slightly different pose, through
    # different rays. A ray clears a remembered hit only by passing within
    # MISS_WIDTH_M of it (fix round 1, I1), so this takes a few more scans
    # than the three misses a single cell needs: at 10 Hz, about a second.
    rng = np.random.default_rng(0)
    corner = hangar_corner()
    for scan in range(1, 16):
        sensor = (3.0, 0.0, 1.2) + rng.uniform(-0.05, 0.05, 3) * (1, 1, 0.6)
        see(bridge, np.roll(corner, 7 * scan, axis=0), sensor)
        if bridge._home_landing_site().safe:
            break
    site = bridge._home_landing_site()
    assert site.safe and math.hypot(site.x, site.y) <= 1.0
    assert scan <= 12


def robots_reported(bridge, *positions):
    """Peer coordination holding fresh reports of robots at `positions`."""
    bridge.exploration = SimpleNamespace(
        active=False,
        coordinator=SimpleNamespace(peer_positions_in_map=lambda: list(positions)),
    )


def fuse(bridge, cloud, sensor=(3.0, 0.0, 1.2)):
    """One lidar scan as the bridge fuses it (it keeps every fourth point)."""
    bridge._fuse_scan(np.repeat(cloud, 4, axis=0), sensor, clearing=True)


def test_a_robot_that_stood_by_the_pad_and_left_does_not_stop_the_landing(
    drone_module, sim_module
):
    """fleet6-integ1-r1: a Scout Mini stood on the drone's pad while the
    drone hovered 5.4 m away, its far side beyond the rays' clearing range;
    18 minutes later the drone reached its pad and held over it to the end
    ("obstacles seen within 1.76 m of the take-off")."""
    bridge = make_bridge(drone_module, sim_module)
    far = (7.5, 0.0, 1.2)  # the robot beyond the 6 m its rays clear
    fuse(bridge, hangar_corner(), far)
    body, _under = parked_robot()
    robots_reported(bridge, (0.6, 0.0))
    fuse(bridge, np.vstack([hangar_corner(), body]), far)
    # It has driven off; the drone has not looked again.
    robots_reported(bridge)
    site = bridge._home_landing_site()
    assert site.safe and (site.x, site.y) == (0.0, 0.0)


def test_a_robot_parked_in_the_take_off_space_does_not_stop_the_landing_at_home(
    drone_module, sim_module
):
    """It can drive away; a wall cannot. The take-off is checked on the live
    scan when it comes (space_above_clear)."""
    bridge = make_bridge(drone_module, sim_module)
    fuse(bridge, hangar_corner())
    body, _under = parked_robot(x=0.0, y=1.6)  # its side 1.35 m from the pad
    robots_reported(bridge, (0.0, 1.6))
    fuse(bridge, np.vstack([hangar_corner(), body]))
    site = bridge._home_landing_site()
    assert site.safe and (site.x, site.y) == (0.0, 0.0)
    # Its body is still in the live scan, for the approach and the take-off.
    bridge._latest_points = body
    inputs = SimpleNamespace(pose=(0.0, 0.0, 0.125, 0.0))
    assert not bridge._space_above_clear(inputs)


def test_a_robot_standing_on_the_pad_leaves_no_home_site(drone_module, sim_module):
    """No site within 1 m of the pad is clear of it: the drone holds."""
    bridge = make_bridge(drone_module, sim_module)
    fuse(bridge, hangar_corner())
    body, _under = parked_robot(x=0.3, y=0.0)
    robots_reported(bridge, (0.3, 0.0))
    fuse(bridge, np.vstack([hangar_corner(), body]))
    site = bridge._home_landing_site()
    assert not site.safe
    assert "a peer robot is there" in site.reason


def test_a_home_site_never_lies_by_a_wall_it_could_not_take_off_from(
    drone_module, sim_module
):
    """diag-drone3 §2.3: the site it landed on was 0.88 m from the back
    wall, inside the 1.755 m take-off radius: no relaunch possible."""
    bridge = make_bridge(drone_module, sim_module)
    bridge._pad = (-1.12, 0.0, 0.125)
    see(bridge, hangar_corner())
    site = bridge._home_landing_site()
    assert not site.safe


def test_the_bridge_feeds_home_sites_to_a_drone_holding_at_home(
    drone_module, sim_module
):
    from adapters.landing_ground import LandingCheck

    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.supervisor._holding_home = True
    see(bridge, hangar_corner())
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    seen = []
    tick = bridge.supervisor.tick

    def record(inputs, clear=False):
        seen.append(inputs)
        return tick(inputs, clear)

    bridge.supervisor.tick = record
    bridge._flight_tick()
    assert isinstance(seen[0].home_site, LandingCheck) and seen[0].home_site.safe
    assert seen[0].away_site is not None
    assert bridge.supervisor.state == LANDING


def blocked_exploration(ended=5):
    from adapters.exploration import ExplorationEnds

    exploration = MagicMock()
    exploration.active = False
    exploration.status = "blocked"
    exploration.reason = (
        "controller recovery exhausted after 3 failed movement attempts"
    )
    exploration.end_state.return_value = ExplorationEnds(
        False, False, ended, ("blocked", None, False)
    )
    return exploration


def blocked_rig(drone_module, sim_module, monkeypatch):
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.exploration = blocked_exploration()
    bridge._request_start = MagicMock()
    return clock, bridge


def test_blocked_airborne_exploration_holds_then_asks_mgg_again(
    drone_module, sim_module, monkeypatch
):
    """Operator ruling after diag-drone3 §1.5: hold 45 s, then a fresh MGG
    plan; each step logged and alerted."""
    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    bridge._flight_tick()
    alert = next(
        a for a in bridge.supervisor.alerts() if a.code == "exploration_blocked"
    )
    assert "retry 1 of 3" in alert.message
    bridge._request_start.assert_not_called()
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    bridge._request_start.assert_called_once()
    assert bridge.supervisor.state == FLYING
    logged = " ".join(str(c) for c in bridge.node.get_logger().warn.call_args_list)
    assert "exploration blocked" in logged.lower()


def test_blocked_exploration_after_its_retries_returns_home(
    drone_module, sim_module, monkeypatch
):
    _clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    bridge._blocked_retry.retries = 3
    bridge._flight_tick()  # at once: no fourth hold (review r0 M2)
    bridge._request_start.assert_not_called()
    assert bridge.supervisor.state == RETURNING
    assert "blocked_return" in [a.code for a in bridge.supervisor.alerts()]


def test_an_operator_goal_while_blocked_takes_precedence(
    drone_module, sim_module, monkeypatch
):
    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    bridge._flight_tick()
    bridge.note_operator_command("plan_objective")  # the operator's goal
    bridge._goal_generation += 1  # flown and done
    bridge.nav_status = "succeeded"
    for _ in range(3):
        clock[0] += BLOCKED_HOLD_S
        bridge._flight_tick()
    bridge._request_start.assert_not_called()
    assert bridge.supervisor.state == FLYING


def test_an_internal_cancel_during_the_hold_keeps_the_hold(
    drone_module, sim_module, monkeypatch
):
    """Ruling after fix round 5: the hold relies only on the operator epoch,
    FLYING and teleop. A map-epoch advance cancels the goal (an internal
    cancel, routine in flight); the hold stays and the restart follows."""
    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    bridge._flight_tick()  # the hold
    generation = bridge._goal_generation
    bridge.cancel_goal()  # the mapping authority's cancel on an epoch advance
    bridge.map_epoch_advanced()
    assert bridge._goal_generation != generation
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    bridge._request_start.assert_called_once()
    assert bridge._blocked_retry.retries == 1


def test_a_low_battery_verdict_is_never_overridden_by_a_retry(
    drone_module, sim_module, monkeypatch
):
    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    bridge._flight_tick()
    bridge.supervisor.battery.charge = 0.15  # the return is due
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    bridge._request_start.assert_not_called()
    assert bridge.supervisor.state == RETURNING
    assert "low_battery_return" in [a.code for a in bridge.supervisor.alerts()]


def critical_hold_rig(drone_module, sim_module, barrier):
    """Holding over an unobserved pad at (0, 0), battery critical, the only
    safe ground 1.4-3.0 m away; a wall at x = 0.9 between if `barrier`."""
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.supervisor._holding_home = True
    bridge.supervisor.battery.charge = 0.02
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    xs, ys = np.meshgrid(np.arange(1.4, 3.0, 0.05), np.arange(-1.0, 1.0, 0.05))
    bridge.ground.add_points(
        np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)]), (0, 0, 1.3)
    )
    if barrier:
        ys, zs = np.meshgrid(np.arange(-1.5, 1.5, 0.05), np.arange(0.0, 2.5, 0.05))
        wall = np.column_stack([np.full(ys.size, 0.9), ys.ravel(), zs.ravel()])
        bridge.obstacles.add_points(wall, (0.0, 0.0, 1.3))
        bridge._latest_points = wall
    return bridge


def test_a_critical_landing_flies_to_a_site_it_can_reach_level(
    drone_module, sim_module
):
    bridge = critical_hold_rig(drone_module, sim_module, barrier=False)
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == drone_module.EMERGENCY_LANDING
    assert sup._landing_site[0] > 1.3


def landing_peers(bridge, seen_at, x, y=0.0):
    """A peer at (x, y) last heard at `seen_at` on a coordinator clock at
    100 s; peer coordination keeps a peer for 3 s."""
    from adapters.peer_coordination import PeerCoordinator, deployment_transform

    coordinator = PeerCoordinator.__new__(PeerCoordinator)
    coordinator.clock = lambda: 100.0
    coordinator.deployment_from_map = deployment_transform(
        {"x": 0.0, "y": 0.0, "yaw": 0.0}
    )
    coordinator.peer_positions = {"robot_1": (x, y, seen_at)}
    exploration = MagicMock()
    exploration.active = False
    exploration.coordinator = SimpleNamespace(
        peer_positions_in_map=coordinator.peer_positions_in_map,
        release=lambda generation: None,
    )
    bridge.exploration = exploration
    bridge._blocked_step = lambda inputs, now: []


@pytest.mark.parametrize("seen_at, refused", [(99.0, True), (96.0, False)])
def test_a_critical_landing_never_picks_a_site_by_a_fresh_peer(
    drone_module, sim_module, seen_at, refused
):
    """Operator policy after drone-r4: never land on or by a peer. Every
    safe site of the rig lies within 1.35 m of a peer at (1.8, 0); a peer
    silent for 4 s no longer counts."""
    bridge = critical_hold_rig(drone_module, sim_module, barrier=False)
    landing_peers(bridge, seen_at, 1.8)
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == drone_module.EMERGENCY_LANDING
    if refused:
        assert sup._landing_site[:2] == (0.0, 0.0)
    else:
        assert sup._landing_site[0] > 1.3


def land_away_rig(drone_module, sim_module):
    """Returning at (5, 0, 1.3) over the hangar floor, with 5 s less
    battery than the trip home and the reserve need."""
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    see(bridge, hangar_corner())
    bridge.map_pose = lambda: {"x": 5.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    sup = bridge.supervisor
    needed = sup._time_needed(bridge._flight_inputs(time.monotonic()))
    full = DroneBattery(sup.config.battery, 3.0).remaining_flight_s()
    sup.battery.charge = (needed - 5.0) / full
    return bridge


def shaft_floor(depth_m, x=5.0, y=0.0, half_m=3.0):
    """Only the floor `depth_m` under (x, y) is observed: a shaft."""
    xs, ys = np.meshgrid(
        np.arange(x - half_m, x + half_m, 0.05), np.arange(y - half_m, y + half_m, 0.05)
    )
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, -depth_m)])


def test_a_costly_fallback_site_is_budgeted_before_any_warning_and_keeps_the_reserve(
    drone_module, sim_module, monkeypatch
):
    """Review r1 (return-persist): with `warn_margin_s` 0 the home-based
    warning never asks for a site before the return, and the only site is
    the floor 20 m under the drone (about 201 s with the reserve, against
    about 134 s home). The bridge finds and caches a fallback site while
    airborne whatever the warning, so the return starts within the slack of
    that landing, and the touchdown keeps the reserve. Wired end to end:
    the bridge's own ticks, setpoints followed at 0.8 m/s level and
    0.28 m/s down."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    config = DroneConfig(battery=BatteryConfig(warn_margin_s=0.0))
    battery = DroneBattery(config.battery, config.cruise_mps)
    bridge.flight_config = config
    bridge.battery_model = battery
    sup = FlightSupervisor(config, battery, clock[0])
    sup._machine.state = FLYING
    sup._ground_z = 0.0
    bridge.supervisor = sup
    bridge.ground.add_points(shaft_floor(20.0), (5.0, 0.0, 1.3))
    pose = [5.0, 0.0, 1.3]

    def place():
        bridge.map_pose = lambda: {"x": pose[0], "y": pose[1], "z": pose[2], "yaw": 0.0}
        bridge._odom_at = clock[0]

    place()
    full = DroneBattery(config.battery, 3.0).remaining_flight_s()
    battery.charge = 260.0 / full
    dt = 0.2
    states, margin_at_return = [], None
    for _ in range(int(400 / dt)):
        clock[0] += dt
        bridge._flight_tick()
        if sup.state != (states[-1] if states else None):
            states.append(sup.state)
            if sup.state == RETURNING:
                margin_at_return = sup._verdict.margin_s
        if sup.state == LANDED:
            break
        call = bridge._publish_setpoint.call_args
        if call is None or sup.state not in (LANDING, drone_module.EMERGENCY_LANDING):
            continue
        hold = call.args[0]
        gap = math.hypot(hold.x - pose[0], hold.y - pose[1])
        step = min(gap, 0.8 * dt)
        if gap > 0.0:
            pose[0] += (hold.x - pose[0]) * step / gap
            pose[1] += (hold.y - pose[1]) * step / gap
        if hold.z < pose[2]:
            rest = -20.0 + config.base_height_m
            pose[2] = max(rest, hold.z, pose[2] - 0.28 * dt)
        place()
    assert states == [FLYING, RETURNING, LANDING, LANDED], states
    # The home budget alone would not have called the return yet.
    assert margin_at_return > config.battery.return_slack_s
    assert battery.remaining_flight_s() >= config.battery.reserve_s
    assert "no_recharge" in [a.code for a in sup.alerts()]


def test_the_fallback_site_is_looked_up_while_airborne_throttled(
    drone_module, sim_module, monkeypatch
):
    """Cheap: one lookup per FALLBACK_SITE_PERIOD_S, whatever the battery;
    the supervisor gets the cached site every tick, and says which budget
    it uses."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._last_now = clock[0]
    see(bridge, hangar_corner())
    bridge.map_pose = lambda: {"x": 5.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    looked = []
    lookup = bridge._away_landing_site
    bridge._away_landing_site = lambda *a: looked.append(a) or lookup(*a)
    seen = []
    tick = bridge.supervisor.tick
    bridge.supervisor.tick = lambda inputs, clear=False: seen.append(inputs) or tick(
        inputs, clear
    )
    for _ in range(10):
        clock[0] += 0.2
        bridge._odom_at = clock[0]
        bridge._flight_tick()
    assert len(looked) == 2
    assert all(i.fallback_site is not None and i.fallback_site.safe for i in seen)
    telemetry = bridge.supervisor.telemetry(clock[0])
    assert telemetry["budget_basis"] == "home"
    assert telemetry["fallback_needed_s"] > 120.0
    bridge.ground = GroundPatchMap()
    bridge._fallback_site = None
    clock[0] += 0.2
    bridge._flight_tick()
    assert bridge.supervisor.telemetry(clock[0])["budget_basis"] == "home_no_site"


def test_the_bridge_feeds_away_sites_once_the_battery_no_longer_covers_the_return(
    drone_module, sim_module
):
    bridge = land_away_rig(drone_module, sim_module)
    sup = bridge.supervisor
    seen = []
    tick = sup.tick

    def record(inputs, clear=False):
        seen.append(inputs)
        return tick(inputs, clear)

    sup.tick = record
    bridge._flight_tick()
    assert seen[0].away_site is None
    assert sup.state == RETURNING and sup.away_site_wanted
    bridge._flight_tick()
    assert seen[1].away_site is not None and seen[1].away_site.safe
    assert sup.state == LANDING
    assert math.hypot(sup._landing_site[0] - 5.0, sup._landing_site[1]) <= 0.2
    assert "landing_away" in [a.code for a in sup.alerts()]


@pytest.mark.parametrize("seen_at, refused", [(99.0, True), (96.0, False)])
def test_a_landing_away_never_picks_a_site_by_a_fresh_peer(
    drone_module, sim_module, seen_at, refused
):
    bridge = land_away_rig(drone_module, sim_module)
    landing_peers(bridge, seen_at, 5.0)
    bridge._flight_tick()
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == LANDING
    x, y, _ground = sup._landing_site
    distance = math.hypot(x - 5.0, y)
    if refused:
        assert distance > bridge.flight_config.footprint_radius_m + 1.0
    else:
        assert distance <= 0.2


def test_a_peer_arriving_at_the_site_during_the_descent_stops_it_and_another_site_is_chosen(
    drone_module, sim_module, monkeypatch
):
    """Review r0 #1 (return-persist): aerial platforms have no peer
    separation monitor, so the landing site is checked against fresh peers
    every tick of a non-emergency approach and descent."""
    # Back-to-back wall-clock reads can coincide, yielding a zero descent step.
    clock = fake_clock(monkeypatch, drone_module, start=time.monotonic())
    bridge = land_away_rig(drone_module, sim_module)
    landing_peers(bridge, 96.0, 5.0)  # stale: not there yet
    clock[0] += 0.05
    bridge._flight_tick()
    clock[0] += 0.05
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == LANDING
    assert math.hypot(sup._landing_site[0] - 5.0, sup._landing_site[1]) <= 0.2
    clock[0] += 0.05
    bridge._flight_tick()
    descending = bridge._publish_setpoint.call_args.args[0]
    assert descending.z < 1.3
    bridge.map_pose = lambda: {"x": 5.0, "y": 0.0, "z": 1.0, "yaw": 0.0}
    landing_peers(bridge, 99.0, 5.0)  # the peer drives under the drone
    clock[0] += 0.05
    bridge._flight_tick()
    assert sup.state == RETURNING
    held = bridge._publish_setpoint.call_args.args[0]
    assert held.z == pytest.approx(1.0)
    assert "landing_site_taken" in [a.code for a in sup.alerts()]
    clock[0] += 0.05
    bridge._flight_tick()
    assert sup.state == LANDING
    x, y, _ground = sup._landing_site
    assert math.hypot(x - 5.0, y) > bridge.flight_config.footprint_radius_m + 1.0


def foreign_pads(bridge, *zones):
    """Other robots' pads as PadExclusions projects them for a drone: (x, y,
    z, reach) in its navigation frame, its own pad never among them."""
    bridge._terrain_exclusions = SimpleNamespace(
        pads=SimpleNamespace(landing_projection=tuple(zones))
    )


def test_a_landing_away_never_picks_another_robots_empty_pad(drone_module, sim_module):
    """Review r0 #2: another drone's pad, its owner elsewhere (no peer
    there), is no landing site; another site is chosen."""
    bridge = land_away_rig(drone_module, sim_module)
    foreign_pads(bridge, (5.0, 0.0, 0.0, 2.1))
    bridge._flight_tick()
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == LANDING
    x, y, _ground = sup._landing_site
    assert math.hypot(x - 5.0, y) > 2.1


def test_with_every_site_on_another_robots_pad_the_no_site_path_follows(
    drone_module, sim_module
):
    bridge = land_away_rig(drone_module, sim_module)
    foreign_pads(bridge, (5.0, 0.0, 0.0, 10.0))
    bridge._flight_tick()
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == RETURNING
    alert = next(a for a in sup.alerts() if a.code == "no_landing_site")
    assert "another robot's pad" in alert.message


def test_a_critical_landing_never_picks_another_robots_pad(drone_module, sim_module):
    bridge = critical_hold_rig(drone_module, sim_module, barrier=False)
    foreign_pads(bridge, (2.0, 0.0, 0.0, 2.1))
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == drone_module.EMERGENCY_LANDING
    assert sup._landing_site[:2] == (0.0, 0.0)


def test_the_drones_own_home_pad_stays_a_landing_site(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    see(bridge, hangar_corner())
    foreign_pads(bridge, (4.5, 0.0, 0.0, 2.1))
    site = bridge._home_landing_site()
    assert site.safe and (site.x, site.y) == (0.0, 0.0)
    foreign_pads(bridge, (0.5, 0.0, 0.0, 2.1))
    assert not bridge._home_landing_site().safe


def test_a_barrier_on_the_approach_makes_a_critical_landing_vertical(
    drone_module, sim_module
):
    """Review r0 C1: the approach at the current altitude is checked; with
    a wall across it the drone descends in place instead."""
    bridge = critical_hold_rig(drone_module, sim_module, barrier=True)
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == drone_module.EMERGENCY_LANDING
    assert sup._landing_site[:2] == (0.0, 0.0)


def test_an_operator_landing_recharges_only_on_a_qualified_home_site(
    drone_module, sim_module
):
    """Review r0 I7: the landing's site must pass the home checks."""
    bridge = make_bridge(drone_module, sim_module)
    see(bridge, hangar_corner())
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    assert bridge.flight_command("land") is None
    assert bridge.supervisor._recharge_authorized
    bridge = make_bridge(drone_module, sim_module)
    see(bridge, hangar_corner())
    # 0.5 m from the back wall: safe ground, no take-off from it.
    bridge.map_pose = lambda: {"x": -1.5, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._pad = (-1.5, 0.0, 0.125)
    assert bridge.flight_command("land") is None
    assert bridge.supervisor.state == LANDING
    assert not bridge.supervisor._recharge_authorized


def test_a_stale_occupied_start_never_starts_a_retreat_for_a_new_goal(
    drone_module, sim_module, monkeypatch
):
    """Review r0 I5: EGO's OCCUPIED_START for goal A, still reported when
    goal B has been sent but not applied, began a retreat for B and a
    cancel that cancelled B."""
    from itertools import count

    from adapters.ego_link import OrderedEgoLink

    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    sent = []
    command = type("Command", (), {"GOAL": 1, "CANCEL": 2})
    bridge.ego_link = OrderedEgoLink(
        sent.append, command, SimpleNamespace(take=count(10).__next__)
    )
    del bridge._send_ego_goal, bridge._publish_ego_cancel
    bridge._pose_msg = lambda x, y, z, yaw: (x, y, z)
    bridge.follow_path(plan())  # goal A: sequence 10
    bridge._on_command_state(
        SimpleNamespace(command_sequence=10, goal_sequence=10, state="OCCUPIED_START")
    )
    bridge.follow_path(plan())  # goal B, not applied yet
    b = [m.sequence for m in sent if m.command == 1][-1]
    clock[0] += 0.1
    bridge._ego_tick()
    assert not bridge._retreat.active
    assert [m for m in sent if m.command == 2 and m.sequence > b] == []
    # Attributed to B, the occupied start is handled: EGO is cancelled.
    bridge._on_command_state(
        SimpleNamespace(command_sequence=b, goal_sequence=b, state="OCCUPIED_START")
    )
    clock[0] += 0.1
    bridge._ego_tick()
    assert [m for m in sent if m.command == 2 and m.sequence > b]


def test_an_automatic_restart_that_never_starts_counts_as_a_retry(
    drone_module, sim_module, monkeypatch
):
    """Review r0 I6: with MGG away, the restart retried for ever and hid the
    block, so the drone hovered on retry 1 until the battery return."""
    from adapters.drone_blocked import BLOCKED_HOLD_S, BLOCKED_RESTART_S

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)

    def stuck_start(now, automatic_epoch=None):
        bridge._start_retry = (now + 0.5, 1.0)  # refused, retried meanwhile

    bridge._request_start = MagicMock(side_effect=stuck_start)
    bridge._pump_start = MagicMock()
    bridge._flight_tick()
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    assert bridge._request_start.call_count == 1
    assert bridge._blocked_retry.retries == 1
    clock[0] += BLOCKED_RESTART_S - 1.0
    bridge._flight_tick()
    assert bridge._start_retry is not None  # still trying, within its time
    clock[0] += 1.0
    bridge._flight_tick()
    assert bridge._start_retry is None
    alert = next(
        a for a in bridge.supervisor.alerts() if a.code == "exploration_blocked"
    )
    assert "did not get exploring" in alert.message
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    assert bridge._request_start.call_count == 2
    assert bridge._blocked_retry.retries == 2


def test_an_operator_stop_during_a_failing_restart_ends_the_retries(
    drone_module, sim_module, monkeypatch
):
    """Review r1 I1: the restart's deadline outlived an operator Stop; its
    expiry made a fresh block and, 45 s on, exploration started again."""
    from adapters.drone_blocked import BLOCKED_HOLD_S, BLOCKED_RESTART_S

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)

    def stuck_start(now, automatic_epoch=None):
        bridge._start_retry = (now + 0.5, 1.0)  # MGG away

    bridge._request_start = MagicMock(side_effect=stuck_start)
    bridge._pump_start = MagicMock()
    bridge._flight_tick()
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    assert bridge._request_start.call_count == 1
    clock[0] += 5.0
    bridge.stop()  # the operator
    # Worst case: exploration still reads "blocked" after the Stop.
    for _ in range(4):
        clock[0] += BLOCKED_RESTART_S + BLOCKED_HOLD_S
        bridge._flight_tick()
    bridge._request_start.side_effect = None  # MGG is back
    for _ in range(4):
        clock[0] += BLOCKED_HOLD_S
        bridge._flight_tick()
    assert bridge._request_start.call_count == 1
    assert bridge._blocked_restart is None


def test_leaving_flight_during_a_restart_invalidates_it(
    drone_module, sim_module, monkeypatch
):
    from adapters.drone_blocked import BLOCKED_HOLD_S, BLOCKED_RESTART_S

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    bridge._request_start = MagicMock(
        side_effect=lambda now, automatic_epoch=None: setattr(
            bridge, "_start_retry", (now + 0.5, 1.0)
        )
    )
    bridge._pump_start = MagicMock()
    bridge._flight_tick()
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    bridge.supervisor._machine.state = RETURNING  # e.g. the battery return
    clock[0] += BLOCKED_RESTART_S + 1.0
    bridge._flight_tick()
    assert bridge._blocked_restart is None
    assert bridge._blocked_restarts_failed == 0


def test_a_remembered_platform_overhead_is_no_site_for_a_critical_landing(
    drone_module, sim_module
):
    """Review r1 I2: a platform top seen from above (z 1.8) stayed in the
    ground map; back under it at 1.3 m, the emergency search took it, and
    the descent commanded an ascent. Its ground must be below the drone."""
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.supervisor._holding_home = True
    bridge.supervisor.battery.charge = 0.02
    xs, ys = np.meshgrid(np.arange(1.0, 2.6, 0.05), np.arange(-0.8, 0.8, 0.05))
    platform = np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, 1.8)])
    bridge.ground.add_points(platform, (1.8, 0.0, 2.8))
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._flight_tick()
    sup = bridge.supervisor
    assert sup.state == drone_module.EMERGENCY_LANDING
    assert sup._landing_site[:2] == (0.0, 0.0)


def test_a_restart_ended_by_an_empty_path_is_its_own_not_a_takeover(
    drone_module, sim_module, monkeypatch
):
    """Review r2 I1: the automatic start succeeded (a new goal generation),
    then MGG's empty path stopped exploration before the next tick, its
    terminal status never following. That is the restart's own lifecycle:
    the deadline still spends the retry and the next hold follows."""
    from adapters.drone_blocked import BLOCKED_HOLD_S, BLOCKED_RESTART_S

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    # A start takes the drone's goal (MggExploration.start: cancel_goal).
    explorer.bridge.cancel_goal.side_effect = bridge._cancel_nav
    # And its stop's zero drive, the real one: it cancels again (review r3 I1).
    explorer.bridge.drive.side_effect = bridge.drive
    explorer.bridge._goal_lock = bridge._goal_lock
    type(explorer.bridge)._goal_generation = property(
        lambda _self: bridge._goal_generation
    )
    explorer.start()
    explorer.stop(status="blocked")
    bridge._flight_tick()  # the hold
    clock[0] += BLOCKED_HOLD_S
    generation = bridge._goal_generation
    bridge._flight_tick()  # the restart: MGG accepts the start
    assert explorer.active and bridge._blocked_retry.retries == 1
    assert bridge._goal_generation != generation
    empty_path(stamp_s=2)  # before the next tick; no status ever follows
    assert not explorer.active and explorer.end_state().awaiting_terminal
    clock[0] += 0.2
    bridge._flight_tick()
    assert bridge._blocked_restart is not None  # not taken for a takeover
    clock[0] += BLOCKED_RESTART_S
    bridge._flight_tick()
    alert = next(
        a for a in bridge.supervisor.alerts() if a.code == "exploration_blocked"
    )
    assert "retry 2 of 3" in alert.message  # spent; the next hold
    starts = explorer.start_client.call_async.call_count
    for _ in range(int((BLOCKED_HOLD_S + 30.0) / 0.2)):
        clock[0] += 0.2
        bridge._flight_tick()
    assert explorer.start_client.call_async.call_count == starts + 1
    assert bridge._blocked_retry.retries == 2


def test_an_operator_stop_after_the_restarts_empty_path_is_still_a_takeover(
    drone_module, sim_module, monkeypatch
):
    from adapters.drone_blocked import BLOCKED_HOLD_S, BLOCKED_RESTART_S

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.bridge.cancel_goal.side_effect = bridge._cancel_nav
    # And its stop's zero drive, the real one: it cancels again (review r3 I1).
    explorer.bridge.drive.side_effect = bridge.drive
    explorer.bridge._goal_lock = bridge._goal_lock
    type(explorer.bridge)._goal_generation = property(
        lambda _self: bridge._goal_generation
    )
    explorer.start()
    explorer.stop(status="blocked")
    bridge._flight_tick()
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()  # the restart
    empty_path(stamp_s=2)
    bridge.stop()  # the operator
    starts = explorer.start_client.call_async.call_count
    for _ in range(int((BLOCKED_RESTART_S + 3 * BLOCKED_HOLD_S) / 0.2)):
        clock[0] += 0.2
        bridge._flight_tick()
    assert bridge._blocked_restart is None
    assert explorer.start_client.call_async.call_count == starts
    assert not explorer.active


def operator(bridge, msg):
    """One operator command, through the adapter session's dispatch."""
    import asyncio

    from adapters.session import dispatch_command

    async def run():
        await dispatch_command(bridge, msg, asyncio.get_running_loop())

    asyncio.run(run())


def restarted_rig(drone_module, sim_module, monkeypatch):
    """A blocked drone, its automatic restart just accepted by MGG, with
    the real exploration, cancel and drive (review r3 I1, r4 I1)."""
    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.bridge.cancel_goal.side_effect = bridge._cancel_nav
    explorer.bridge.drive.side_effect = bridge.drive
    explorer.bridge._goal_lock = bridge._goal_lock
    type(explorer.bridge)._goal_generation = property(
        lambda _self: bridge._goal_generation
    )
    explorer.start()
    explorer.stop(status="blocked")
    bridge._flight_tick()  # the hold
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()  # the restart
    assert explorer.active and bridge._blocked_restart is not None
    return clock, bridge, explorer, empty_path


def no_restart_after(clock, bridge, explorer):
    from adapters.drone_blocked import BLOCKED_HOLD_S, BLOCKED_RESTART_S

    starts = explorer.start_client.call_async.call_count
    for _ in range(int((BLOCKED_RESTART_S + 3 * BLOCKED_HOLD_S) / 0.2)):
        clock[0] += 0.2
        bridge._flight_tick()
    assert bridge._blocked_restart is None
    assert explorer.start_client.call_async.call_count == starts
    assert not explorer.active


def paused_in(mock, real):
    """Make `mock` (the explorer's bridge call) pause its next call before
    running `real`: (reached, release) events."""
    reached, release = threading.Event(), threading.Event()

    def pause(*args):
        mock.side_effect = real
        reached.set()
        assert release.wait(5.0)
        return real(*args)

    mock.side_effect = pause
    return reached, release


@pytest.mark.parametrize("where", ["before the cancel", "between cancel and hold"])
def test_an_operator_stop_during_the_restarts_empty_path_stop_is_a_takeover(
    drone_module, sim_module, monkeypatch, where
):
    """Review r4 I1, the reviewer's interleaving (and its cancel-to-hold
    variant): the empty path's stop is paused and the operator's Stop comes.
    The exploration's whole ending transition holds the goal lock
    (ground-escape re-review r2), so the Stop waits for it rather than
    completing mid-transition; then it takes over. The restart must be
    gone: no further start."""
    clock, bridge, explorer, empty_path = restarted_rig(
        drone_module, sim_module, monkeypatch
    )
    mock = (
        explorer.bridge.cancel_goal
        if where == "before the cancel"
        else explorer.bridge.drive
    )
    reached, release = paused_in(mock, mock.side_effect)
    callback = threading.Thread(target=empty_path, kwargs={"stamp_s": 2})
    stopped = threading.Event()
    stop = threading.Thread(
        target=lambda: (operator(bridge, {"type": "stop"}), stopped.set())
    )
    callback.start()
    try:
        assert reached.wait(5.0)
        stop.start()
        assert not stopped.wait(0.3), "the Stop completed mid-transition"
    finally:
        release.set()
        callback.join(5.0)
        if stop.ident is not None:
            stop.join(5.0)
    assert not callback.is_alive() and not stop.is_alive()
    assert stopped.is_set()
    no_restart_after(clock, bridge, explorer)


def test_an_operator_stop_after_the_empty_path_stop_is_a_takeover(
    drone_module, sim_module, monkeypatch
):
    clock, bridge, explorer, empty_path = restarted_rig(
        drone_module, sim_module, monkeypatch
    )
    empty_path(stamp_s=2)
    operator(bridge, {"type": "stop"})
    no_restart_after(clock, bridge, explorer)


def test_the_restarts_own_empty_path_stop_keeps_the_restart(
    drone_module, sim_module, monkeypatch
):
    from adapters.drone_blocked import BLOCKED_RESTART_S

    clock, bridge, explorer, empty_path = restarted_rig(
        drone_module, sim_module, monkeypatch
    )
    empty_path(stamp_s=2)
    clock[0] += 0.2
    bridge._flight_tick()
    assert bridge._blocked_restart is not None
    clock[0] += BLOCKED_RESTART_S
    bridge._flight_tick()
    assert bridge._blocked_retry.retries == 1
    assert "retry 2 of 3" in next(
        a.message for a in bridge.supervisor.alerts() if a.code == "exploration_blocked"
    )


@pytest.mark.parametrize("message", ["hello_ack", "something_new"])
def test_a_reconnect_keeps_the_hold(drone_module, sim_module, monkeypatch, message):
    """Review r5 I1: the server's hello_ack on every reconnect (and any
    message that is not an operator command) is no takeover."""
    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    bridge._flight_tick()  # the hold
    before = bridge.operator_epoch
    operator(bridge, {"type": message})
    assert bridge.operator_epoch == before
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    bridge._request_start.assert_called_once()


def test_a_reconnect_keeps_the_restart(drone_module, sim_module, monkeypatch):
    clock, bridge, explorer, empty_path = restarted_rig(
        drone_module, sim_module, monkeypatch
    )
    empty_path(stamp_s=2)
    operator(bridge, {"type": "hello_ack"})
    clock[0] += 0.2
    bridge._flight_tick()
    assert bridge._blocked_restart is not None


def refused_return_home_during(bridge, wanted):
    """Make the blocked policy's next `wanted` decision be followed, before
    the bridge acts on it, by an operator Return Home refused for stale map
    stamps (review r5 I2: its epoch bump, then the refusal, no goal lock)."""
    from types import SimpleNamespace as NS

    step = bridge._blocked_retry.step

    def step_then_operator(*args, **kwargs):
        outcome = step(*args, **kwargs)
        if outcome == wanted:
            bridge._blocked_retry.step = step
            reader = getattr(bridge, "_mapping_authority", None)
            bridge._mapping_authority = NS(current=lambda: None)  # stale
            operator(
                bridge,
                {"type": "plan_objective", "objective": "return_home"},
            )
            bridge._mapping_authority = reader
        return outcome

    bridge._blocked_retry.step = step_then_operator


@pytest.mark.parametrize("decision", ["hold", "retry"])
def test_an_operator_command_between_the_decision_and_its_publication_wins(
    drone_module, sim_module, monkeypatch, decision
):
    """Review r5 I2: the step read the epoch again after deciding, and so
    published the older decision under the operator's newer epoch; 45 s
    later it started exploring. The epoch is captured once, first, and a
    decision whose epoch is no longer live is dropped."""
    from adapters.drone_blocked import BLOCKED_HOLD_S, HOLD, RETRY

    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    if decision == "retry":
        bridge._flight_tick()  # the hold, under the current epoch
    refused_return_home_during(bridge, HOLD if decision == "hold" else RETRY)
    if decision == "retry":
        clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()
    for _ in range(3):
        clock[0] += BLOCKED_HOLD_S
        bridge._flight_tick()
    bridge._request_start.assert_not_called()
    assert bridge._blocked_restart is None


@pytest.mark.parametrize("then_stop", [False, True], ids=["alone", "operator stop"])
def test_a_real_map_epoch_advance_during_the_hold_keeps_it(
    drone_module, sim_module, monkeypatch, then_stop
):
    """Review r5 M1: MappingAuthority._advance_lifetime() stops exploration
    (a blocked session reads "stopped" then), cancels and holds. Once a
    hold is established, exploration's status no longer ends it: the
    restart follows. An operator Stop in the same state still ends it."""
    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, _empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.bridge.cancel_goal.side_effect = bridge._cancel_nav
    explorer.bridge.drive.side_effect = bridge.drive
    explorer.bridge._goal_lock = bridge._goal_lock
    explorer.start()
    explorer.stop(status="blocked")
    bridge._flight_tick()  # the hold
    advance, restore = with_map_authority(bridge)
    advance()
    restore()
    assert explorer.status == "stopped" and not explorer.active
    if then_stop:
        operator(bridge, {"type": "stop"})
    starts = explorer.start_client.call_async.call_count
    for _ in range(int((BLOCKED_HOLD_S + 1.0) / 0.2)):
        clock[0] += 0.2
        bridge._flight_tick()
    if then_stop:
        assert explorer.start_client.call_async.call_count == starts
        assert not explorer.active
    else:
        assert explorer.start_client.call_async.call_count == starts + 1
        assert explorer.active


def holding_rig(drone_module, sim_module, monkeypatch):
    """A blocked drone holding for its automatic restart, with the real
    exploration, cancel and drive."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, _empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.bridge.cancel_goal.side_effect = bridge._cancel_nav
    explorer.bridge.drive.side_effect = bridge.drive
    explorer.bridge._goal_lock = bridge._goal_lock
    explorer.bridge.follow_path.side_effect = bridge.follow_path
    type(explorer.bridge)._goal_generation = property(
        lambda _self: bridge._goal_generation
    )
    explorer.start()
    explorer.stop(status="blocked")
    bridge._flight_tick()  # the hold
    return clock, bridge, explorer


REFUSED_OR_STOP = {
    "stale return home": {"type": "plan_objective", "objective": "return_home"},
    "refused takeoff": {"type": "flight_command", "action": "takeoff"},
    "stop": {"type": "stop"},
    "explore on": {"type": "explore", "enabled": True},
}


@pytest.mark.parametrize("command", list(REFUSED_OR_STOP))
def test_an_operator_command_during_the_automatic_start_stops_it(
    drone_module, sim_module, monkeypatch, command
):
    """Review r6 I1: the start passed the fence, and paused at the entry of
    exploration.start() while an operator command came (a Return Home
    refused for stale map stamps; a Take-off refused while flying; Stop as
    the control). Released, the start must not stand: exploration ends up
    stopped, and no route reaches EGO."""
    from types import SimpleNamespace as NS

    from adapters.drone_blocked import BLOCKED_HOLD_S
    from adapters.test.test_exploration import path

    clock, bridge, explorer = holding_rig(drone_module, sim_module, monkeypatch)
    entered, release = threading.Event(), threading.Event()
    start = explorer.start

    def paused_start():
        entered.set()
        assert release.wait(5.0)
        start()

    explorer.start = paused_start
    clock[0] += BLOCKED_HOLD_S
    tick = threading.Thread(target=bridge._flight_tick)
    tick.start()
    assert entered.wait(5.0)
    before = bridge.operator_epoch
    msg = REFUSED_OR_STOP[command]
    stale = command == "stale return home"
    reader = getattr(bridge, "_mapping_authority", None)
    if stale:
        bridge._mapping_authority = NS(current=lambda: None)
    sender = threading.Thread(target=operator, args=(bridge, msg))
    sender.start()
    while bridge.operator_epoch == before:  # the command's bump, then it waits
        time.sleep(0.001)
    release.set()
    tick.join(5.0)
    sender.join(5.0)
    assert not tick.is_alive() and not sender.is_alive()
    if stale:
        bridge._mapping_authority = reader
    explorer.on_path(path(stamp=3))  # MGG's first path, late
    for _ in range(int(3 * BLOCKED_HOLD_S / 0.2)):
        clock[0] += 0.2
        bridge._flight_tick()
    assert bridge._blocked_restart is None
    if command == "explore on":
        # The operator wants it exploring: the automatic start's
        # exploration is theirs now, and it runs on.
        assert explorer.active, (explorer.status, explorer.reason)
        return
    assert not explorer.active
    bridge._send_ego_goal.assert_not_called()


@pytest.mark.parametrize("command", ["stale return home", "explore on", "stop"])
def test_an_operator_command_after_the_automatic_start_before_the_next_tick(
    drone_module, sim_module, monkeypatch, command
):
    """Review r6 I1 ruling: the next tick compares the epoch before taking
    the start for a success. A refused command stops the automatic start's
    exploration; an operator Explore keeps it (the operator's now)."""
    from types import SimpleNamespace as NS

    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock, bridge, explorer = holding_rig(drone_module, sim_module, monkeypatch)
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()  # the automatic start
    assert explorer.active and bridge._blocked_restart is not None
    reader = getattr(bridge, "_mapping_authority", None)
    if command == "stale return home":
        bridge._mapping_authority = NS(current=lambda: None)
    operator(bridge, REFUSED_OR_STOP[command])
    bridge._mapping_authority = reader
    for _ in range(5):
        clock[0] += 0.2
        bridge._flight_tick()
    assert bridge._blocked_restart is None
    assert explorer.active is (command == "explore on")


@pytest.mark.parametrize("command", ["stale return home", "refused takeoff"])
def test_a_takeover_while_mgg_is_away_retires_the_automatic_start_retry(
    drone_module, sim_module, monkeypatch, command
):
    """Review r7 I1: MGG away, the automatic start was refused and a retry
    scheduled; a refused operator command, the takeover tick, MGG back. The
    surviving retry must not start exploration (it carries its own epoch)."""
    from types import SimpleNamespace as NS

    from adapters.drone_blocked import BLOCKED_HOLD_S
    from adapters.test.test_exploration import path

    clock, bridge, explorer = holding_rig(drone_module, sim_module, monkeypatch)
    explorer.start_client.service_is_ready.return_value = False  # MGG away
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()  # the automatic start, refused: a retry pending
    assert not explorer.active and bridge._start_retry is not None
    reader = getattr(bridge, "_mapping_authority", None)
    if command == "stale return home":
        bridge._mapping_authority = NS(current=lambda: None)
    operator(bridge, REFUSED_OR_STOP[command])
    bridge._mapping_authority = reader
    clock[0] += 0.2
    bridge._flight_tick()  # the takeover tick
    explorer.start_client.service_is_ready.return_value = True  # MGG back
    starts = explorer.start_client.call_async.call_count
    for _ in range(int(3 * BLOCKED_HOLD_S / 0.2)):
        clock[0] += 0.2
        bridge._flight_tick()
    explorer.on_path(path(stamp=3))
    assert explorer.start_client.call_async.call_count == starts
    assert not explorer.active
    bridge._send_ego_goal.assert_not_called()


@pytest.mark.parametrize("then", ["stale explore on", "stale explore here"])
def test_a_stop_then_a_refused_explore_leaves_the_drone_hovering(
    drone_module, sim_module, monkeypatch, then
):
    """Review r7: a completed Stop, then an Explore request refused (stale
    map stamps): the Explore exception keeps nothing, starts nothing."""
    from types import SimpleNamespace as NS

    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock, bridge, explorer = holding_rig(drone_module, sim_module, monkeypatch)
    clock[0] += BLOCKED_HOLD_S
    bridge._flight_tick()  # the automatic start
    assert explorer.active
    operator(bridge, {"type": "stop"})
    reader = getattr(bridge, "_mapping_authority", None)
    bridge._mapping_authority = NS(current=lambda: None)  # stale stamps
    msg = (
        {"type": "explore", "enabled": True}
        if then == "stale explore on"
        else {"type": "flight_command", "action": "explore_region", "goal": HERE}
    )
    operator(bridge, msg)
    bridge._mapping_authority = reader
    starts = explorer.start_client.call_async.call_count
    for _ in range(int(3 * BLOCKED_HOLD_S / 0.2)):
        clock[0] += 0.2
        bridge._flight_tick()
    assert not explorer.active
    assert explorer.start_client.call_async.call_count == starts
    assert bridge._start_retry is None and bridge._blocked_restart is None


def test_the_automatic_start_fence_drops_an_overtaken_restart(
    drone_module, sim_module, monkeypatch
):
    clock, bridge, explorer = holding_rig(drone_module, sim_module, monkeypatch)
    starts = explorer.start_client.call_async.call_count
    bridge._blocked_restart = (clock[0] + 20.0, explorer.end_state().ended, 0)
    bridge._start_retry = (clock[0], 0.5, 0)  # automatic, epoch 0
    bridge.note_operator_command("stop")
    bridge._pump_start(clock[0])
    assert explorer.start_client.call_async.call_count == starts
    assert bridge._blocked_restart is None and bridge._start_retry is None


OPERATOR_COMMANDS = [
    {"type": "stop"},
    {"type": "cancel_goal"},
    {"type": "drive", "linear": 0.5, "angular": 0.0},
    {"type": "drive", "linear": 0.0, "angular": 0.0},
    {"type": "explore", "enabled": True},
    {"type": "explore", "enabled": False},
    {"type": "plan_objective", "objective": "navigate", "goal": {"x": 1, "y": 0}},
    {"type": "plan_objective", "objective": "return_home"},
    {"type": "flight_command", "action": "land"},
    {"type": "flight_command", "action": "takeoff"},
    {"type": "flight_command", "action": "explore_region", "goal": {"x": 1, "y": 0}},
    {"type": "flight_command", "action": "resume_scouting"},
    {"type": "body_command", "action": "stand"},
    {"type": "set_mode", "mode": "manual"},
]


@pytest.mark.parametrize(
    "msg", OPERATOR_COMMANDS, ids=lambda m: "-".join(str(v) for v in m.values())[:40]
)
def test_every_operator_command_takes_the_drone_over(drone_module, sim_module, msg):
    """Review r4 I1 ruling: an explicit operator-takeover epoch, bumped by
    every operator command before anything else happens (even one refused
    later on), never by the adapter's own actions."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.exploration = None
    before = bridge.operator_epoch
    try:
        operator(bridge, msg)
    except Exception:
        pass  # what the command does after is not under test
    assert bridge.operator_epoch > before


def test_the_operator_commands_are_an_explicit_list():
    from adapters.session import OPERATOR_COMMAND_TYPES

    assert OPERATOR_COMMAND_TYPES == frozenset(m["type"] for m in OPERATOR_COMMANDS)


def test_the_adapters_own_actions_never_take_the_drone_over(
    drone_module, sim_module, monkeypatch
):
    clock, bridge, explorer, empty_path = restarted_rig(
        drone_module, sim_module, monkeypatch
    )
    before = bridge.operator_epoch
    empty_path(stamp_s=2)  # exploration's own stop: cancel and hold
    bridge._cancel_nav()
    bridge._hold_here()
    for _ in range(3):
        clock[0] += 0.2
        bridge._flight_tick()
    assert bridge.operator_epoch == before


def test_a_drone_over_valid_ground_lands_on_it_vertically(drone_module, sim_module):
    """Review r2 I2: the below-margin is for sites reached by a level
    approach. The site under the drone needs only its ground below the
    drone's underside (here 0.2 m under it)."""
    bridge = make_bridge(drone_module, sim_module)
    see(bridge, hangar_corner())
    z = bridge.flight_config.base_height_m + 0.2
    assert bridge._home_landing_site(approach_from=(0.0, 0.0, z)).safe
    # A site 0.8 m off needs the level approach: 0.2 m is not enough.
    bridge._pad = (0.8, 0.0, 0.125)
    site = bridge._home_landing_site(approach_from=(0.0, 0.0, z))
    assert not site.safe or math.hypot(site.x, site.y) <= 0.2


def test_an_operator_landing_beyond_a_wall_turning_critical_descends_in_place(
    drone_module, sim_module
):
    """Review r2 I3: the qualified pad site lies past a wall (outside its
    take-off radius) that the level approach crosses. Operator Land checks
    that approach; unchecked, the critical crossing descends in place."""
    bridge = make_bridge(drone_module, sim_module)
    bridge._pad = (2.8, 0.0, 0.125)
    xs, ys = np.meshgrid(np.arange(2.4, 5.0, 0.05), np.arange(-2.0, 2.0, 0.05))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    ys, zs = np.meshgrid(np.arange(-2.0, 2.0, 0.05), np.arange(0.0, 2.5, 0.05))
    wall = np.column_stack([np.full(ys.size, 0.6), ys.ravel(), zs.ravel()])
    see(bridge, np.vstack([floor, wall]), sensor=(3.0, 0.0, 2.5))
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    assert bridge.flight_command("land") is None
    sup = bridge.supervisor
    assert sup.state == LANDING and sup._recharge_authorized
    assert not sup._approach_checked
    sup.battery.charge = 0.02
    bridge.map_pose = lambda: {"x": 0.3, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._flight_tick()
    assert sup.state == drone_module.EMERGENCY_LANDING
    assert sup._landing_site[:2] == (0.3, 0.0)
    assert not sup._recharge_authorized


def test_an_off_site_exactly_the_margin_under_the_drone_is_accepted(
    drone_module, sim_module
):
    """Review r3 I2: 'at least 0.3 m' under the underside, inclusive."""
    from adapters.drone_config import LANDING_SITE_BELOW_M

    bridge = make_bridge(drone_module, sim_module)
    base = bridge.flight_config.base_height_m
    site = LandingCheck(True, 0.4, 0.0, 0.0)
    z = base + LANDING_SITE_BELOW_M
    assert bridge._under_the_drone(site, 0.0, 0.0, z) is None
    assert bridge._under_the_drone(site, 0.0, 0.0, z - 0.01) is not None
    # Under the drone: its ground strictly below the underside, as before.
    under = LandingCheck(True, 0.0, 0.0, 0.0)
    assert bridge._under_the_drone(under, 0.0, 0.0, base) is not None
    assert bridge._under_the_drone(under, 0.0, 0.0, base + 0.01) is None


def test_a_return_at_the_lowest_take_off_arriving_short_lands_qualified_off_site(
    drone_module, sim_module
):
    """Review r3 I2: at the minimum take-off height, arrived 0.5 m under it
    (EGO's arrival tolerance), a wall rules out the pad but not a flat site
    0.4 m off it: the return lands there, qualified. (The wall is at 1.1 m,
    not the review's 0.7 m: at 0.9 m the take-off radius is 1.455 m.)"""
    from dataclasses import replace

    from adapters.drone_config import EGO_ARRIVAL_M, MIN_TAKEOFF_HEIGHT_M

    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    config = replace(
        bridge.flight_config,
        height_band_m=(0.5, 2.5),
        takeoff_height_m=MIN_TAKEOFF_HEIGHT_M,
    )
    bridge.flight_config = bridge.supervisor.config = config
    xs, ys = np.meshgrid(np.arange(-2.0, 1.05, 0.05), np.arange(-2.0, 2.0, 0.05))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    ys, zs = np.meshgrid(np.arange(-2.0, 2.0, 0.05), np.arange(0.0, 2.5, 0.05))
    wall = np.column_stack([np.full(ys.size, 1.1), ys.ravel(), zs.ravel()])
    see(bridge, np.vstack([floor, wall]), sensor=(-1.0, 0.0, 2.5))
    z = config.base_height_m + MIN_TAKEOFF_HEIGHT_M - EGO_ARRIVAL_M
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": z, "yaw": 0.0}
    bridge._route_objective = "return_home"
    bridge._finish_route("succeeded", bridge._goal_generation)
    sup = bridge.supervisor
    assert sup.state == LANDING, [a.message for a in sup.alerts()]
    assert sup._landing_site[:2] == pytest.approx((-0.4, 0.0))
    assert sup._recharge_authorized and sup._approach_checked


def test_a_failed_flight_route_during_exploration_drives_nothing(
    drone_module, sim_module
):
    """A failed route while exploring drives nothing, and hands the failure
    to exploration."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.exploration = MagicMock(active=True)
    bridge.follow_path(plan())
    bridge._goal_handle._planning_since = time.monotonic() - 10.0
    bridge._ego_state = "GEN_NEW_TRAJ"
    bridge._ego_tick()
    assert bridge.nav_status == "failed"
    bridge.pub_cmd.publish.assert_not_called()
    bridge.exploration.controller_finished.assert_called_once_with()


def test_a_drones_route_failures_replan_as_physical_not_controller_or_tilt(
    drone_module,
):
    """Every reason a drone route fails with (or is refused with) is read by
    exploration as MGG's route being at fault, or is terminal: none is the
    ground controller's patience class, whose latch and escape rules are
    Nav2's, and none mentions tilt, which would record a terrain trip."""
    from adapters.ego_route import (
        NO_PROGRESS_REASON,
        NOT_TAKEN_REASON,
        TRAJECTORY_FAILED_REASON,
    )
    from adapters.exploration import is_physical_no_progress_failure
    from adapters.navigation_result import is_recoverable_controller_failure

    replanned = [
        TRAJECTORY_FAILED_REASON.format(seconds=3),
        NOT_TAKEN_REASON.format(seconds=3),
        NO_PROGRESS_REASON.format(best=2.0, seconds=20),
        drone_module.SETPOINT_WAITING_REASON.format(seconds=5),
        drone_module.RETREAT_COMPLETE_REASON,
        drone_module.RETREAT_CLIMBED_REASON.format(
            why="left the recorded corridor", climb=0.5
        ),
        drone_module.RETREAT_HOVERING_REASON.format(
            why="persistent contact", then=" and it did not climb"
        ),
        drone_module.RETREAT_ESCAPED_REASON.format(
            why="no recent continuous collision-free corridor", moved=0.8
        ),
        drone_module.RETREAT_HOVERING_REASON.format(
            why="retreat deadline", then=" and the climb stopped (no retreat progress)"
        ),
    ]
    terminal = [LANDED_REASON]
    for reason in replanned:
        assert is_physical_no_progress_failure(reason), reason
    for reason in terminal:
        assert not is_physical_no_progress_failure(reason), reason
    for reason in [*replanned, *terminal]:
        assert not is_recoverable_controller_failure(reason), reason
        assert "tilt" not in reason.lower(), reason


def test_link_loss_keeps_scouting_and_flying_its_route(drone_module, sim_module):
    from adapters.session import _stop_teleop_on_disconnect

    bridge = make_bridge(drone_module, sim_module)
    bridge.exploration = MagicMock()
    bridge.follow_path(plan())
    assert bridge.nav_status == "active"
    # The link goes stale, then the server connection drops: as for a ground
    # robot, only teleop stops, and there is none.
    bridge._last_link_at = time.monotonic() - 3600.0
    bridge.link_watchdog()
    _stop_teleop_on_disconnect(bridge)
    assert bridge.nav_status == "active" and bridge.supervisor.state == FLYING
    assert isinstance(bridge._goal_handle, EgoRoute)
    bridge.exploration.stop.assert_not_called()
    bridge._publish_ego_cancel.assert_not_called()
    bridge._publish_setpoint.assert_not_called()
    # EGO keeps flying the route to its next goal out of contact.
    bridge._ego_state = "EXEC_TRAJ"
    bridge.map_pose = lambda: {"x": 4.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    bridge._send_ego_goal.assert_called_with((9.0, 2.0, 1.3))
    assert all(call.args != (False,) for call in bridge._publish_arm.call_args_list)


def test_link_loss_while_returning_keeps_flying_home_and_lands(
    drone_module, sim_module, monkeypatch
):
    from types import SimpleNamespace

    clock = [time.monotonic()]
    monkeypatch.setattr(
        drone_module, "time", SimpleNamespace(monotonic=lambda: clock[0])
    )
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    xs, ys = np.meshgrid(np.arange(-3.0, 3.0, 0.1), np.arange(-3.0, 3.0, 0.1))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    bridge.ground.add_points(floor, (0.0, 0.0, 1.3))
    bridge._objectives[0] = "return_home"
    home = PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(0.0, 0.0, 1.3, 0.0, 0.0, 0.0, 1.0),
        ),
    )
    bridge.follow_path(home, expected_generation=0)
    assert bridge.nav_status == "active"
    # The link goes: neither the watchdog, the deadman nor the dropped
    # connection touches the flight home.
    bridge._last_link_at = time.monotonic() - 3600.0
    bridge.link_watchdog()
    bridge.drive_watchdog()
    bridge.stop_teleop()  # The server connection drops.
    assert bridge.nav_status == "active" and bridge.supervisor.state == RETURNING
    bridge._publish_ego_cancel.assert_not_called()
    # It reaches the pad and lands on its own.
    bridge._ego_state = "EXEC_TRAJ"
    bridge.map_pose = lambda: {"x": 0.1, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    assert bridge.supervisor.state == LANDING
    bridge.link_watchdog()
    bridge.stop_teleop()
    bridge.map_pose = lambda: {"x": 0.1, "y": 0.0, "z": 0.125, "yaw": 0.0}
    for _ in range(40):
        clock[0] += 0.5
        # Touchdown needs fresh odometry (Task 15 carry item 6).
        bridge._on_odom(odometry(0.1, 0.0, 0.125))
        bridge._flight_tick()
    assert bridge.supervisor.state == LANDED
    bridge._publish_arm.assert_called_with(False)


def test_link_loss_during_teleop_hovers(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    # The server connection drops during teleop, with a drive still latched.
    bridge.drive(0.5, 0.0, 0.3)
    bridge.note_drive_command(0.5, 0.0, 0.3)
    assert bridge.mode == "teleop"
    bridge.stop_teleop()
    assert bridge.mode == "idle" and not bridge.teleop.active
    assert bridge._pending_drive is None
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    bridge._teleop_tick()
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    # The link watchdog does the same when the link goes stale.
    bridge.drive(0.5, 0.0, 0.3)
    assert bridge.mode == "teleop"
    bridge._last_link_at = time.monotonic() - 3600.0
    bridge.link_watchdog()
    assert bridge.mode == "idle" and not bridge.teleop.active
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    assert bridge.supervisor.state == FLYING
    assert all(call.args != (False,) for call in bridge._publish_arm.call_args_list)


def test_a_low_battery_goes_home_even_with_the_link_lost(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge._fly_home = MagicMock()
    bridge._last_link_at = time.monotonic() - 3600.0
    bridge.stop_teleop()  # The server connection drops.
    bridge.link_watchdog()
    bridge.supervisor.battery.charge = 0.2
    bridge.map_pose = lambda: {"x": 300.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._flight_tick()
    assert bridge.supervisor.state == RETURNING
    for _ in range(100):
        if bridge._fly_home.called:
            break
        time.sleep(0.01)
    # With the ownership token taken when the return was scheduled (F2).
    bridge._fly_home.assert_called_once_with(bridge._goal_generation)


def test_move_up_climbs_within_limits_and_release_hovers(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.drive(0.0, 0.0, 5.0)
    assert bridge.mode == "teleop" and bridge.teleop.active
    assert bridge._teleop_command.climb_mps == bridge.flight_config.climb_mps
    bridge._teleop_tick()
    hold = bridge._publish_setpoint.call_args.args[0]
    assert (hold.x, hold.y) == (1.0, 2.0) and hold.z >= 1.3
    bridge._publish_source.assert_called_with("adapter")
    bridge.drive(0.0, 0.0)
    assert bridge.mode == "idle" and not bridge.teleop.active
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))


def test_the_deadman_hovers_a_drone_whose_teleop_input_stopped(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.drive(0.5, 0.0, -0.3)
    bridge._last_drive_at = time.monotonic() - 10.0
    bridge.drive_watchdog()
    assert bridge.mode == "idle" and not bridge.teleop.active
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))


def test_a_latched_drive_keeps_its_vertical_speed(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.note_drive_command(0.0, 0.0, 0.4)
    bridge.apply_pending_drive()
    assert bridge._teleop_command.climb_mps == pytest.approx(0.4)


def test_teleop_is_ignored_unless_flying(drone_module, sim_module):
    for state in (LANDED, RETURNING):
        bridge = make_bridge(drone_module, sim_module, state=state)
        bridge.drive(0.5, 0.0, 0.5)
        assert bridge.mode != "teleop" and not bridge.teleop.active
        bridge._publish_setpoint.assert_not_called()


def test_stop_hovers_in_place(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.stop()
    assert bridge.mode == "estop" and bridge.supervisor.state == FLYING
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    assert all(call.args != (False,) for call in bridge._publish_arm.call_args_list)


def test_a_stop_on_the_pad_logs_the_cancelled_relaunch(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge.supervisor.config = DroneConfig(battery=BatteryConfig(auto_relaunch=True))
    bridge.battery_model.start_recharge(time.monotonic())
    bridge.stop()
    bridge.node.get_logger().info.assert_any_call(
        "[robot_4] automatic relaunch cancelled by operator stop"
    )
    assert bridge.supervisor.state == LANDED
    bridge._publish_arm.assert_not_called()


def test_an_airborne_stop_hovers_and_logs_the_cancelled_relaunch(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.supervisor.config = DroneConfig(battery=BatteryConfig(auto_relaunch=True))
    bridge.stop()
    assert bridge.supervisor.state == FLYING
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    bridge.node.get_logger().info.assert_any_call(
        "[robot_4] automatic relaunch cancelled by operator stop"
    )
    assert bridge.state()["flight"]["auto_relaunch"] is False


def test_takeoff_command_arms_when_the_space_above_is_clear(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 0.125, "yaw": 0.0}
    bridge._latest_points = np.zeros((0, 3))
    assert bridge.flight_command("takeoff") is None
    bridge._publish_arm.assert_called_with(True)
    ceiling = np.array([[0.5, 0.0, 1.0]])
    bridge2 = make_bridge(drone_module, sim_module, state=LANDED)
    bridge2.map_pose = bridge.map_pose
    bridge2._latest_points = ceiling
    assert "not clear" in bridge2.flight_command("takeoff")
    state2 = bridge2.state()
    assert state2["flight"]["takeoff_ready"] is False
    assert "not clear" in state2["flight"]["takeoff_reason"]


@pytest.mark.parametrize("caller", ["command", "telemetry"])
@pytest.mark.parametrize(
    "points, clear",
    [
        ([(0.0, 1.9, z) for z in np.linspace(0.3, 1.7, 30)], True),
        ([(0.0, 1.70, z) for z in np.linspace(0.3, 1.7, 30)], False),
        # The lidar is 0.045 m above ground: a 1.7 m ceiling first appears
        # at radius 1.655 m with its +/-45 degree sweep, not overhead.
        ([(r, 0.0, 1.7) for r in np.linspace(1.655, 3.0, 30)], False),
        ([(0.1, 0.1, 0.8)], False),
        (None, False),
    ],
    ids=["outside-wall", "inside-wall", "ceiling", "footprint", "no-scan"],
)
def test_takeoff_clearance_geometry_for_command_and_telemetry(
    drone_module, sim_module, caller, points, clear
):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    spec = drone_module.robot_spec("drone")
    bridge.lidar_z = spec.lidar_z
    bridge.flight_config = DroneConfig.from_session(
        {}, spec.flight, spec.footprint_radius, spec.base_height
    )
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 0.125, "yaw": 0.0}
    bridge._last_landed_clear = None
    bridge._latest_points = None if points is None else np.array(points)
    if caller == "command":
        reason = bridge.flight_command("takeoff")
        assert (reason is None) is clear
        if not clear:
            assert "not clear" in reason
    else:
        flight = bridge.state()["flight"]
        assert flight["takeoff_ready"] is clear
        if not clear:
            assert "not clear" in flight["takeoff_reason"]


@pytest.mark.parametrize(
    "takeoff, base_height, lidar_z, radius",
    [(1.2, 0.125, -0.080, 1.755), (1.6, 0.2, 0.1, 1.9)],
)
def test_takeoff_radius_tracks_config_and_sensor_mount(
    drone_module, sim_module, takeoff, base_height, lidar_z, radius
):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge.flight_config = DroneConfig(
        takeoff_height_m=takeoff, base_height_m=base_height
    )
    bridge.lidar_z = lidar_z
    bridge.map_pose = lambda: {"x": 2.0, "y": 3.0, "z": base_height, "yaw": 0.0}
    for distance, clear in [(radius - 0.001, False), (radius + 0.001, True)]:
        bridge._latest_points = np.array([[2.0 + distance, 3.0, 1.0]])
        assert (
            bridge._space_above_clear(bridge._flight_inputs(time.monotonic())) is clear
        )


def test_land_on_unobserved_ground_is_refused(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    reason = bridge.flight_command("land")
    assert "no safe observed ground" in reason
    assert bridge.supervisor.state == FLYING


def test_operator_return_home_sets_returning(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.objective_claimed("return_home", 3)
    assert bridge.supervisor.state == RETURNING
    assert bridge._return_generation == 3 and bridge._objectives[3] == "return_home"


@pytest.mark.parametrize("execute_after_takeoff", [False, True])
def test_refused_return_home_never_flies_after_takeoff(
    drone_module, sim_module, monkeypatch, execute_after_takeoff
):
    """A refusal retires the claim, even if MGG is BLOCKED until take-off
    finishes or the session's executor does not run until then."""
    from types import SimpleNamespace

    import adapters.objective_planning as objective_planning
    from adapters.flight_state import TAKING_OFF
    from adapters.test.test_objective_planning import (
        Response,
        authority_with_home,
        pose,
        response_for,
        rig,
    )

    clock = fake_clock(
        monkeypatch, drone_module, objective_planning, start=time.monotonic()
    )
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge._next_home_probe = math.inf
    pose_at(bridge, 1.0, 2.0, 0.125)
    reason, actions = bridge.supervisor.takeoff(bridge._flight_inputs(clock[0]), True)
    assert reason is None
    bridge._apply(actions)
    bridge._armed = True
    assert bridge.supervisor.state == TAKING_OFF

    def respond(request):
        if bridge.supervisor.state == TAKING_OFF:
            return response_for(request, status=Response.BLOCKED, reason="map settling")
        return response_for(
            request,
            [
                pose(1.0, 2.0, 1.325),
                pose(request.goal.position.x, request.goal.position.y, 1.325),
            ],
        )

    _rig_bridge, _rig_planner, client = rig(monkeypatch, respond)
    current = authority_with_home()
    current["navigation_frame"] = bridge.navigation_frame
    bridge._mapping_authority = SimpleNamespace(current=lambda: current)
    bridge.node.create_client.return_value = client
    bridge.node.get_clock().now().to_msg.return_value = SimpleNamespace(
        sec=12, nanosec=0
    )
    planner = objective_planning.MggObjectivePlanning(bridge, {})
    bridge.objective_planner = planner

    def complete_takeoff(_delay=0.0):
        pose_at(bridge, 1.0, 2.0, 1.325)
        bridge._flight_tick()
        clock[0] += bridge.flight_config.takeoff_hold_s + 0.1
        bridge._flight_tick()
        assert bridge.supervisor.state == FLYING

    monkeypatch.setattr(objective_planning.time, "sleep", complete_takeoff)
    # The map is blocked now. Before the fix, execution retries this same
    # answer and submits a route once the take-off completes during its wait.
    assert planner.probe_home_route()[0] == "blocked"
    with bridge._goal_lock:  # The session claims and notifies under this lock.
        claim = planner.claim_objective("return_home")
        epoch = planner._recovery_epoch
        bridge.objective_claimed("return_home", claim.generation)
    assert bridge.nav_status == "failed"
    if execute_after_takeoff:
        complete_takeoff()
    accepted = planner.execute_claimed(claim)
    if bridge.supervisor.state == TAKING_OFF:
        complete_takeoff()
    for _ in range(3):
        planner.tick()
        bridge._flight_tick()

    bridge._send_ego_goal.assert_not_called()
    assert bridge._goal_handle is None
    assert not accepted
    assert bridge.supervisor.state == FLYING
    assert bridge.nav_status == "failed"
    state = planner.decorate_state({"nav_status": bridge.nav_status})
    assert state["nav_failure_reason"] == "the drone is taking off"
    assert planner._recovery_epoch > epoch
    assert not planner.execute_claimed(claim)


def returning_drone_with_objective_planner(drone_module, sim_module, monkeypatch):
    import asyncio
    from types import SimpleNamespace

    from adapters.objective_planning import MggObjectivePlanning
    from adapters.session import dispatch_command
    from adapters.test.test_objective_planning import (
        authority_with_home,
        pose,
        response_for,
        rig,
    )

    clock = fake_clock(monkeypatch, drone_module, start=time.monotonic())
    bridge = make_bridge(drone_module, sim_module)
    bridge._next_home_probe = math.inf
    # Flying on the floor it took off from: navigate goals have a ground.
    bridge._level_ground = 0.0
    xs, ys = np.meshgrid(np.arange(-3.0, 3.0, 0.1), np.arange(-3.0, 3.0, 0.1))
    bridge.ground.add_points(
        np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)]), (0.0, 0.0, 1.3)
    )

    def respond(request):
        return response_for(
            request,
            [
                pose(1.0, 2.0, 1.3),
                pose(
                    request.goal.position.x,
                    request.goal.position.y,
                    request.goal.position.z,
                ),
            ],
        )

    _rig_bridge, _rig_planner, client = rig(monkeypatch, respond)
    current = authority_with_home()
    current.update(
        navigation_frame=bridge.navigation_frame, robot_map_epoch=0, run_id="run-1"
    )
    current["home"]["T_navigation_home"][0][3] = 0.0
    current["home"]["T_navigation_home"][1][3] = 0.0
    bridge._mapping_authority = SimpleNamespace(current=lambda: current)
    bridge.node.create_client.return_value = client
    bridge.node.get_clock().now().to_msg.return_value = SimpleNamespace(
        sec=12, nanosec=0
    )
    bridge.objective_planner = MggObjectivePlanning(bridge, {})

    async def dispatch(objective):
        await dispatch_command(
            bridge,
            {
                "type": (
                    objective
                    if objective in ("explore", "cancel_goal")
                    else "plan_objective"
                ),
                "objective": objective,
                "enabled": True,
                "goal": {"x": 9.0, "y": 2.0, "z": 1.3},
                "mission_id": current["mission_id"],
                "robot_map_epoch": 0,
                "map_run_id": "run-1",
            },
            asyncio.get_running_loop(),
        )

    asyncio.run(dispatch("return_home"))
    assert bridge.supervisor.state == RETURNING and bridge.nav_status == "active"
    return bridge, clock, client, dispatch


def flying_drone_with_objective_planner(
    drone_module, sim_module, monkeypatch, respond=None
):
    """A flying drone over a floor at z=0 with the real MGG objective
    planning and session dispatch; only MGG's service and ROS are faked.
    Returns the bridge, MGG's requests, the mutable authority and a
    `navigate(goal)` that dispatches an operator navigate goal."""
    import asyncio
    from types import SimpleNamespace

    from adapters.objective_planning import MggObjectivePlanning
    from adapters.session import dispatch_command
    from adapters.test.test_objective_planning import (
        authority_with_home,
        pose,
        response_for,
        rig,
    )

    fake_clock(monkeypatch, drone_module, start=time.monotonic())
    bridge = make_bridge(drone_module, sim_module)
    bridge._next_home_probe = math.inf
    bridge.base_height = 0.125
    bridge._level_ground = 0.0
    pose_at(bridge, 0.0, 0.0, 1.3)
    bridge.ground.add_points(plane(0.0, -3.0, 6.0, -3.0, 3.0), (0.0, 0.0, 1.3))
    requests = []

    def mgg(request):
        requests.append(request)
        if respond is not None:
            answer = respond(request, len(requests))
            if answer is not None:
                return answer
        goal = request.goal.position
        return response_for(
            request, [pose(0.0, 0.0, 1.3), pose(goal.x, goal.y, goal.z)]
        )

    _rig_bridge, _rig_planner, client = rig(monkeypatch, mgg)
    current = authority_with_home()
    current.update(
        navigation_frame=bridge.navigation_frame, robot_map_epoch=0, run_id="run-1"
    )
    bridge._mapping_authority = SimpleNamespace(current=lambda: current)
    bridge.node.create_client.return_value = client
    bridge.node.get_clock().now().to_msg.return_value = SimpleNamespace(
        sec=12, nanosec=0
    )
    bridge.objective_planner = MggObjectivePlanning(bridge, {})
    bridge.objective_planner.authority_replan_backoff_s = 0.0

    def navigate(goal):
        async def run():
            await dispatch_command(
                bridge,
                {
                    "type": "plan_objective",
                    "objective": "navigate",
                    "goal": goal,
                    "mission_id": current["mission_id"],
                    "robot_map_epoch": 0,
                    "map_run_id": "run-1",
                },
                asyncio.get_running_loop(),
            )

        asyncio.run(run())

    return bridge, requests, current, navigate


def ceiling_over(bridge, x, y, z):
    """Lidar returns of a ceiling slab around (x, y) at height z."""
    bridge.obstacles.add_points(
        plane(z, x - 0.6, x + 0.6, y - 0.6, y + 0.6), (x, y, 1.3)
    )


@pytest.mark.parametrize(
    "requested_z,ceiling_z,expected_z",
    [
        (1.0, None, 1.075),  # a floor click + 1 m: raised into the band
        (1.5, None, 1.5),  # inside the band: kept
        (2.0, 1.65, 1.325),  # a low ceiling: kept below it, with margins
    ],
)
def test_a_drone_navigate_endpoint_is_flown_at_a_safe_height(
    drone_module, sim_module, monkeypatch, requested_z, ceiling_z, expected_z
):
    bridge, requests, _current, navigate = flying_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    if ceiling_z is not None:
        ceiling_over(bridge, 2.0, 0.0, ceiling_z)
    navigate({"x": 2.0, "y": 0.0, "z": requested_z, "yaw": 0.0})
    assert len(requests) == 1
    goal = requests[0].goal.position
    # The endpoint's xy is kept; only its height is qualified.
    assert (goal.x, goal.y) == pytest.approx((2.0, 0.0))
    assert goal.z == pytest.approx(expected_z)
    assert bridge.nav_status == "active"
    assert bridge.goal["z"] == pytest.approx(expected_z)


@pytest.mark.parametrize("cause", ["low_ceiling", "no_ground"])
def test_a_drone_navigate_endpoint_without_a_safe_height_is_refused_before_claim(
    drone_module, sim_module, monkeypatch, cause
):
    """Refused through the objective-refusal path: nothing is claimed, the
    route being flown is kept, and the operator reads why."""
    bridge, requests, _current, navigate = flying_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    navigate({"x": 2.0, "y": 0.0, "z": 1.5, "yaw": 0.0})
    generation, route = bridge._goal_generation, bridge._goal_handle
    assert bridge.nav_status == "active" and route is not None
    if cause == "low_ceiling":
        ceiling_over(bridge, 4.0, 0.0, 1.25)
        goal = {"x": 4.0, "y": 0.0, "z": 1.5, "yaw": 0.0}
    else:
        # Beyond the observed floor, and no level known: no ground there.
        bridge._level_ground = None
        goal = {"x": 20.0, "y": 0.0, "yaw": 0.0}
    navigate(goal)
    assert len(requests) == 1, "a refused goal must not reach MGG"
    assert bridge._goal_generation == generation and bridge._goal_handle is route
    assert bridge.nav_status == "active"
    reason = (
        "no safe height at the goal"
        if cause == "low_ceiling"
        else "no mapped ground or free space at that point yet; "
        "explore closer or pick a mapped point"
    )
    assert any(
        f"Objective refused: {reason}" in call.args[0]
        for call in bridge.node.get_logger().warning.call_args_list
    )
    assert {
        "code": "objective_refused",
        "level": "warn",
        "message": reason,
    } in bridge.state()["flight"]["alerts"]


def test_a_drone_navigate_endpoint_is_requalified_after_a_replan(
    drone_module, sim_module, monkeypatch
):
    """The endpoint is re-resolved from the component goal with each fresh
    transform, and qualified again at the xy it resolves to."""

    def respond(request, count):
        if count == 1:
            # A correction moves the navigation frame 2 m against the
            # component: the same component goal now resolves to x=2.
            current["T_component_navigation"][0][3] = 2.0
            from adapters.test.test_objective_planning import (
                Response,
                response_for,
            )

            stale = response_for(request)
            stale.status = Response.STALE_REVISION
            return stale
        return None

    bridge, requests, current, navigate = flying_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch, respond
    )
    ceiling_over(bridge, 2.0, 0.0, 1.65)
    navigate(
        {
            "x": 4.0,
            "y": 0.0,
            "z": 2.0,
            "yaw": 0.0,
            "component_goal": {"x": 4.0, "y": 0.0, "z": 2.0, "yaw": 0.0},
        }
    )
    assert len(requests) == 2
    first, second = (request.goal.position for request in requests)
    assert (first.x, first.z) == pytest.approx((4.0, 2.0))
    assert (second.x, second.z) == pytest.approx((2.0, 1.325))
    assert bridge.nav_status == "active"


def test_a_drone_navigate_endpoint_losing_its_safe_height_fails_the_objective(
    drone_module, sim_module, monkeypatch
):
    """The map changes after the claim: a ceiling seen before the replan
    empties the band, and the objective fails with the reason and alert."""

    def respond(request, count):
        if count == 1:
            ceiling_over(bridge, 2.0, 0.0, 1.25)
            from adapters.test.test_objective_planning import (
                Response,
                response_for,
            )

            stale = response_for(request)
            stale.status = Response.STALE_REVISION
            return stale
        return None

    bridge, requests, _current, navigate = flying_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch, respond
    )
    navigate({"x": 2.0, "y": 0.0, "z": 1.5, "yaw": 0.0})
    assert len(requests) == 1
    assert bridge.nav_status == "failed"
    state = bridge.objective_planner.decorate_state({"nav_status": "failed"})
    assert state["nav_failure_reason"] == "no safe height at the goal"
    assert {
        "code": "objective_refused",
        "level": "warn",
        "message": "no safe height at the goal",
    } in bridge.state()["flight"]["alerts"]


@pytest.mark.parametrize("refusal", ["no_safe_height", "returning"])
def test_a_refused_navigate_goal_leaves_exploration_and_explore_here_running(
    drone_module, sim_module, monkeypatch, refusal
):
    """Review r1 R1: an objective the drone refuses is refused before any
    operator takeover. Scouting under an "Explore here" region, its route,
    its generation and the region task all go on as they were."""
    bridge, requests, _current, navigate = flying_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    planner = bridge.objective_planner
    with_mgg(bridge)
    bridge.objective_planner = planner
    explorer, _status, _empty_path = real_exploration(bridge)
    explorer.bridge = bridge
    bridge.exploration = explorer
    assert bridge.flight_command("explore_region", goal=HERE) is None
    assert explorer.active and region_task(bridge) == "explore_region"
    assert bridge.follow_path(plan()) is not None  # scouting's current route
    generation, route = bridge._goal_generation, bridge._goal_handle
    session, region = explorer.generation, bridge._region
    if refusal == "no_safe_height":
        ceiling_over(bridge, 2.0, 0.0, 1.25)
        reason = "no safe height at the goal"
    else:
        bridge.supervisor._machine.state = RETURNING
        reason = "the drone is returning home"
    navigate({"x": 2.0, "y": 0.0, "z": 1.5, "yaw": 0.0})
    assert requests == [], "a refused goal must not reach MGG"
    assert any(
        f"Objective refused: {reason}" in call.args[0]
        for call in bridge.node.get_logger().warning.call_args_list
    )
    assert bridge._goal_generation == generation and bridge._goal_handle is route
    assert bridge.nav_status == "active"
    assert explorer.active and explorer.generation == session
    assert region_task(bridge) == "explore_region" and bridge._region is region
    bridge._call_region.assert_called_once()  # never cleared
    bridge._call_leave_fleet.assert_called_once_with(True)


def test_a_drone_navigate_goal_outside_its_navigation_frame_fails_closed(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    bridge._level_ground = 0.0
    with pytest.raises(ValueError):
        bridge.flight_navigate_goal(
            {"x": 2.0, "y": 0.0, "z": 1.5, "yaw": 0.0, "frame_id": "map"}
        )


def with_goal_exploration(bridge):
    from adapters.goal_exploration import GoalExploration

    planner = bridge.objective_planner
    with_mgg(bridge)
    bridge.objective_planner = planner
    exploration, _status, _empty_path = real_exploration(bridge)
    exploration.bridge = bridge
    bridge.exploration = exploration
    bridge.goal_exploration = GoalExploration(bridge, planner, exploration, {})
    return bridge.goal_exploration


def land_at_home(bridge, clock):
    bridge._ego_state = "EXEC_TRAJ"
    pose_at(bridge, 0.1, 0.0, 1.325)
    bridge._ego_tick()
    assert bridge.supervisor.state == LANDING
    pose_at(bridge, 0.1, 0.0, 0.125)
    for _ in range(40):
        clock[0] += 0.5
        bridge._on_odom(odometry(0.1, 0.0, 0.125))
        bridge._flight_tick()
    assert bridge.supervisor.state == LANDED
    bridge._publish_arm.assert_called_with(False)


@pytest.mark.parametrize("home_first", [False, True])
def test_ready_goal_probe_racing_battery_return_still_lands_at_home(
    drone_module, sim_module, monkeypatch, home_first
):
    import adapters.goal_exploration as goal_module

    bridge, clock, _client, _dispatch = returning_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    bridge.operator_cancel_goal()
    explorer = with_goal_exploration(bridge)
    requested = {"x": 9.0, "y": 2.0, "z": 1.3}
    assert explorer.begin(requested, requested)
    bridge.follow_path(plan())
    old_route = bridge._goal_handle
    bridge._publish_ego_cancel.reset_mock()
    workers = paused_workers(drone_module, monkeypatch)
    monkeypatch.setattr(goal_module, "threading", drone_module.threading)
    probe_route = bridge.objective_planner.probe_route

    def ready_after_return(goal):
        result = probe_route(goal)
        assert result[0] == "ready"
        bridge.battery_model.charge = 0.2
        bridge._home_route_m = 300.0
        generation = bridge._goal_generation
        bridge._flight_tick()
        assert bridge.supervisor.state == RETURNING
        # StopExploration must not emit CancelRoute or end the flown leg.
        assert bridge._goal_generation == generation
        assert bridge._goal_handle is old_route
        bridge._publish_ego_cancel.assert_not_called()
        assert len(workers) == 1
        if home_first:
            workers.pop(0)()
        return result

    monkeypatch.setattr(bridge.objective_planner, "probe_route", ready_after_return)
    explorer._probe_route(explorer._run, requested)
    while workers:
        workers.pop(0)()
    assert not explorer.active and not bridge.exploration.active
    assert explorer.target.owner is None
    assert bridge._return_generation == bridge._goal_generation
    assert bridge.nav_status == "active"
    assert bridge._route_objective == "return_home"
    assert isinstance(bridge._goal_handle, EgoRoute)
    land_at_home(bridge, clock)


def test_goal_exploration_begin_during_return_is_refused(
    drone_module, sim_module, monkeypatch
):
    bridge, _clock, _client, _dispatch = returning_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    explorer = with_goal_exploration(bridge)
    generation, route = bridge._goal_generation, bridge._goal_handle
    goal = {"x": 9.0, "y": 2.0, "z": 1.3}
    assert not explorer.begin(goal, goal, expected_generation=generation)
    assert bridge._goal_generation == generation and bridge._goal_handle is route
    assert bridge.nav_status == "active" and bridge.supervisor.state == RETURNING
    assert not explorer.active and not bridge.exploration.active
    assert explorer.target.owner is None
    assert {
        "code": "exploration_refused",
        "level": "warn",
        "message": "the drone is returning home",
    } in bridge.state()["flight"]["alerts"]


@pytest.mark.parametrize("command", ["navigate", "explore"])
def test_refused_command_during_return_keeps_flying_home_and_lands(
    drone_module, sim_module, monkeypatch, command
):
    import asyncio

    bridge, clock, client, dispatch = returning_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    generation, route = bridge._goal_generation, bridge._goal_handle
    assert isinstance(route, EgoRoute)
    bridge._publish_ego_cancel.assert_not_called()

    if command == "explore":
        explorer, _status, _empty_path = real_exploration(bridge)
        explorer.bridge = bridge
        bridge.exploration = explorer
        assert not explorer.active
    asyncio.run(dispatch(command))
    assert bridge._goal_generation == generation
    assert bridge._goal_handle is route and bridge.nav_status == "active"
    assert bridge._return_generation == generation
    bridge._publish_ego_cancel.assert_not_called()
    assert client.call_async.call_count == 1, "refused command must not reach MGG"
    if command == "explore":
        assert not explorer.active
        explorer.start_client.call_async.assert_not_called()
    assert any(
        "the drone is returning home" in call.args[0]
        for call in bridge.node.get_logger().warning.call_args_list
    )
    alert_code = "exploration_refused" if command == "explore" else "objective_refused"
    assert {
        "code": alert_code,
        "level": "warn",
        "message": "the drone is returning home",
    } in bridge.state()["flight"]["alerts"]
    bridge._flight_tick()
    assert bridge.supervisor.state == RETURNING and bridge._goal_handle is route

    bridge._ego_state = "EXEC_TRAJ"
    pose_at(bridge, 0.1, 0.0, 1.325)
    bridge._ego_tick()
    assert bridge.supervisor.state == LANDING
    pose_at(bridge, 0.1, 0.0, 0.125)
    for _ in range(40):
        clock[0] += 0.5
        bridge._on_odom(odometry(0.1, 0.0, 0.125))
        bridge._flight_tick()
    assert bridge.supervisor.state == LANDED
    bridge._publish_arm.assert_called_with(False)


def test_return_claim_survives_exploration_post_submission_cleanup(
    drone_module, sim_module, monkeypatch
):
    bridge, clock, _client, _dispatch = returning_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    bridge.operator_cancel_goal()
    exploration, _status, _empty_path = real_exploration(bridge)
    exploration.bridge = bridge
    bridge.exploration = exploration
    exploration.start()
    follow_path = bridge.follow_path
    claims = []

    def returned_from_follow_path(plan, **kwargs):
        accepted = follow_path(plan, **kwargs)
        assert type(accepted) is int
        # The old route is accepted; the operator claims home before
        # exploration notices that StopExploration ended its session.
        with bridge._goal_lock:
            claim = bridge.objective_planner.claim_objective("return_home")
            bridge.objective_claimed("return_home", claim.generation)
            claims.append(claim)
        return accepted

    monkeypatch.setattr(bridge, "follow_path", returned_from_follow_path)
    exploration._execute(plan(), exploration.generation)
    claim = claims[0]
    assert bridge._goal_generation == claim.generation
    assert not exploration.active
    assert bridge.supervisor.state == RETURNING
    monkeypatch.setattr(bridge, "follow_path", follow_path)
    assert bridge.objective_planner.execute_claimed(claim)
    assert bridge._route_objective == "return_home" and bridge.nav_status == "active"
    land_at_home(bridge, clock)


@pytest.mark.parametrize("transition", ["operator_cancel", "touchdown"])
def test_flight_state_changes_clear_command_refusal_alerts(
    drone_module, sim_module, monkeypatch, transition
):
    bridge, clock, _client, _dispatch = returning_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    if transition == "touchdown":
        bridge._ego_state = "EXEC_TRAJ"
        pose_at(bridge, 0.1, 0.0, 1.325)
        bridge._ego_tick()
        assert bridge.supervisor.state == LANDING
    assert bridge.objective_refusal("navigate") is not None
    assert bridge.exploration_refusal() is not None
    codes = {"objective_refused", "exploration_refused"}
    assert codes <= {a["code"] for a in bridge.state()["flight"]["alerts"]}
    bridge._flight_tick()
    assert codes <= {a["code"] for a in bridge.state()["flight"]["alerts"]}
    if transition == "operator_cancel":
        bridge.operator_cancel_goal()
        assert bridge.supervisor.state == FLYING
    else:
        pose_at(bridge, 0.1, 0.0, 0.125)
        for _ in range(40):
            clock[0] += 0.5
            bridge._on_odom(odometry(0.1, 0.0, 0.125))
            bridge._flight_tick()
        assert bridge.supervisor.state == LANDED
    assert not codes & {a["code"] for a in bridge.state()["flight"]["alerts"]}


def test_operator_cancel_return_hovers_and_accepts_a_later_navigate(
    drone_module, sim_module, monkeypatch
):
    import asyncio

    bridge, _clock, _client, dispatch = returning_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    generation = bridge._goal_generation
    asyncio.run(dispatch("cancel_goal"))
    assert bridge.supervisor.state == FLYING
    assert bridge._goal_generation > generation
    assert bridge._goal_handle is None
    assert bridge.nav_status == "cancelled" and bridge.mode == "idle"
    bridge._publish_ego_cancel.assert_called_once()
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    bridge._flight_tick()
    assert bridge.supervisor.state == FLYING and bridge._goal_handle is None
    asyncio.run(dispatch("navigate"))
    assert bridge.supervisor.state == FLYING and bridge.nav_status == "active"
    assert isinstance(bridge._goal_handle, EgoRoute)
    assert bridge.goal["x"] == 9.0


def test_internal_return_claim_preserves_returning_state(
    drone_module, sim_module, monkeypatch
):
    bridge, _clock, _client, _dispatch = returning_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    planner = bridge.objective_planner
    with bridge._goal_lock:
        claim = planner.claim_objective("return_home")
        assert bridge.supervisor.state == RETURNING
        bridge.objective_claimed("return_home", claim.generation)
    assert planner.execute_claimed(claim)
    assert bridge.supervisor.state == RETURNING and bridge.nav_status == "active"
    assert isinstance(bridge._goal_handle, EgoRoute)


@pytest.mark.parametrize(
    "state, reason",
    [
        ("landed", None),
        ("taking_off", None),
        ("flying", None),
        ("returning", "the drone is returning home"),
        ("landing", "the drone is landing"),
        ("emergency_landing", "the drone is landing"),
    ],
)
def test_exploration_refusal_preserves_takeoff_and_landed_behavior(
    drone_module, sim_module, state, reason
):
    bridge = make_bridge(drone_module, sim_module, state=state)
    assert bridge.exploration_refusal() == reason


@pytest.mark.parametrize("kind", ["objective", "exploration"])
def test_a_later_allowed_request_clears_its_flight_refusal_alert(
    drone_module, sim_module, kind
):
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.nav_status = "active"

    def check():
        if kind == "objective":
            return bridge.objective_refusal("navigate")
        return bridge.exploration_refusal()

    assert check() == "the drone is returning home"
    assert any(
        a["code"] == f"{kind}_refused" for a in bridge.state()["flight"]["alerts"]
    )
    assert bridge.nav_status == "active"
    bridge.supervisor._machine.state = FLYING
    assert check() is None
    assert not any(
        a["code"] == f"{kind}_refused" for a in bridge.state()["flight"]["alerts"]
    )
    assert bridge.nav_status == "active"


@pytest.mark.parametrize("configured", [False, True])
def test_return_refusal_without_an_objective_planner_reports_failure(
    drone_module, sim_module, configured
):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    if configured:
        bridge.objective_planner = None
    bridge.objective_claimed("return_home", bridge._goal_generation)
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason == LANDED_REASON


def test_state_carries_flight_telemetry_and_height(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.objective_planner = None
    state = bridge.state()
    assert state["pose"]["z"] == 1.3
    assert state["flight"]["state"] == FLYING
    assert state["battery"] == pytest.approx(1.0)
    assert "flight" in bridge.capabilities()


# ------------------------------------------------ Task 15 carry items


def fake_clock(monkeypatch, *modules, start=1000.0):
    from types import SimpleNamespace

    clock = [start]
    fake = SimpleNamespace(monotonic=lambda: clock[0], sleep=time.sleep)
    for module in modules:
        monkeypatch.setattr(module, "time", fake)
    return clock


def pose_at(bridge, x, y, z, yaw=0.0):
    bridge.map_pose = lambda: {"x": x, "y": y, "z": z, "yaw": yaw}
    bridge._odom_to_base = {"x": x, "y": y, "z": z, "yaw": yaw}


def test_the_first_leg_from_the_drone_is_split_too(drone_module, sim_module):
    """Carry 1: EgoRoute(start=) the drone's odometry, so a goal 10 m below
    the drone is not handed to EGO beyond its rolling map."""
    from adapters.ego_route import EGO_GOAL_STEP_M

    bridge = make_bridge(drone_module, sim_module)
    bridge._objectives[0] = "navigate"
    shaft = PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, -8.7, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(2.0, 2.0, -8.7, 0.0, 0.0, 0.0, 1.0),
        ),
    )
    assert bridge.follow_path(shaft, expected_generation=0) == 0
    first = bridge._send_ego_goal.call_args.args[0]
    assert 1.3 - first[2] <= EGO_GOAL_STEP_M + 1e-9
    heights = [1.3] + [p[2] for p in bridge._goal_handle.waypoints]
    assert all(
        abs(b - a) <= EGO_GOAL_STEP_M + 1e-9 for a, b in zip(heights, heights[1:])
    )


def climb_route():
    return PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(1.0, 2.0, 9.3, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(5.0, 2.0, 9.3, 0.0, 0.0, 0.0, 1.0),
        ),
    )


def test_a_long_climb_is_not_failed_by_the_xy_route_watchdog(
    drone_module, sim_module, monkeypatch
):
    """Carry 2: EGO routes bypass the shared XY watchdog (30 s); a 32 s climb
    making steady 3D progress keeps flying."""
    import adapters.route_progress as route_progress

    clock = fake_clock(monkeypatch, drone_module, route_progress)
    bridge = make_bridge(drone_module, sim_module)
    del bridge._reset_route_watchdog  # the real one
    bridge._objectives[0] = "navigate"
    bridge._ego_state = "EXEC_TRAJ"
    pose_at(bridge, 1.0, 2.0, 1.3)
    bridge.follow_path(climb_route(), expected_generation=0)
    z = 1.3
    for _ in range(34):
        clock[0] += 1.0
        z = min(9.3, z + 0.25)
        pose_at(bridge, 1.0, 2.0, z)
        bridge.route_progress_watchdog()
        bridge._ego_tick()
    assert bridge.nav_status == "active", bridge._nav_failure_reason
    assert isinstance(bridge._goal_handle, EgoRoute)


def test_a_stalled_climb_still_fails_in_3d(drone_module, sim_module, monkeypatch):
    """Carry 2: EgoRoute's 3D progress window (0.5 m / 20 s) replaces it."""
    import adapters.route_progress as route_progress

    clock = fake_clock(monkeypatch, drone_module, route_progress)
    bridge = make_bridge(drone_module, sim_module)
    bridge._objectives[0] = "navigate"
    bridge._ego_state = "EXEC_TRAJ"
    pose_at(bridge, 1.0, 2.0, 1.3)
    bridge.follow_path(climb_route(), expected_generation=0)
    for _ in range(22):
        clock[0] += 1.0
        bridge.route_progress_watchdog()
        bridge._ego_tick()
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith("no progress along the route: ")
    bridge._publish_ego_cancel.assert_called()


def shaft_home():
    return PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(1.0, 2.0, -8.7, 0.0, 0.0, 0.0, 1.0),
        ),
    )


def test_the_home_route_prices_a_shaft_at_descent_speed(drone_module, sim_module):
    """Carry 3: a 10 m descent home costs 25 s at 0.4 m/s, 75 m at cruise."""
    from types import SimpleNamespace

    bridge = make_bridge(drone_module, sim_module)
    bridge.objective_planner = SimpleNamespace(
        probe_home_route=lambda: ("ready", "", shaft_home())
    )
    bridge._probe_home_route(time.monotonic())
    bridge._home_probe.join(timeout=5.0)
    config = bridge.flight_config
    assert bridge._home_route_m == pytest.approx(
        10.0 / config.descent_mps * config.cruise_mps
    )


@pytest.mark.parametrize("ending", ["release", "deadman", "link_loss"])
def test_teleop_ends_holding_where_the_drone_is(
    drone_module, sim_module, monkeypatch, ending
):
    """Carry 4 (Task 14 M-4): the teleop setpoint ran leash_m ahead of a
    drone held by a wall; ending teleop holds the drone's own pose and a new
    drive starts from it."""
    import adapters.runtime as runtime

    clock = fake_clock(monkeypatch, drone_module, runtime)
    bridge = make_bridge(drone_module, sim_module)
    bridge._last_link_at = clock[0]
    bridge.drive(1.0, 0.0)
    for _ in range(4):
        clock[0] += 0.1
        bridge._last_drive_at = clock[0]
        bridge._last_link_at = clock[0]
        bridge._teleop_tick()
    ahead = bridge._publish_setpoint.call_args.args[0]
    assert ahead.x > 1.3
    if ending == "release":
        bridge.drive(0.0, 0.0)
    elif ending == "deadman":
        clock[0] += 1.0
        bridge._last_link_at = clock[0]
        bridge.drive_watchdog()
    else:
        clock[0] += 10.0
        bridge.link_watchdog()
    assert not bridge.teleop.active and bridge._teleop_command is None
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    bridge._publish_setpoint.reset_mock()
    bridge._teleop_tick()
    bridge._publish_setpoint.assert_not_called()
    bridge._last_link_at = clock[0]
    bridge.drive(1.0, 0.0)
    clock[0] += 0.1
    bridge._teleop_tick()
    fresh = bridge._publish_setpoint.call_args.args[0]
    assert fresh.x < 1.2


def test_releasing_one_key_reanchors_that_axis(drone_module, sim_module, monkeypatch):
    """Carry 4: letting go of Forward while still holding Move up stops the
    horizontal push at once; the climb goes on."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.drive(1.0, 0.0, 0.5)
    for _ in range(4):
        clock[0] += 0.1
        bridge._teleop_tick()
    assert bridge._publish_setpoint.call_args.args[0].x > 1.3
    bridge.drive(0.0, 0.0, 0.5)
    clock[0] += 0.1
    bridge._teleop_tick()
    hold = bridge._publish_setpoint.call_args.args[0]
    assert (hold.x, hold.y) == pytest.approx((1.0, 2.0))
    assert hold.z > 1.3


def test_the_deadman_and_link_watchdog_hold_whatever_the_mode_says(
    drone_module, sim_module, monkeypatch
):
    """Carry 4: a `set_mode` from the GUI must not disarm the deadman or the
    link watchdog of a drone whose teleop setpoint is still moving."""
    import adapters.runtime as runtime

    clock = fake_clock(monkeypatch, drone_module, runtime)
    bridge = make_bridge(drone_module, sim_module)
    bridge._last_link_at = clock[0]
    bridge.drive(1.0, 0.0)
    bridge.mode = "idle"  # {"type": "set_mode", "mode": "idle"}
    clock[0] += 1.0
    bridge._last_link_at = clock[0]
    bridge.drive_watchdog()
    assert bridge._teleop_command is None and not bridge.teleop.active
    bridge.drive(1.0, 0.0)
    bridge.mode = "idle"
    clock[0] += 10.0
    bridge.link_watchdog()
    assert bridge._teleop_command is None and not bridge.teleop.active
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))


def test_a_drone_out_of_the_fleet_rejoins_only_when_it_explores_again(
    drone_module, sim_module
):
    """Carry 5 (Task 14 M-5): after leaving the fleet and hovering again
    (an operator stop here), the drone rejoins the auction when it next
    explores (an operator Explore, or the supervisor's automatic resume),
    and never while it is returning."""
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.exploration = MagicMock(active=False, generation=3)
    bridge.leave_fleet()
    assert not bridge.in_fleet
    bridge.exploration.coordinator.release.assert_called_once_with(3)
    bridge.stop()
    assert bridge.supervisor.state == FLYING
    bridge._flight_tick()
    assert not bridge.in_fleet
    bridge.exploration.active = True  # the operator's Explore started it
    bridge._flight_tick()
    assert bridge.in_fleet


def test_leaving_the_fleet_releases_continuous_explorations_lease(
    drone_module, sim_module
):
    """ContinuousExploration (planner: mgg) has no generation: the release
    is at the coordinator's own."""
    from types import SimpleNamespace

    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    coordinator = MagicMock(generation=7)
    bridge.exploration = SimpleNamespace(active=False, coordinator=coordinator)
    bridge.leave_fleet()
    coordinator.release.assert_called_once_with(7)


def test_exploring_while_returning_does_not_rejoin(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.exploration = MagicMock(active=True)
    bridge.leave_fleet()
    bridge._flight_tick()
    assert not bridge.in_fleet and bridge.supervisor.state == RETURNING


def test_take_off_rejoins_the_fleet(drone_module, sim_module):
    from adapters.flight_supervisor import RejoinFleet

    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge._apply([RejoinFleet()])
    assert bridge.in_fleet


def test_climb_rate_is_filtered_fresh_odometry(drone_module, sim_module, monkeypatch):
    """Carry 6: FlightInputs.climb_mps is a low-pass filtered vertical speed
    of fresh odometry, never the 0.0 default."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge._odom_at = None
    assert bridge._flight_inputs(clock[0]).climb_mps is None
    bridge._on_odom(odometry(1.0, 2.0, 1.3, vz=-0.4))
    assert bridge._flight_inputs(clock[0]).climb_mps == pytest.approx(-0.4)
    for _ in range(5):  # 0.5 s of climbing at 1 m/s after descending
        clock[0] += 0.1
        bridge._on_odom(odometry(1.0, 2.0, 1.3, vz=1.0))
    climb = bridge._flight_inputs(clock[0]).climb_mps
    # One time constant: about 63 % of the way from -0.4 to 1.0.
    assert climb == pytest.approx(-0.4 + 1.4 * (1 - math.exp(-1.0)), abs=1e-6)
    # One noisy sample moves it by a tenth of the jump at most.
    clock[0] += 0.02
    bridge._on_odom(odometry(1.0, 2.0, 1.3, vz=-5.0))
    assert abs(bridge._flight_inputs(clock[0]).climb_mps - climb) < 0.25
    # Odometry older than 0.5 s gives no climb rate at all.
    clock[0] += 0.51
    assert bridge._flight_inputs(clock[0]).climb_mps is None


def test_climb_rate_is_the_world_vertical_speed(drone_module, sim_module):
    """The twist is in the body frame; a pitched drone flying forward is not
    climbing."""
    bridge = make_bridge(drone_module, sim_module)
    pitch = math.radians(20.0)  # nose down
    # Level flight at 2 m/s, expressed in the pitched body frame.
    msg = odometry(1.0, 2.0, 1.3, vx=2.0 * math.cos(pitch), vz=2.0 * math.sin(pitch))
    msg.pose.pose.orientation.y = math.sin(pitch / 2.0)
    msg.pose.pose.orientation.w = math.cos(pitch / 2.0)
    bridge._on_odom(msg)
    assert bridge._climb_mps == pytest.approx(0.0, abs=1e-9)
    assert bridge._velocity[0] == pytest.approx(2.0)


def test_stale_odometry_never_lands_the_drone(drone_module, sim_module, monkeypatch):
    """Carry 6: touchdown needs odometry fresher than 0.5 s."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module, state=LANDING)
    xs, ys = np.meshgrid(np.arange(-3.0, 3.0, 0.1), np.arange(-3.0, 3.0, 0.1))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    bridge.ground.add_points(floor, (0.0, 0.0, 1.3))
    bridge.supervisor._landing_site = (0.0, 0.0, 0.0)
    bridge.supervisor._setpoint = (0.0, 0.0, 0.3, 0.0)
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 0.125, "yaw": 0.0}
    bridge._on_odom(odometry(0.0, 0.0, 0.125))
    for _ in range(10):
        clock[0] += 0.6
        bridge._flight_tick()
    assert bridge.supervisor.state == LANDING
    for _ in range(10):
        clock[0] += 0.2
        bridge._on_odom(odometry(0.0, 0.0, 0.125))
        bridge._flight_tick()
    assert bridge.supervisor.state == LANDED


def recorded(bridge):
    calls = []
    bridge._publish_source.side_effect = lambda source: calls.append(source)
    bridge._send_ego_goal.side_effect = lambda target: calls.append("goal")
    return calls


def test_the_source_switches_to_ego_before_ego_hears_the_goal(drone_module, sim_module):
    """Carry 7 (Task 7): the relay gates on trajectories newer than the
    switch, so EGO's answer to a goal sent first could be dropped."""
    bridge = make_bridge(drone_module, sim_module)
    calls = recorded(bridge)
    bridge.follow_path(plan())
    assert calls.index("ego") < calls.index("goal")


def test_a_cancel_stops_ego_and_holds_where_the_drone_is(drone_module, sim_module):
    """Carry 7 (Task 9): cancel is a real stop, not EGO's last trajectory."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    pose_at(bridge, 3.0, 2.0, 1.4, 0.1)
    bridge.cancel_goal()
    bridge._publish_ego_cancel.assert_called_once_with()
    bridge._publish_setpoint.assert_called_with(Hold(3.0, 2.0, 1.4, 0.1))
    bridge._publish_source.assert_called_with("adapter")
    assert bridge._goal_handle is None and bridge.nav_status == "cancelled"


def test_a_route_whose_trajectory_never_reaches_the_drone_fails(
    drone_module, sim_module, monkeypatch
):
    """Carry 7 (Task 7): the relay 'waiting' for EGO's trajectory times out."""
    from types import SimpleNamespace

    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    bridge._on_setpoint_status(SimpleNamespace(data="waiting"))
    bridge._ego_state = "EXEC_TRAJ"
    for _ in range(int(drone_module.SETPOINT_WAITING_TIMEOUT_S / 0.5)):
        clock[0] += 0.5
        bridge._ego_tick()
    assert bridge.nav_status == "active"
    clock[0] += 0.6
    bridge._ego_tick()
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith("trajectory failed: ")
    assert bridge._nav_failure_reason.endswith("; replanning")
    bridge._publish_ego_cancel.assert_called()
    bridge._publish_source.assert_called_with("adapter")


def test_waiting_through_egos_startup_handshake_is_not_a_timeout(
    drone_module, sim_module, monkeypatch
):
    from types import SimpleNamespace

    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    bridge._on_setpoint_status(SimpleNamespace(data="waiting"))
    bridge._ego_state = "SEQUENTIAL_START"
    for _ in range(16):
        clock[0] += 0.5
        bridge._ego_tick()
    assert bridge.nav_status == "active"
    bridge._ego_state = "EXEC_TRAJ"
    bridge._on_setpoint_status(SimpleNamespace(data="ego"))
    for step in range(16):
        clock[0] += 0.5
        pose_at(bridge, 1.0 + 0.1 * step, 2.0, 1.3)
        bridge._ego_tick()
    assert bridge.nav_status == "active"


# ------------------------------------------------ Task 15 fix round 1


@pytest.mark.parametrize("owner", ["navigate", "explore"])
@pytest.mark.parametrize("after", ["timer", "deadman", "disconnect", "link_loss"])
def test_teleop_is_retired_when_a_route_takes_over(
    drone_module, sim_module, monkeypatch, owner, after
):
    """F1: teleop left behind by a navigate claim (cancel_goal, then the
    route) or by an exploration route must not steer the drone back to the
    adapter, and its deadman or link loss must not cancel the route."""
    import adapters.runtime as runtime

    clock = fake_clock(monkeypatch, drone_module, runtime)
    bridge = make_bridge(drone_module, sim_module)
    bridge._last_link_at = clock[0]
    bridge.drive(0.5, 0.0, 0.3)
    bridge.note_drive_command(0.5, 0.0, 0.3)  # a drive still latched
    if owner == "navigate":
        generation = bridge.cancel_goal()
        bridge._objectives[generation] = "navigate"
        assert bridge.follow_path(plan(), expected_generation=generation) == generation
    else:
        assert bridge.follow_path(plan()) == bridge._goal_generation
    assert bridge._teleop_command is None and not bridge.teleop.active
    assert bridge._pending_drive is None
    bridge._publish_source.reset_mock()
    bridge._publish_setpoint.reset_mock()
    if after == "timer":
        clock[0] += 0.1
        bridge._last_link_at = clock[0]
        bridge.apply_pending_drive()
        bridge._teleop_tick()
    elif after == "deadman":
        clock[0] += 1.0
        bridge._last_link_at = clock[0]
        bridge.drive_watchdog()
    elif after == "disconnect":
        bridge.stop_teleop()
    else:
        clock[0] += 10.0
        bridge.link_watchdog()
    assert bridge.nav_status == "active" and isinstance(bridge._goal_handle, EgoRoute)
    bridge._publish_ego_cancel.assert_not_called()
    bridge._publish_setpoint.assert_not_called()
    assert "adapter" not in [c.args[0] for c in bridge._publish_source.call_args_list]


def test_a_refused_landing_hold_outlives_teleop(drone_module, sim_module, monkeypatch):
    """F1: the supervisor's hover after a refused landing owns the setpoint."""
    import adapters.runtime as runtime

    clock = fake_clock(monkeypatch, drone_module, runtime)
    bridge = make_bridge(drone_module, sim_module)
    bridge._last_link_at = clock[0]
    bridge.drive(1.0, 0.0)
    for _ in range(3):
        clock[0] += 0.1
        bridge._last_drive_at = bridge._last_link_at = clock[0]
        bridge._teleop_tick()
    assert "no safe observed ground" in bridge.flight_command("land")
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    assert bridge._teleop_command is None and not bridge.teleop.active
    bridge._publish_setpoint.reset_mock()
    clock[0] += 0.1
    bridge._teleop_tick()
    clock[0] += 1.0
    bridge._last_link_at = clock[0]
    bridge.drive_watchdog()
    bridge.stop_teleop()
    bridge._publish_setpoint.assert_not_called()


def paused_workers(drone_module, monkeypatch):
    """Threads the bridge starts, held until the test runs them."""
    from types import SimpleNamespace

    workers = []

    class Paused:
        def __init__(self, target, args=(), daemon=None):
            workers.append(lambda: target(*args))

        def start(self):
            pass

    monkeypatch.setattr(drone_module, "threading", SimpleNamespace(Thread=Paused))
    return workers


@pytest.mark.parametrize("scheduled_by", ["battery", "retry"])
def test_a_stop_before_the_return_worker_claims_wins(
    drone_module, sim_module, monkeypatch, scheduled_by
):
    """F2: a return scheduled before an operator Stop never claims a route
    home afterwards."""
    from adapters.flight_supervisor import FlyHome

    workers = paused_workers(drone_module, monkeypatch)
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    planner = MagicMock()
    bridge.objective_planner = planner
    with bridge._goal_lock:
        if scheduled_by == "battery":
            bridge._apply([FlyHome()])
        else:
            bridge._objectives[0] = "return_home"
            bridge.follow_path(plan(), expected_generation=0)
            bridge._finish_route("failed", 0, "no progress along the route")
    assert len(workers) == 1
    bridge._send_ego_goal.reset_mock()
    bridge.stop()
    assert bridge.supervisor.state == FLYING
    workers[0]()
    planner.claim_objective.assert_not_called()
    planner.execute_claimed.assert_not_called()
    bridge._send_ego_goal.assert_not_called()


def test_an_undisturbed_return_worker_claims_the_route_home(
    drone_module, sim_module, monkeypatch
):
    from adapters.flight_supervisor import FlyHome

    workers = paused_workers(drone_module, monkeypatch)
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    planner = MagicMock()
    planner.claim_objective.return_value.generation = 7
    bridge.objective_planner = planner
    bridge._apply([FlyHome()])
    workers[0]()
    planner.claim_objective.assert_called_once_with("return_home", None)
    planner.execute_claimed.assert_called_once_with(
        planner.claim_objective.return_value
    )
    assert bridge._return_generation == 7 and bridge._objectives[7] == "return_home"


def test_the_return_claim_is_checked_and_made_under_the_goal_lock(
    drone_module, sim_module, monkeypatch
):
    """F2: validation and claim are one lock hold; planning is outside it."""
    from adapters.flight_supervisor import FlyHome

    workers = paused_workers(drone_module, monkeypatch)
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    held = {}

    def lock_held():
        # An RLock is re-entrant: probe it from another thread.
        result = []

        def probe():
            got = bridge._goal_lock.acquire(blocking=False)
            if got:
                bridge._goal_lock.release()
            result.append(got)

        prober = threading.Thread(target=probe)
        prober.start()
        prober.join()
        return not result[0]

    def claim(objective, goal):
        held["claim"] = lock_held()
        return MagicMock(generation=3)

    def execute(claim):
        held["execute"] = lock_held()

    planner = MagicMock()
    planner.claim_objective.side_effect = claim
    planner.execute_claimed.side_effect = execute
    bridge.objective_planner = planner
    bridge._apply([FlyHome()])
    workers[0]()
    assert held == {"claim": True, "execute": False}


# ------------------------------------------------ Task 15 fix round 2


class ObjectivePlannerLike:
    """Claims and plans like MggObjectivePlanning: a claim cancels the goal
    and owns the new generation; planning submits only while it still owns
    it. `during_planning` runs while the plan is being computed."""

    def __init__(self, bridge, during_planning=None):
        self.bridge = bridge
        self.claims = []
        self.during_planning = during_planning

    def claim_objective(self, objective, goal=None):
        claim = MagicMock(objective=objective, generation=self.bridge.cancel_goal())
        self.claims.append(claim)
        return claim

    def execute_claimed(self, claim):
        if self.during_planning is not None:
            self.during_planning()
        with self.bridge._goal_lock:
            if claim.generation != self.bridge._goal_generation:
                return False
        home = PlannerPath(
            "robot_4/odom",
            1,
            (
                PlannerPose(1.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
                PlannerPose(0.0, 0.0, 1.3, 0.0, 0.0, 0.0, 1.0),
            ),
        )
        return self.bridge.follow_path(home, expected_generation=claim.generation)


def with_map_authority(bridge):
    """The bridge's map authority, and a real epoch advance of it."""
    from types import SimpleNamespace

    from adapters.mapping_authority import MappingAuthority

    reader = SimpleNamespace(
        bridge=bridge,
        robot_map_epoch=0,
        value={"robot_map_epoch": 0},
        source_reset_stamp_ns=None,
    )
    bridge._mapping_authority = SimpleNamespace(current=lambda: reader.value)

    def advance():
        MappingAuthority._advance_lifetime(reader, reader.robot_map_epoch + 1)

    def restore():
        reader.value = {"robot_map_epoch": reader.robot_map_epoch}

    return advance, restore


@pytest.mark.parametrize("interrupted", ["queued", "planning", "flying"])
def test_a_return_interrupted_by_a_map_epoch_advance_resumes_once(
    drone_module, sim_module, monkeypatch, interrupted
):
    """F2 residual: an epoch advance cancels the return; once the map
    authority is usable again, exactly one fresh return is planned through
    the bounded retry path, and the stale worker never claims."""
    from adapters.flight_supervisor import FlyHome

    workers = paused_workers(drone_module, monkeypatch)
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    advance, restore = with_map_authority(bridge)
    planner = ObjectivePlannerLike(bridge)
    bridge.objective_planner = planner
    bridge._apply([FlyHome()])
    stale = workers.pop()
    if interrupted == "queued":
        advance()
        stale()
        assert planner.claims == []
    elif interrupted == "planning":
        planner.during_planning = advance
        stale()
        planner.during_planning = None
        assert len(planner.claims) == 1 and bridge._goal_handle is None
    else:
        stale()
        assert bridge.nav_status == "active"
        advance()
        bridge._publish_ego_cancel.assert_called()
    claims = len(planner.claims)
    assert bridge.supervisor.state == RETURNING and bridge._goal_handle is None
    bridge._flight_tick()  # the authority is not usable yet
    assert workers == []
    restore()
    bridge._flight_tick()
    bridge._flight_tick()
    assert len(workers) == 1
    workers.pop()()
    assert len(planner.claims) == claims + 1
    assert bridge.nav_status == "active" and isinstance(bridge._goal_handle, EgoRoute)
    assert bridge._objectives[bridge._goal_generation] == "return_home"
    bridge._flight_tick()
    assert workers == []


def test_a_stop_after_the_epoch_advance_drops_the_interrupted_return(
    drone_module, sim_module, monkeypatch
):
    workers = paused_workers(drone_module, monkeypatch)
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    advance, restore = with_map_authority(bridge)
    planner = ObjectivePlannerLike(bridge)
    bridge.objective_planner = planner
    bridge._objectives[0] = "return_home"
    bridge.follow_path(plan(), expected_generation=0)
    advance()
    bridge.stop()
    restore()
    for _ in range(3):
        bridge._flight_tick()
    assert workers == [] and planner.claims == []
    assert bridge.supervisor.state == FLYING


def test_an_epoch_advance_while_not_returning_schedules_nothing(
    drone_module, sim_module, monkeypatch
):
    workers = paused_workers(drone_module, monkeypatch)
    bridge = make_bridge(drone_module, sim_module)
    advance, restore = with_map_authority(bridge)
    bridge.objective_planner = ObjectivePlannerLike(bridge)
    bridge.follow_path(plan())
    advance()
    restore()
    bridge._flight_tick()
    assert workers == [] and bridge._return_retry_generation is None


@pytest.mark.parametrize("taken_by", ["cancel", "stalled_claim"])
def test_cancelling_teleop_holds_where_the_drone_is(
    drone_module, sim_module, monkeypatch, taken_by
):
    """F6: teleop's target ran ahead of a drone held by a wall; a cancel, or
    a navigation claim whose planning then stalls, replaces it at once with
    a hold at the drone's pose, and the watchdogs leave that hold alone."""
    import adapters.runtime as runtime

    clock = fake_clock(monkeypatch, drone_module, runtime)
    bridge = make_bridge(drone_module, sim_module)
    bridge._last_link_at = clock[0]
    bridge.drive(1.0, 0.0)
    for _ in range(4):
        clock[0] += 0.1
        bridge._last_drive_at = bridge._last_link_at = clock[0]
        bridge._teleop_tick()
    assert bridge._publish_setpoint.call_args.args[0].x > 1.3
    if taken_by == "cancel":
        bridge.cancel_goal()
    else:
        ObjectivePlannerLike(bridge).claim_objective("navigate", {"x": 5, "y": 2})
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    bridge._publish_source.assert_called_with("adapter")
    bridge._publish_setpoint.reset_mock()
    for _ in range(3):
        clock[0] += 1.0
        bridge.apply_pending_drive()
        bridge._teleop_tick()
        bridge.drive_watchdog()
    clock[0] += 10.0
    bridge.link_watchdog()
    bridge.stop_teleop()
    bridge._publish_setpoint.assert_not_called()


def test_cancelling_without_teleop_publishes_no_hold(drone_module, sim_module):
    """The hold is teleop's replacement only; a cancel with no teleop and no
    route leaves the setpoint (a supervisor's hold, say) as it is."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.cancel_goal()
    bridge._publish_setpoint.assert_not_called()


def test_an_equal_id_ego_restart_recovers_by_timeout_and_replan(
    drone_module, sim_module, monkeypatch
):
    """F5 residual: a restarted EGO whose first trajectory reuses the old
    process's last id stays gated; the relay waits, the bridge fails the
    route after SETPOINT_WAITING_TIMEOUT_S, and the replanned route flies the
    restarted EGO's next, higher id. The gate rule itself is unchanged."""
    from pathlib import Path
    from types import SimpleNamespace

    monkeypatch.syspath_prepend(
        str(
            Path(__file__).resolve().parents[2]
            / "swarmdeck_ros/src/swarmdeck_sim/nodes"
        )
    )
    from drone_setpoint import (
        SOURCE_ADAPTER,
        STATUS_EGO,
        STATUS_WAITING,
        EgoCommand,
        Setpoint,
        SetpointRelay,
    )

    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    relay = SetpointRelay()

    def report():
        status = relay.output(clock[0])[1]
        bridge._on_setpoint_status(SimpleNamespace(data=status))
        return status

    def source(name):
        relay.set_source(name, clock[0])
        report()

    def ego(trajectory_id, x):
        relay.ego_command(
            EgoCommand(x, 2.0, 1.3, 0.0, 0.0, 0.0, 0.0, trajectory_id), clock[0]
        )
        return report()

    bridge._publish_source.side_effect = source
    bridge._publish_setpoint.side_effect = lambda hold: relay.adapter_setpoint(
        Setpoint(hold.x, hold.y, hold.z, hold.yaw), clock[0]
    )
    ego(7, 30.0)  # the old EGO's last trajectory
    bridge._ego_state = "EXEC_TRAJ"
    bridge.follow_path(plan())
    # EGO restarts; its first trajectory for this goal is numbered 7 again.
    assert ego(7, 1.2) == STATUS_WAITING
    for _ in range(20):
        clock[0] += 0.5
        ego(7, 1.2)
        bridge._ego_tick()
        if bridge.nav_status != "active":
            break
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith("trajectory failed: ")
    assert relay.source == SOURCE_ADAPTER
    # The replan: a new route, and the restarted EGO's next trajectory.
    bridge.follow_path(plan())
    assert ego(7, 1.2) == STATUS_WAITING
    assert ego(8, 1.3) == STATUS_EGO
    for step in range(12):
        clock[0] += 0.5
        pose_at(bridge, 1.0 + 0.2 * step, 2.0, 1.3)
        assert ego(8, 1.3 + 0.2 * step) == STATUS_EGO
        bridge._ego_tick()
    assert bridge.nav_status == "active"


# ------------------------------------------------ Task 15 fix round 3


def test_the_home_goal_is_the_pad_at_take_off_height(drone_module, sim_module):
    """Step 9: MGG's aerial graph cannot link the pad at ground height."""
    bridge = make_bridge(drone_module, sim_module)
    home = {"x": 0.9, "y": -0.1, "z": 0.06, "yaw": 0.2, "frame_id": "robot_4/odom"}
    lifted = bridge.flight_home_goal(home)
    assert {k: v for k, v in lifted.items() if k != "home_ground_z"} == {
        **home,
        "z": pytest.approx(0.125 + 1.2),
    }
    assert bridge.flight_home_goal(lifted) == lifted  # idempotent
    assert home["z"] == 0.06  # not modified in place
    assert bridge.flight_home_goal(None) is None
    # Before the first odometry the pad is unknown: lift the goal itself.
    bridge._pad = None
    assert bridge.flight_home_goal(home)["z"] == pytest.approx(0.06 + 0.125 + 1.2)


def scouting_route(*points):
    return PlannerPath(
        "robot_4/odom",
        1,
        tuple(PlannerPose(x, y, z, 0.0, 0.0, 0.0, 1.0) for x, y, z in points),
    )


def test_scouting_goals_keep_the_band_over_unobserved_ground(drone_module, sim_module):
    """A final scouting goal over ground the drone has not seen kept MGG's
    height; it now keeps the band above the ground it took off from. The
    goals before it keep MGG's heights (fix round 6)."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0  # took off from the floor at z 0
    low = scouting_route((1.0, 2.0, 1.3), (5.0, 2.0, 0.3), (9.0, 2.0, 0.3))
    bridge.follow_path(low)
    config = bridge.flight_config
    lowest = config.base_height_m + config.height_band_m[0] + 0.15
    assert [p[2] for p in bridge._goal_handle.waypoints] == [
        pytest.approx(0.3),
        pytest.approx(lowest),
    ]


def test_scouting_goals_follow_observed_ground_before_the_take_off_ground(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0
    xs, ys = np.meshgrid(np.arange(3.0, 7.0, 0.1), np.arange(0.0, 4.0, 0.1))
    step = np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, 1.0)])
    bridge.ground.add_points(step, (5.0, 2.0, 5.0))  # a 1 m platform
    bridge.follow_path(scouting_route((1.0, 2.0, 1.3), (5.0, 2.0, 1.3)))
    config = bridge.flight_config
    assert bridge._goal_handle.waypoints[-1][2] == pytest.approx(
        1.0 + config.base_height_m + config.height_band_m[0] + 0.15
    )


def test_operator_goals_are_not_held_to_the_band(drone_module, sim_module):
    """A navigate goal down a shaft flies where it was asked (§3.5)."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0
    bridge._objectives[0] = "navigate"
    bridge.follow_path(scouting_route((1.0, 2.0, 1.3), (1.5, 2.0, -2.0)), 0)
    assert bridge._goal_handle.waypoints[-1][2] == pytest.approx(-2.0)


def test_ego_goals_keep_a_metre_from_walls_the_lidar_saw(
    drone_module, sim_module, monkeypatch
):
    """Step 9: MGG's first route of the flight ended 0.7 m from the hangar
    wall (MGG sizes the drone at 0.5 m plus 0.1 m) and the drone hit it."""
    from types import SimpleNamespace

    bridge = make_bridge(drone_module, sim_module)
    xs, zs = np.meshgrid(np.arange(-3.0, 3.0, 0.1), np.arange(0.0, 3.0, 0.1))
    hangar_wall = np.column_stack([xs.ravel(), np.full(xs.size, -5.5), zs.ravel()])
    monkeypatch.setattr(drone_module, "cloud_xyz", lambda msg: hangar_wall)
    bridge._on_points(SimpleNamespace())
    route = scouting_route((1.0, 2.0, 1.3), (-0.8, -3.6, 1.37), (-0.8, -4.8, 1.57))
    bridge.follow_path(route)  # scouting: MGG's viewpoint may move
    final = bridge._goal_handle.waypoints[-1]
    # Pulled back along MGG's last leg (x -0.8, climbing 1.37 -> 1.57 m) to
    # the first point 1 m from the wall's cells (centres at y -5.5).
    assert final[0] == pytest.approx(-0.8)
    assert final[1] == pytest.approx(-4.5, abs=0.02)  # 0.1 m steps of 3D arc
    assert 1.37 < final[2] < 1.57


def test_an_unresolved_goal_is_logged_and_counted(
    drone_module, sim_module, monkeypatch
):
    """Review r3 F2: a goal the search cannot clear is flagged, not passed
    off as cleared."""
    from types import SimpleNamespace

    bridge = make_bridge(drone_module, sim_module)
    xs, zs = np.meshgrid(np.arange(-3.0, 8.0, 0.1), np.arange(0.0, 3.0, 0.1))
    corridor = np.concatenate(
        [
            np.column_stack([xs.ravel(), np.full(xs.size, y), zs.ravel()])
            for y in (1.4, 2.6)  # a 1.2 m wide corridor around y = 2
        ]
    )
    monkeypatch.setattr(drone_module, "cloud_xyz", lambda msg: corridor)
    bridge._on_points(SimpleNamespace())
    bridge.follow_path(scouting_route((1.0, 2.0, 1.3), (5.0, 2.0, 1.3)))
    assert bridge.clearance_unresolved >= 1
    bridge.node.get_logger().warn.assert_called()
    message = bridge.node.get_logger().warn.call_args.args[0]
    assert "from a seen wall (less than 1.0 m)" in message


def test_scouting_on_a_lower_level_keeps_to_that_level(
    drone_module, sim_module, monkeypatch
):
    """Review r3 F3: after flying down to a lower level, exploring over
    ground not yet seen there must not climb back toward the take-off floor."""
    from types import SimpleNamespace

    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0  # took off from the floor at z 0
    # The operator's goal took it 4 m down a shaft, to hover at z -3.0.
    bridge._objectives[0] = "navigate"
    bridge.follow_path(scouting_route((1.0, 2.0, 1.3), (1.5, 2.0, -3.0)), 0)
    bridge.map_pose = lambda: {"x": 1.5, "y": 2.0, "z": -3.0, "yaw": 0.0}
    xs, ys = np.meshgrid(np.arange(-0.5, 3.5, 0.1), np.arange(0.0, 4.0, 0.1))
    lower = np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, -4.0)])
    monkeypatch.setattr(drone_module, "cloud_xyz", lambda msg: lower)
    bridge._on_points(SimpleNamespace())  # it sees the lower floor under it
    # Scouting on, over lower ground it has not seen yet.
    bridge.follow_path(scouting_route((1.5, 2.0, -3.0), (12.0, 2.0, -3.2)))
    final = bridge._goal_handle.waypoints[-1]
    config = bridge.flight_config
    low, high = (config.base_height_m + h for h in config.height_band_m)
    # In the band over the lower level (-4 m), nowhere near the take-off
    # floor's band (0.925 m and up).
    assert -4.0 + low - 1e-9 <= final[2] <= -4.0 + high + 1e-9
    assert final[2] == pytest.approx(-4.0 + low + 0.15)


def test_before_any_ground_is_seen_the_take_off_ground_stands(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0
    assert bridge._ground_under(40.0, 40.0, 1.3) == 0.0


@pytest.mark.parametrize("objective", ["navigate", "return_home"])
def test_an_operator_endpoint_is_never_moved_off_the_requested_goal(
    drone_module, sim_module, monkeypatch, objective
):
    """Review r3 F4: a navigate goal (or the pad at take-off height) near a
    wall stays where it was asked for, with a warning; arrival is judged
    against it. Intermediate goals still keep clear of the wall."""
    from types import SimpleNamespace

    from adapters.ego_route import ARRIVED

    bridge = make_bridge(drone_module, sim_module, state=FLYING)
    xs, zs = np.meshgrid(np.arange(-3.0, 3.0, 0.1), np.arange(0.0, 3.0, 0.1))
    hangar_wall = np.column_stack([xs.ravel(), np.full(xs.size, -5.5), zs.ravel()])
    monkeypatch.setattr(drone_module, "cloud_xyz", lambda msg: hangar_wall)
    bridge._on_points(SimpleNamespace())
    if objective == "return_home":
        bridge.supervisor._machine.state = RETURNING
    bridge._objectives[0] = objective
    route = scouting_route((1.0, 2.0, 1.3), (-0.8, -4.6, 1.37), (-0.2, -4.8, 1.57))
    assert bridge.follow_path(route, expected_generation=0) == 0
    waypoints = bridge._goal_handle.waypoints
    assert waypoints[-1] == (-0.2, -4.8, 1.57)
    assert all(p[1] >= -4.5 - 0.1 - 1e-6 for p in waypoints[:-1])
    message = bridge.node.get_logger().warn.call_args.args[0]
    assert "requested endpoint" in message and "0.71 m" in message  # cell centres
    # Arrival is judged against the requested goal: 0.6 m short of it (where
    # a goal moved for clearance would have been) is not arrival.
    route_handle = bridge._goal_handle
    route_handle.index = len(waypoints) - 1
    assert (
        route_handle.observe(time.monotonic(), (-0.2, -4.2, 1.57), "EXEC_TRAJ")
        != ARRIVED
    )
    assert (
        route_handle.observe(time.monotonic(), (-0.2, -4.7, 1.57), "EXEC_TRAJ")
        == ARRIVED
    )


def test_the_home_goal_without_a_pad_is_lifted_once(drone_module, sim_module):
    """Review r3 F5: stale and recovery replans feed the resolved goal back
    in; without a pad, each pass used to lift it another 1.325 m."""
    bridge = make_bridge(drone_module, sim_module)
    bridge._pad = None
    home = {"x": 0.9, "y": -0.1, "z": 0.06, "yaw": 0.2}
    goal = home
    for _ in range(4):
        goal = bridge.flight_home_goal(goal)
        assert goal["z"] == pytest.approx(0.06 + 0.125 + 1.2)
    assert home == {"x": 0.9, "y": -0.1, "z": 0.06, "yaw": 0.2}
    # Once the pad is known, the pad decides, whatever went before.
    bridge._pad = (0.0, 0.0, 0.2)
    assert bridge.flight_home_goal(goal)["z"] == pytest.approx(0.2 + 1.2)


def plane(z, x0, x1, y0, y1, step=0.1):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def plane_xz(y, x0, x1, z0, z1, step=0.1):
    """A vertical wall at `y`, from x0 to x1 and z0 to z1."""
    xs, zs = np.meshgrid(np.arange(x0, x1, step), np.arange(z0, z1, step))
    return np.column_stack([xs.ravel(), np.full(xs.size, y), zs.ravel()])


def scan(bridge, drone_module, monkeypatch, cloud, pose):
    from types import SimpleNamespace

    bridge.map_pose = lambda: {"x": pose[0], "y": pose[1], "z": pose[2], "yaw": 0.0}
    monkeypatch.setattr(drone_module, "cloud_xyz", lambda msg: cloud)
    header = SimpleNamespace(
        frame_id="robot_4/odom", stamp=SimpleNamespace(sec=3, nanosec=0)
    )
    bridge._on_scan_origin(
        SimpleNamespace(
            header=header, point=SimpleNamespace(x=pose[0], y=pose[1], z=pose[2])
        )
    )
    bridge._on_points(SimpleNamespace(header=header))


def test_a_remembered_upper_floor_is_not_the_level_below_it(
    drone_module, sim_module, monkeypatch
):
    """Review r4 R2's reproduction: the upper floor at z 0 was seen at this
    XY; the drone came back under it at z -3 and sees the lower floor at -4.
    The level is -4, and a scouting goal over unseen ground (or over the
    remembered upper-floor cell) keeps to the lower level's band."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0
    scan(
        bridge, drone_module, monkeypatch, plane(0.0, -1, 1.2, -1, 1.2), (0.1, 0.1, 1.3)
    )
    assert bridge._level_ground == pytest.approx(0.0)
    scan(
        bridge,
        drone_module,
        monkeypatch,
        plane(-4.0, -1, 1.2, -1, 1.2),
        (0.1, 0.1, -3.0),
    )
    assert bridge._level_ground == pytest.approx(-4.0)
    config = bridge.flight_config
    low = config.base_height_m + config.height_band_m[0] + 0.15
    for goal_xy in ((12.0, 0.1), (0.1, 0.1)):  # unseen; the remembered cell
        bridge.follow_path(scouting_route((0.1, 0.1, -3.0), (*goal_xy, -3.3)))
        assert bridge._goal_handle.waypoints[-1][2] == pytest.approx(-4.0 + low)


def test_overlapping_storeys_give_the_floor_just_below(
    drone_module, sim_module, monkeypatch
):
    """A floor 1.2 m below, a storey 2.8 m further down seen through an
    opening beside it, and a ceiling above: the level is the floor below."""
    bridge = make_bridge(drone_module, sim_module)
    cloud = np.vstack(
        [
            plane(0.0, -1.0, 1.0, -3.0, 3.0),  # this floor
            plane(-2.8, 1.5, 3.0, -3.0, 3.0),  # the storey below, via an opening
            plane(2.6, -3.0, 3.0, -3.0, 3.0),  # the ceiling
        ]
    )
    scan(bridge, drone_module, monkeypatch, cloud, (0.0, 0.0, 1.325))
    assert bridge._level_ground == pytest.approx(0.0)


def test_over_an_opening_the_level_is_kept(drone_module, sim_module, monkeypatch):
    """Flying over an opening onto a floor 5 m down (beyond the band plus
    0.5 m below the drone): no return of this level in the scan, so the last
    level stands; it does not drop to the floor below the opening."""
    bridge = make_bridge(drone_module, sim_module)
    scan(bridge, drone_module, monkeypatch, plane(0.0, -2, 2, -2, 2), (0.0, 0.0, 1.325))
    assert bridge._level_ground == pytest.approx(0.0)
    scan(bridge, drone_module, monkeypatch, plane(-5.0, 4, 8, -2, 2), (6.0, 0.0, 1.325))
    assert bridge._level_ground == pytest.approx(0.0)


def test_a_few_stray_returns_are_not_a_floor(drone_module, sim_module, monkeypatch):
    bridge = make_bridge(drone_module, sim_module)
    floor_and_pipe = np.vstack(
        [plane(0.0, -2, 2, -2, 2), np.array([[0.5, 0.5, 0.9], [0.6, 0.5, 0.95]])]
    )
    scan(bridge, drone_module, monkeypatch, floor_and_pipe, (0.0, 0.0, 1.325))
    assert bridge._level_ground == pytest.approx(0.0)


def test_a_ledge_ahead_is_still_ground_to_fly_over(
    drone_module, sim_module, monkeypatch
):
    """A goal just above a ledge (0.2 m over it, under its underside's
    band floor) is raised onto the ledge's band."""
    bridge = make_bridge(drone_module, sim_module)
    cloud = np.vstack([plane(0.0, -2, 2, -1, 1), plane(2.0, 4, 6, -1, 1)])
    scan(bridge, drone_module, monkeypatch, cloud, (0.0, 0.0, 2.5))
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    assert bridge._ground_under(5.0, 0.0, 2.2) == pytest.approx(2.0)
    bridge.follow_path(scouting_route((0.0, 0.0, 1.3), (5.0, 0.0, 2.2)))
    config = bridge.flight_config
    low = config.base_height_m + config.height_band_m[0] + 0.15
    assert bridge._goal_handle.waypoints[-1][2] == pytest.approx(2.0 + low)


# ------------------------------------------------ Task 15 fix round 6


def test_a_pull_back_over_a_wall_is_not_trusted_after_the_band_clamp(
    drone_module, sim_module, monkeypatch
):
    """Review r5 I1: MGG climbs over a wall (top 3.1 m) at z 4 and drops to
    an endpoint 0.7 m beyond it. Lowering the route to the band used to put
    its top leg through the wall, and the pull-back followed it back to the
    near side. Now the route stays MGG's, and the clear point found on it
    (up the descent, above the wall) would need a 1.1 m clamp: unresolved,
    the endpoint stays, nothing crosses."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0
    wall = plane_xz(2.1, -3.0, 3.0, 0.0, 3.1)
    scan(bridge, drone_module, monkeypatch, wall, (0.1, 0.0, 1.3))
    bridge._level_ground = 0.0  # on the floor at z 0
    route = scouting_route(
        (0.1, 0.0, 1.3), (0.1, 1.3, 4.0), (0.1, 2.8, 4.0), (0.1, 2.8, 1.3)
    )
    bridge.map_pose = lambda: {"x": 0.1, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge.follow_path(route)
    waypoints = bridge._goal_handle.waypoints
    assert waypoints[-1] == (0.1, 2.8, 1.3)
    assert bridge.clearance_unresolved == 1
    # MGG's heights over the wall are kept: no goal inside the wall's span.
    for x, y, z in waypoints:
        assert not (1.3 < y < 2.8 and z < 3.6)


def test_a_pulled_back_goal_gets_the_band_clamp(drone_module, sim_module, monkeypatch):
    """The Step 9 case with a floor under it: the goal pulled back along
    MGG's (original) last leg is then held to the band, a small move."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0
    hangar_wall = plane_xz(-5.5, -3.0, 3.0, 0.0, 3.0)
    scan(bridge, drone_module, monkeypatch, hangar_wall, (1.0, 2.0, 1.3))
    bridge._level_ground = 0.0  # on the floor at z 0
    route = scouting_route((1.0, 2.0, 1.3), (-0.8, -3.6, 0.9), (-0.8, -4.8, 0.7))
    bridge.follow_path(route)
    x, y, z = bridge._goal_handle.waypoints[-1]
    config = bridge.flight_config
    assert (x, y) == pytest.approx((-0.8, -4.5), abs=0.02)
    assert z == pytest.approx(config.base_height_m + config.height_band_m[0] + 0.15)
    assert bridge.clearance_unresolved == 0


def test_a_climb_onto_a_high_platform_keeps_its_height(
    drone_module, sim_module, monkeypatch
):
    """Review r5 I2: the drone at z 1.3 over the floor; a platform top at
    z 4 remembered from earlier; MGG's scouting goal over it at z 5.3, in
    the platform's band. Round 5 took the platform for a storey flown under
    and pulled the goal down to 2.625, below the platform's top."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0
    bridge._level_ground = 0.0
    bridge.ground.add_points(plane(4.0, 8.0, 12.0, -2.0, 2.0), (10.0, 0.0, 6.0))
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge.follow_path(scouting_route((0.0, 0.0, 1.3), (10.0, 0.0, 5.3)))
    assert bridge._goal_handle.waypoints[-1][2] == pytest.approx(5.3)


def test_a_remembered_upper_floor_above_the_goal_is_not_its_ground(
    drone_module, sim_module
):
    """The upper floor (z 0) is remembered at this XY, the goal is on the
    level below (z -3.3, floor -4): the top above the goal's underside is
    not its ground; the level is."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.supervisor._ground_z = 0.0
    bridge.ground.add_points(plane(0.0, -1.0, 1.2, -1.0, 1.2), (0.1, 0.1, 1.3))
    bridge._level_ground = -4.0
    bridge.map_pose = lambda: {"x": 0.1, "y": 0.1, "z": -3.0, "yaw": 0.0}
    assert bridge._ground_under(0.1, 0.1, -3.3) == pytest.approx(-4.0)
    assert bridge._ground_under(0.1, 0.1, 1.3) == pytest.approx(0.0)
    bridge.follow_path(scouting_route((0.1, 0.1, -3.0), (0.1, 0.1, -3.3)))
    config = bridge.flight_config
    assert bridge._goal_handle.waypoints[-1][2] == pytest.approx(
        -4.0 + config.base_height_m + config.height_band_m[0] + 0.15
    )


def test_a_wall_beside_the_drone_is_not_its_level(
    drone_module, sim_module, monkeypatch
):
    """Found in fix round 6: a wall's returns just below the drone formed a
    'surface' of 3 returns within 0.1 m, so the level jumped to the wall's
    height. A level needs a surface spread out in x and y, as a floor is."""
    bridge = make_bridge(drone_module, sim_module)
    wall = plane_xz(1.0, -3.0, 3.0, -1.0, 3.0)
    cloud = np.vstack([wall, plane(0.0, -2.0, 2.0, -2.0, 0.9)])
    scan(bridge, drone_module, monkeypatch, cloud, (0.0, 0.0, 1.3))
    assert bridge._level_ground == pytest.approx(0.0)
    # A wall alone is no level: the last one stands.
    scan(bridge, drone_module, monkeypatch, wall, (0.0, 0.0, 1.3))
    assert bridge._level_ground == pytest.approx(0.0)


def test_a_stray_return_does_not_split_a_floor(drone_module, sim_module, monkeypatch):
    """Review r6 R6-2: a floor of four returns (0.4 m square, 0.08 m tall)
    and one unrelated return 0.06 m above it. Disjoint 0.1 m layers split
    the floor; sliding windows find it."""
    bridge = make_bridge(drone_module, sim_module)
    bridge._level_ground = -4.0  # an old level, to be replaced
    cloud = np.array(
        [
            [0.5, 0.5, 0.04],
            [0.9, 0.5, 0.04],
            [0.5, 0.9, -0.04],
            [0.9, 0.9, -0.04],
            [0.7, 0.5, 0.10],
        ]
    )
    scan(bridge, drone_module, monkeypatch, cloud, (0.0, 0.0, 1.3))
    assert bridge._level_ground == pytest.approx(0.0)


def test_a_diagonal_wall_is_not_a_floor(drone_module, sim_module, monkeypatch):
    """A wall at 45 degrees: each height slice spans x and y alike, but
    along a line. Its smaller principal extent is what counts."""
    bridge = make_bridge(drone_module, sim_module)
    t, z = np.meshgrid(np.arange(-2.0, 2.0, 0.1), np.arange(-1.0, 3.0, 0.1))
    diagonal = np.column_stack([t.ravel() + 1.0, t.ravel() - 1.0, z.ravel()])
    scan(
        bridge,
        drone_module,
        monkeypatch,
        np.vstack([diagonal, plane(0.0, -2.0, 0.0, -0.5, 1.5)]),
        (0.0, 0.0, 1.3),
    )
    assert bridge._level_ground == pytest.approx(0.0)
    scan(bridge, drone_module, monkeypatch, diagonal, (0.0, 0.0, 1.3))
    assert bridge._level_ground == pytest.approx(0.0)


def test_an_occupied_start_without_corridor_or_room_to_climb_replans_from_the_hover(
    drone_module, sim_module
):
    """diag-drone4 §2: a stopped retreat went straight to `blocked` and a
    45 s hold, with an alert asking the operator to back the drone off.
    Recovery is automatic: the route fails for a fresh plan."""
    from adapters.exploration import is_physical_no_progress_failure

    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    bridge._publish_ego_cancel.reset_mock()
    bridge._ego_tick()  # at rest: braked at once, no corridor, no scan
    assert bridge.nav_status == "failed"
    reason = bridge._nav_failure_reason
    assert is_physical_no_progress_failure(reason)
    assert "no recent continuous collision-free corridor" in reason
    assert "replanning from the hover" in reason and "operator" not in reason
    alerts = [a for a in bridge.supervisor.alerts() if a.code == "retreat_stopped"]
    assert alerts and "automatically" in alerts[0].message
    assert "operator" not in alerts[0].message
    bridge._publish_ego_cancel.assert_called()
    assert bridge._publish_source.call_args.args[0] == "adapter"


def test_the_flight_telemetry_counts_occupied_starts_and_time_short_of_goals(
    drone_module, sim_module, monkeypatch
):
    """diag-drone4 §5 G3: the judge flags both, from robot_state."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    counters = bridge.flight_counters()
    assert counters["occupied_starts"] == counters["short_of_goal_s"] == 0
    assert counters["ego_endpoint"] == {
        "point": (5.0, 2.0, 1.3),
        "frame_id": "robot_4/odom",
        "final": False,
    }
    bridge.map_pose = lambda: {"x": 4.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_state = "EXEC_TRAJ"
    bridge._ego_tick()  # handed the final goal
    bridge._ego_tick()
    bridge.map_pose = lambda: {"x": 7.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_state = "WAIT_TARGET"
    for _ in range(11):
        clock[0] += 0.1
        bridge._odom_at = clock[0]
        bridge._ego_tick()
    assert bridge.flight_counters()["short_of_goal_s"] == pytest.approx(1.0)
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    bridge._ego_tick()
    counters = bridge.flight_counters()
    assert counters["occupied_starts"] == 1
    assert counters["short_of_goal_s"] == pytest.approx(1.0)  # kept after the route
    assert counters["failed_sites"] == 1
    disc, _expiry = bridge._scouting_exclusions.sites[0]
    assert disc == (7.0, 2.0, 1.3, 1.5)
    assert counters["scouting_exclusion_publications"] >= 1


def test_an_occupied_start_at_speed_brakes_before_retreating(
    drone_module, sim_module, monkeypatch
):
    """diag-drone4 §2: at 1.2-2.4 m/s the retreat began at once and the
    overshoot took the drone out of its corridor. The hold comes first,
    recording goes on, and the retreat begins once the drone has stopped."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    for i in range(51):
        clock[0] += 0.01
        bridge._on_odom(odometry(-1.0 + i * 0.02, 2.0, 1.3, vx=2.0))
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    pose_at(bridge, 0.0, 2.0, 1.3)
    bridge._ego_tick()
    assert bridge._retreat.braking
    bridge._publish_setpoint.assert_called_with(Hold(0.0, 2.0, 1.3, 0.0))
    for k in range(1, 11):  # the overshoot, still recorded
        clock[0] += 0.03
        bridge._on_odom(odometry(0.04 * k - 0.002 * k * k, 2.0, 1.3, vx=1.0))
        pose_at(bridge, 0.04 * k - 0.002 * k * k, 2.0, 1.3)
        bridge._ego_tick()
        assert bridge._retreat.braking
        assert bridge._publish_setpoint.call_args.args[0] == Hold(0.0, 2.0, 1.3, 0.0)
    clock[0] += 0.03
    bridge._on_odom(odometry(0.2, 2.0, 1.3, vx=0.05))
    bridge._ego_tick()
    assert bridge._retreat.active and not bridge._retreat.braking
    assert any(0.0 < p[0] < 0.2 for p in bridge._retreat.targets)
    hold = bridge._publish_setpoint.call_args.args[0]
    assert hold.x < 0.2 and hold.y == 2.0
    assert bridge.nav_status == "active"


def see_open_space_over(bridge, x, y, age_s=0.0):
    """A scan of the floor far around (x, y), nothing above the drone,
    taken `age_s` ago on the bridge's clock."""
    import sys

    xs, ys = np.meshgrid(np.arange(x - 4, x + 4, 0.2), np.arange(y - 4, y + 4, 0.2))
    bridge._latest_points = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    bridge._latest_points_at = sys.modules["drone_bridge"].time.monotonic() - age_s
    bridge._level_ground = 0.0


def test_a_retreat_that_stops_short_climbs_where_the_space_above_is_clear(
    drone_module, sim_module, monkeypatch
):
    """diag-drone4 §2 (D4): over the parked Spot, a failed retreat may climb
    straight up, within the band, once the space above is seen clear."""
    from adapters.exploration import is_physical_no_progress_failure

    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    see_open_space_over(bridge, 1.0, 2.0)
    bridge.follow_path(plan())
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    pose = {"x": 1.0, "y": 2.0, "z": 1.1, "yaw": 0.0}
    bridge.map_pose = lambda: dict(pose)
    for _ in range(80):
        clock[0] += 0.1
        bridge._odom_at = bridge._latest_points_at = clock[0]  # scans arrive
        bridge._ego_tick()
        if bridge.nav_status != "active":
            break
        hold = bridge._publish_setpoint.call_args.args[0]
        assert (hold.x, hold.y) == (1.0, 2.0) and hold.z >= 1.1
        pose["z"] = hold.z
    assert pose["z"] == pytest.approx(1.1 + drone_module.VERTICAL_ESCAPE_M, abs=0.1)
    reason = bridge._nav_failure_reason
    assert "climbed 0.5 m" in reason and is_physical_no_progress_failure(reason)


def test_an_expired_scan_never_starts_a_climb(drone_module, sim_module, monkeypatch):
    """Review r0 #3: the climb was judged on the last scan however old;
    fresh odometry does not make obstacles freshly observed. With the scan
    expired, the drone holds and the route fails for a fresh plan."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    see_open_space_over(bridge, 1.0, 2.0, age_s=drone_module.SCAN_STALE_S + 0.1)
    bridge.follow_path(plan())
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    bridge.map_pose = lambda: {"x": 1.0, "y": 2.0, "z": 1.1, "yaw": 0.0}
    clock[0] += 0.1
    bridge._odom_at = clock[0]  # odometry is fresh
    bridge._ego_tick()
    assert bridge.nav_status == "failed"
    assert "replanning from the hover" in bridge._nav_failure_reason
    held = [c.args[0] for c in bridge._publish_setpoint.call_args_list]
    assert all(h.z == pytest.approx(1.1) for h in held)
    assert bridge._vertical_escape_top(1.0, 2.0, 1.1) is None


def test_a_climb_stops_when_the_scans_stop(drone_module, sim_module, monkeypatch):
    """Review r0 #3: nor does a climb under way go on without fresh scans."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    see_open_space_over(bridge, 1.0, 2.0)
    bridge.follow_path(plan())
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    pose = {"x": 1.0, "y": 2.0, "z": 1.1, "yaw": 0.0}
    bridge.map_pose = lambda: dict(pose)
    clock[0] += 0.1
    bridge._odom_at = bridge._latest_points_at = clock[0]
    bridge._ego_tick()
    assert bridge._retreat.active and bridge._retreat.kind == "vertical"
    for _ in range(10):  # odometry goes on; the scans have stopped
        clock[0] += 0.1
        bridge._odom_at = clock[0]
        bridge._ego_tick()
        if bridge.nav_status != "active":
            break
    assert bridge.nav_status == "failed"
    assert "no fresh scan" in bridge._nav_failure_reason
    assert "replanning from the hover" in bridge._nav_failure_reason


@pytest.mark.parametrize("space_seen", [True, False])
def test_a_retreat_off_its_flown_path_falls_back_to_a_climb_or_the_hover(
    drone_module, sim_module, monkeypatch, space_seen
):
    """Review r1 #1: 0.10 m off the recorded path, the drone is not
    retraced; it climbs where the space above is seen clear, otherwise the
    route fails for a fresh plan from the hover."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    if space_seen:
        see_open_space_over(bridge, 1.0, 2.0)
    bridge.follow_path(plan())
    for i in range(21):
        clock[0] += 0.05
        bridge._on_odom(odometry(i * 0.05, 2.0, 1.1))
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    pose_at(bridge, 1.0, 2.0, 1.1)
    clock[0] += 0.1
    bridge._odom_at = bridge._latest_points_at = clock[0]
    bridge._ego_tick()
    assert bridge._retreat.active and bridge._retreat.kind == "breadcrumbs"
    pose_at(bridge, 0.95, 2.1, 1.1)  # 0.10 m off the flown path
    clock[0] += 0.1
    bridge._odom_at = bridge._latest_points_at = clock[0]
    bridge._ego_tick()
    if space_seen:
        assert bridge._retreat.active and bridge._retreat.kind == "vertical"
        hold = bridge._publish_setpoint.call_args.args[0]
        assert (hold.x, hold.y) == (0.95, 2.1) and hold.z > 1.1
    else:
        assert bridge.nav_status == "failed"
        reason = bridge._nav_failure_reason
        assert "left the recorded corridor" in reason
        assert "replanning from the hover" in reason


@pytest.mark.parametrize("why", ["ceiling", "low ceiling", "band", "unseen", "expired"])
def test_no_climb_without_room_in_the_band_and_a_clear_space_above(
    drone_module, sim_module, why
):
    bridge = make_bridge(drone_module, sim_module)
    see_open_space_over(bridge, 1.0, 2.0)
    z = 1.3
    if why == "ceiling":
        bridge._latest_points = np.vstack([bridge._latest_points, [[1.3, 2.0, 1.9]]])
    elif why == "low ceiling":
        # Review r0 #2: the body's top is 1.425 m; a ceiling at 1.46 m was
        # inside the take-off check's 0.3 m ground exclusion, yet the climb
        # to 1.8 m runs into it.
        ceiling = np.column_stack(
            [np.full(5, 1.0) + np.arange(5) * 0.1, np.full(5, 2.0), np.full(5, 1.46)]
        )
        bridge._latest_points = np.vstack([bridge._latest_points, ceiling])
    elif why == "band":
        z = 2.3  # 0.5 m up would leave the band's top (2.5 m + base - margin)
    elif why == "expired":
        see_open_space_over(bridge, 1.0, 2.0, age_s=drone_module.SCAN_STALE_S + 0.1)
    else:
        bridge._latest_points = None
    assert bridge._vertical_escape_top(1.0, 2.0, z) is None
    see_open_space_over(bridge, 1.0, 2.0)
    assert bridge._vertical_escape_top(1.0, 2.0, 1.3) == pytest.approx(1.8)


def test_an_occupied_start_retires_retreat_when_cancelled(drone_module, sim_module):
    from adapters.drone_retreat import BreadcrumbRetreat

    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    bridge._retreat = BreadcrumbRetreat()
    now = time.monotonic()
    p = bridge.map_pose()
    for i in range(20):
        bridge._retreat.record(
            now - 2 + i * 0.1, (p["x"] - 1 + i * 0.05, p["y"], p["z"]), safe=True
        )
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    bridge._ego_tick()
    assert bridge._retreat.active
    bridge.cancel()
    assert not bridge._retreat.active
    bridge._publish_setpoint.reset_mock()
    bridge._ego_tick()
    bridge._publish_setpoint.assert_not_called()


def test_completed_retreat_requests_a_replannable_route_failure(
    drone_module, sim_module, monkeypatch
):
    from adapters.exploration import is_physical_no_progress_failure

    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    now = [time.monotonic()]
    pose = dict(bridge.map_pose())
    for i in range(21):
        bridge._retreat.record(
            now[0] - 2 + i * 0.1,
            (pose["x"] - 1 + i * 0.05, pose["y"], pose["z"]),
            safe=True,
        )
    monkeypatch.setattr(drone_module.time, "monotonic", lambda: now[0])
    bridge.map_pose = lambda: pose
    bridge._ego_state = "OCCUPIED_START"
    for _ in range(60):
        bridge._odom_at = now[0]
        bridge._ego_tick()
        if bridge.nav_status != "active":
            break
        hold = bridge._publish_setpoint.call_args.args[0]
        pose.update(x=hold.x, y=hold.y, z=hold.z)
        now[0] += 0.1
    assert bridge._retreat.done and bridge._retreat.reason is None
    assert bridge.nav_status == "failed"
    assert is_physical_no_progress_failure(bridge._nav_failure_reason)


@pytest.mark.parametrize("z, height", [(0.5, 0.95), (5.0, 2.35)])
def test_scouting_goal_has_margin_inside_both_band_edges(
    drone_module, sim_module, z, height
):
    bridge = make_bridge(drone_module, sim_module)
    bridge._level_ground = 0.0
    bridge.follow_path(scouting_route((1.0, 2.0, 1.3), (3.0, 2.0, z)))
    assert bridge._goal_handle.waypoints[-1][2] == pytest.approx(
        height + bridge.flight_config.base_height_m
    )


def test_scouting_refuses_an_unusable_band_even_if_config_validation_was_bypassed(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    object.__setattr__(bridge.flight_config, "height_band_m", (1.0, 1.4))
    assert bridge.follow_path(plan()) is False
    assert bridge.nav_status == "failed"
    assert "insufficient band margin" in bridge._nav_failure_reason
    bridge._send_ego_goal.assert_not_called()


def test_scouting_accepts_an_exact_half_metre_band(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    object.__setattr__(bridge.flight_config, "height_band_m", (0.9, 1.4))
    assert bridge.follow_path(plan()) is not False
    assert bridge.nav_status == "active"


@pytest.mark.parametrize("state", [FLYING, LANDED])
def test_only_an_accepted_route_clears_a_retreat_failure(
    drone_module, sim_module, state
):
    bridge = make_bridge(drone_module, sim_module, state=state)
    bridge.supervisor._alert("retreat_stopped", "warn", "recovering automatically")
    bridge.follow_path(plan())
    assert ("retreat_stopped" in [a.code for a in bridge.supervisor.alerts()]) == (
        state == LANDED
    )


@pytest.mark.parametrize("contact", [False, True])
def test_occupied_start_keeps_recording_the_corridor_unless_there_is_contact(
    drone_module, sim_module, monkeypatch, contact
):
    """The overshoot flown after an occupied start is part of the corridor
    back (diag-drone4 §2); contact still breaks it."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    for i in range(21):
        clock[0] += 0.1
        bridge._on_odom(odometry(i * 0.05, 2.0, 1.3))
    history = tuple(bridge._retreat.history)
    bridge._on_ego_state(type("Msg", (), {"data": "OCCUPIED_START"})())
    bridge._colliding = contact
    clock[0] += 0.05
    bridge._on_odom(odometry(1.1, 2.0, 1.3))
    assert tuple(bridge._retreat.history) == (
        () if contact else (*history, (clock[0], (1.1, 2.0, 1.3)))
    )
    pose_at(bridge, 1.1, 2.0, 1.3)
    bridge._ego_tick()
    assert bridge._retreat.active is (not contact)
    if contact:
        assert bridge.nav_status == "failed"
        assert (
            "no recent continuous collision-free corridor" in bridge._nav_failure_reason
        )
    else:
        assert bridge.nav_status == "active"
        assert not any(a.code == "retreat_stopped" for a in bridge.supervisor.alerts())


def test_invalid_band_does_not_hide_the_supervisors_route_refusal(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    object.__setattr__(bridge.flight_config, "height_band_m", (1.0, 1.4))
    assert bridge.follow_path(plan()) is False
    assert bridge._nav_failure_reason == LANDED_REASON
    bridge._send_ego_goal.assert_not_called()


from types import SimpleNamespace
from unittest.mock import Mock


class FakeExploration:
    """MggExploration's record of how sessions end: `ended` counts them,
    `end` is the latest (status, the planner's reason, reported by the
    planner)."""

    def __init__(self):
        self.active = False
        self.status = "idle"
        self.coordinator = None
        self.generation = 0
        self.ended = 0
        self.end = None
        self.starts = 0
        self.stops = 0

    def start(self):
        self.starts += 1
        self.active = True
        self.status = "exploring"

    def stop(self, status="stopped", **_kwargs):
        self.stops += 1
        if self.active:
            self.ended += 1
            self.end = (status, None, False)
        self.active = False
        self.status = status

    def finish(self, status, reason=None):
        """MGG ends the session (its empty path and terminal status)."""
        if self.active or self.awaiting_terminal:
            self.ended += 1
            self.end = (status, reason, True)
        self.active = False
        self.awaiting_terminal = False
        self.status = status

    awaiting_terminal = False

    def end_state(self):
        from adapters.exploration import ExplorationEnds

        return ExplorationEnds(
            self.active, self.awaiting_terminal, self.ended, self.end, True
        )

    def drop_awaited_terminal(self):
        awaited = self.awaiting_terminal
        self.awaiting_terminal = False
        return awaited


def explored(bridge, status="complete"):
    """MGG plans under the region, then reports it explored."""
    bridge.mgg.sim.plan()
    bridge.exploration.finish(status)


def with_mgg(bridge, auto=True):
    """The bridge's real MGG reconcilers, against a simulated MGG
    (test_planner_config.SimulatedMgg) that applies each request as it is
    sent, or, without `auto`, when the test delivers it, and publishes its
    configuration after each change. `bridge.mgg` has a view per setting
    (leave, region, target); `bridge.mgg.sim` is the planner. The `_call_*`
    helpers are spied on, not replaced."""
    from adapters.exploration_target import ExplorationTarget
    from adapters.planner_config import PlannerConfigObserver, Reconciler
    from adapters.test.test_planner_config import SimulatedMgg

    def log(_text):
        pass

    def same(value):
        return value

    sim = SimulatedMgg(auto=auto)
    observer = PlannerConfigObserver()
    sim.subscribe(observer.on_state)
    bridge.planner_config = observer
    bridge.mgg = SimpleNamespace(
        sim=sim,
        leave=sim.view("leaving"),
        region=sim.view("region"),
        target=sim.view("target"),
    )
    bridge._leave_request = Reconciler(
        "leave_fleet", sim.leave_client, same, observer.snapshot, "leaving", log
    )
    bridge._region_request = Reconciler(
        "set_exploration_region",
        sim.region_client,
        same,
        observer.snapshot,
        "region",
        log,
    )
    bridge.exploration_target = ExplorationTarget(
        sim.target_client, same, observer.snapshot, log
    )
    bridge._mgg_requests = (
        bridge._leave_request,
        bridge._region_request,
        bridge.exploration_target,
    )
    for name in ("_call_leave_fleet", "_call_region", "_call_target"):
        method = getattr(type(bridge), name).__get__(bridge)
        setattr(bridge, name, Mock(wraps=method))
    bridge._publish_reach = Mock()
    bridge.exploration = FakeExploration()
    bridge.objective_planner = SimpleNamespace(
        _authority=lambda: {},
        _goal_in_frame=lambda goal, authority: dict(goal, frame_id="robot_4/odom"),
        client=None,
    )
    return bridge


HERE = {"x": 10.0, "y": 0.0, "z": 1.3}


def test_explore_here_bounds_mgg_to_the_default_region_and_leaves_the_fleet(
    drone_module, sim_module
):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    assert bridge.flight_command("explore_region", goal=HERE) is None
    # DroneConfig defaults: +/- 5 m, 10 m below, 2 m above the clicked point.
    bridge._call_region.assert_called_once_with(
        True, (5.0, -5.0, -8.7), (15.0, 5.0, 3.3)
    )
    bridge._call_target.assert_called_once_with((10.0, 0.0, 1.3))
    bridge._call_leave_fleet.assert_called_once_with(True)
    assert bridge.exploration.active
    assert bridge.supervisor.operator_task == "explore_region"


def test_when_the_region_is_explored_the_drone_goes_back_to_scouting(
    drone_module, sim_module
):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    explored(bridge, "locally_exhausted")
    bridge._flight_tick()
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_target.assert_called_with(None)
    bridge._call_leave_fleet.assert_called_with(False)
    assert bridge.exploration.active and bridge.supervisor.operator_task is None


def test_resume_scouting_ends_the_task_early(drone_module, sim_module):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    assert bridge.flight_command("resume_scouting") is None
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_leave_fleet.assert_called_with(False)


def test_explore_here_needs_a_flying_drone_and_a_point(drone_module, sim_module):
    landed = with_mgg(make_bridge(drone_module, sim_module, state=LANDED))
    assert landed.flight_command("explore_region", goal=HERE) == LANDED_REASON
    flying = with_mgg(make_bridge(drone_module, sim_module))
    assert "centre" in flying.flight_command("explore_region", goal={"x": 1.0})
    assert "centre" in flying.flight_command("explore_region", goal=None)
    flying._call_region.assert_not_called()


def test_reach_is_published_while_flying(drone_module, sim_module):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge._flight_tick()
    reach = bridge._publish_reach.call_args.args[0]
    assert reach > 1000.0  # a full battery near home


# ------------------------------------------- Task 19 carries (controller)


def test_explore_here_keeps_scouting_running_under_the_region(drone_module, sim_module):
    """Contract A2: scouting that runs into "Explore here" is neither
    stopped nor restarted; MGG plans under the region from the generation it
    applies it, and only completions planned under it count."""
    bridge = with_mgg(make_bridge(drone_module, sim_module), auto=False)
    bridge.exploration.start()  # scouting
    bridge.flight_command("explore_region", goal=HERE)
    for view in (bridge.mgg.leave, bridge.mgg.region, bridge.mgg.target):
        view.deliver()
    for _ in range(3):
        bridge._flight_tick()
    assert bridge.exploration.stops == 0 and bridge.exploration.starts == 1
    assert bridge.exploration.active
    assert bridge._region.applied == (
        bridge.mgg.sim.incarnation,
        bridge.mgg.sim.generation,
    )


def test_explore_here_is_rolled_back_when_exploration_cannot_start(
    drone_module, sim_module, monkeypatch
):
    """The start is retried with a backoff (review I5); exploration that
    still cannot start is refused with its reason, and everything the task
    changed is undone: MGG's region and target, and the fleet."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    attempts = []

    def blocked():
        attempts.append(clock[0])
        bridge.exploration.status = "blocked"

    bridge.exploration.start = blocked
    assert bridge.flight_command("explore_region", goal=HERE) is None
    assert bridge.mgg.leave.state is True
    while bridge.supervisor.operator_task is not None and clock[0] < 1100.0:
        clock[0] += 0.2
        bridge._flight_tick()
    assert len(attempts) > 2
    assert clock[0] - 1000.0 == pytest.approx(
        drone_module.EXPLORATION_START_WAIT_S, abs=0.3
    )
    alert = next(a for a in bridge.supervisor.alerts() if a.code == "explore_region")
    assert "blocked" in alert.message
    assert bridge.mgg.region.state == (False, None, None)
    assert bridge.mgg.target.state is None
    assert bridge.mgg.leave.state is False and bridge.in_fleet


def test_the_task_is_not_rejoined_while_the_region_is_explored(
    drone_module, sim_module
):
    """Exploring while out of the fleet rejoins it (Task 14 M-5), but not
    during "Explore here", which explores out of the fleet."""
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    bridge._call_leave_fleet.reset_mock()
    for _ in range(3):
        bridge._flight_tick()
    bridge._call_leave_fleet.assert_not_called()
    assert not bridge.in_fleet


@pytest.mark.parametrize("status", ["stopped", "blocked"])
def test_a_region_exploration_taken_over_ends_without_scouting(
    drone_module, sim_module, status
):
    """The operator sent a goal or teleop (exploration stopped), or MGG
    refused: the task ends and the region is cleared, but nothing starts
    scouting behind the operator's back. The drone stays out of the fleet
    until it explores again."""
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    bridge.exploration.finish(status)
    bridge.exploration.start = Mock()
    bridge._call_leave_fleet.reset_mock()
    bridge._flight_tick()
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_target.assert_called_with(None)
    bridge.exploration.start.assert_not_called()
    bridge._call_leave_fleet.assert_not_called()


def test_a_stop_ends_explore_here_and_clears_the_region(drone_module, sim_module):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    bridge.stop()
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_target.assert_called_with(None)


def test_a_low_battery_return_ends_explore_here_and_clears_the_region(
    drone_module, sim_module, monkeypatch
):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    monkeypatch.setattr(drone_module.threading, "Thread", MagicMock())
    bridge.flight_command("explore_region", goal=HERE)
    bridge.battery_model.charge = 0.2
    bridge.map_pose = lambda: {"x": 300.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._flight_tick()
    assert bridge.supervisor.state == RETURNING
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_leave_fleet.assert_called_with(True)
    alert = next(
        a for a in bridge.supervisor.alerts() if a.code == "low_battery_return"
    )
    assert "operator task" in alert.message


def test_resume_scouting_without_a_task_changes_nothing(drone_module, sim_module):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    assert bridge.flight_command("resume_scouting") is None
    bridge._call_region.assert_not_called()
    bridge._call_leave_fleet.assert_not_called()


def test_region_box_refuses_a_non_finite_point(drone_module):
    assert drone_module.region_box((0.0, 0.0, float("nan")), 5.0, 10.0, 2.0) is None
    assert drone_module.region_box((1.0, 2.0, 3.0), 1.0, 0.5, 0.25) == (
        (0.0, 1.0, 2.5),
        (2.0, 3.0, 3.25),
    )


@pytest.mark.parametrize("state", [LANDED, RETURNING, LANDING])
def test_reach_is_not_published_unless_flying(drone_module, sim_module, state):
    """MGG treats no reach as unlimited, and ignores NaN and negative values:
    only a flying drone, bidding in the fleet, publishes one."""
    bridge = with_mgg(make_bridge(drone_module, sim_module, state=state))
    bridge.supervisor._landing_site = (1.0, 2.0, 0.0)
    bridge.supervisor._setpoint = (1.0, 2.0, 1.3, 0.5)
    bridge._flight_tick()
    bridge._publish_reach.assert_not_called()


def test_reach_is_published_in_whole_steps_and_refreshed(
    drone_module, sim_module, monkeypatch
):
    """A changed reach makes MGG solve the tour again: it is sent rounded
    down to REACH_STEP_M when that changes, and refreshed every
    REACH_REFRESH_S for a planner that missed it."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge._flight_tick()
    first = bridge._publish_reach.call_args.args[0]
    assert first % drone_module.REACH_STEP_M == 0.0
    clock[0] += 0.2
    bridge._flight_tick()
    assert bridge._publish_reach.call_count == 1
    clock[0] += drone_module.REACH_REFRESH_S
    bridge._flight_tick()
    assert bridge._publish_reach.call_count == 2
    bridge.battery_model.charge = 0.5
    clock[0] += 0.2
    bridge._flight_tick()
    assert bridge._publish_reach.call_count == 3
    assert bridge._publish_reach.call_args.args[0] < first


def test_the_drone_leaves_mgg_s_fleet_on_landing_and_rejoins_after_take_off(
    drone_module, sim_module
):
    from adapters.flight_supervisor import LeaveFleet, RejoinFleet

    bridge = make_bridge(drone_module, sim_module)
    bridge._apply([LeaveFleet()])
    bridge._call_leave_fleet.assert_called_once_with(True)
    bridge._apply([RejoinFleet()])
    bridge._call_leave_fleet.assert_called_with(False)


def test_the_flight_state_is_published_on_every_change(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    sent = []
    bridge.pub_flight_state.publish.side_effect = lambda msg: sent.append(msg)
    drone_module_string = drone_module.String
    try:
        drone_module.String = lambda data: SimpleNamespace(data=data)
        bridge._latest_points = np.zeros((0, 3))
        bridge._space_above_clear = lambda inputs: True
        bridge.flight_command("takeoff")
        bridge._flight_tick()
        bridge._apply([])
    finally:
        drone_module.String = drone_module_string
    assert [m.data for m in sent] == ["taking_off"]


def test_mgg_requests_are_driven_even_when_the_goal_lock_is_busy(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    request = MagicMock()
    bridge._mgg_requests = (request,)
    held = threading.Event()
    release = threading.Event()

    def hold():
        with bridge._goal_lock:
            held.set()
            release.wait(2.0)

    worker = threading.Thread(target=hold)
    worker.start()
    held.wait(2.0)
    try:
        bridge._flight_tick()
    finally:
        release.set()
        worker.join()
    request.tick.assert_called_once()


def test_the_landed_state_is_latched_for_mgg_before_anything_else_starts(
    drone_module, sim_module, monkeypatch, tmp_path
):
    """MGG lifts a drone's home over its pad only if the latest flight_state
    it has when its first odometry arrives is "landed" (Task 17). The
    adapter's first act is to latch that state -- reliable, transient local,
    depth 1 -- before the robot bridge starts (its odometry and the rest);
    then it takes the drone out of MGG's fleet, as it is on the pad."""
    import sys
    from types import ModuleType

    events = []

    class Publisher:
        def __init__(self, topic):
            self.topic = topic

        def publish(self, msg):
            events.append(("publish", self.topic, getattr(msg, "data", msg)))

    class Node:
        def create_publisher(self, _type, topic, qos):
            events.append(("publisher", topic, qos))
            return Publisher(topic)

        def create_subscription(self, _type, topic, *_args):
            events.append(("subscription", topic))

        def create_client(self, _type, name):
            events.append(("client", name))
            return MagicMock()

        def create_timer(self, *_args):
            return MagicMock()

        def get_logger(self):
            return MagicMock()

    def robot_bridge_init(self, node, robot_id, http_url, platform=None, **kwargs):
        events.append(("robot_bridge",))
        self.node, self.id, self.platform = node, robot_id, platform
        self.navigation_frame = f"{robot_id}/odom"
        self.robot_type = "iridia_drone"

    srv = ModuleType("mgg_msgs.srv")
    srv.PlannerSetExplorationRegion = MagicMock()
    srv.PlannerSetExplorationTarget = MagicMock()
    msg = ModuleType("mgg_msgs.msg")
    msg.PlannerConfigState = MagicMock()
    monkeypatch.setitem(sys.modules, "mgg_msgs", ModuleType("mgg_msgs"))
    monkeypatch.setitem(sys.modules, "mgg_msgs.srv", srv)
    monkeypatch.setitem(sys.modules, "mgg_msgs.msg", msg)
    # The default link to EGO is the ordered one (adapters/ego_link.py).
    ego_msgs = ModuleType("traj_utils.msg")
    ego_msgs.PlannerCommand = MagicMock()
    ego_msgs.CommandState = MagicMock()
    monkeypatch.setitem(sys.modules, "traj_utils", ModuleType("traj_utils"))
    monkeypatch.setitem(sys.modules, "traj_utils.msg", ego_msgs)
    monkeypatch.setenv("SWARMDECK_ADAPTER_STATE_DIR", str(tmp_path))
    monkeypatch.setattr(drone_module.RobotBridge, "__init__", robot_bridge_init)
    monkeypatch.setattr(drone_module, "String", lambda data: SimpleNamespace(data=data))
    qos = []
    monkeypatch.setattr(
        drone_module,
        "QoSProfile",
        lambda **kwargs: qos.append(kwargs) or SimpleNamespace(**kwargs),
    )
    bridge = drone_module.DroneBridge(Node(), "robot_4", "http://backend", "drone")
    assert events[0][:2] == ("publisher", "/robot_4/mgg/flight_state")
    assert events[1] == ("publish", "/robot_4/mgg/flight_state", "landed")
    assert events[2] == ("robot_bridge",)
    assert qos[0] == {
        "depth": 1,
        "durability": drone_module.DurabilityPolicy.TRANSIENT_LOCAL,
        "reliability": drone_module.ReliabilityPolicy.RELIABLE,
    }
    assert bridge.supervisor.state == LANDED
    assert ("subscription", "/robot_4/mgg/planner_config_state") in events
    assert ("client", "/robot_4/mgg/leave_fleet") in events
    assert ("client", "/robot_4/mgg/set_exploration_region") in events
    assert ("client", "/robot_4/mgg/set_exploration_target") in events
    assert any(e[:2] == ("publisher", "/robot_4/mgg/flight_reach_m") for e in events)
    assert any(e[:2] == ("publisher", "/robot_4/ego/command") for e in events)
    assert ("subscription", "/robot_4/ego/planning/command_state") in events
    leave = next(r for r in bridge._mgg_requests if r.name == "leave_fleet")
    assert leave._desired is True
    # Nothing publishes the state again until it changes.
    assert [e for e in events if e[:2] == ("publish", "/robot_4/mgg/flight_state")] == [
        events[1]
    ]
    assert any(e[:2] == ("publish", "/robot_4/mgg/scouting_exclusions") for e in events)


# ------------------------------------------------ Task 19 fix round 1: I1


def real_exploration(bridge=None):
    """adapters.exploration's MggExploration without ROS (test_exploration's
    rig), its start answered by MGG at once. With `bridge`, it reads the
    drone bridge's clock (1 s now)."""
    import json
    from concurrent.futures import Future

    from adapters.test.test_exploration import rig

    _bridge, explorer = rig()
    if bridge is not None:
        explorer.bridge.node = bridge.node
        bridge.node.get_clock().now().nanoseconds = 1_000_000_000

    def answered():
        future = Future()
        future.set_result(SimpleNamespace(success=True, message=""))
        return future

    explorer.start_client.call_async.side_effect = lambda _request: answered()
    explorer.stop_client.call_async.side_effect = lambda _request: answered()

    def status(state, stamp_s=2, reason=None):
        payload = {"state": state, "stamp_ns": int(stamp_s * 1e9)}
        if reason is not None:
            payload["reason"] = reason
        explorer.on_status(SimpleNamespace(data=json.dumps(payload)))

    def empty_path(stamp_s=2):
        from adapters.test.test_exploration import path

        explorer.on_path(path(stamp=stamp_s, empty=True))

    return explorer, status, empty_path


@pytest.mark.parametrize("path_first", [True, False])
def test_a_region_explored_resumes_scouting_whichever_message_comes_first(
    drone_module, sim_module, path_first
):
    """Review I1: MGG ends exploration with an empty path and a separate
    status. Between the two the real exploration reads `stopped` while it
    awaits the status; a flight tick then must not take that for a
    takeover."""
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, empty_path = real_exploration()
    bridge.exploration = explorer
    assert bridge.flight_command("explore_region", goal=HERE) is None
    assert explorer.active
    bridge.mgg.sim.plan()  # MGG plans under the region
    first, second = (
        (empty_path, lambda: status("complete"))
        if path_first
        else (lambda: status("complete"), empty_path)
    )
    # MGG's messages (stamped 2 s) arrive at 3 s: a session started from
    # here on starts after them.
    explorer.bridge.node.get_clock().now().nanoseconds = 3_000_000_000
    first()
    bridge._flight_tick()
    second()
    bridge._flight_tick()
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_leave_fleet.assert_called_with(False)
    assert explorer.active and explorer.status == "starting"


@pytest.mark.parametrize("kind", ["cancel_goal", "drive", "explore_off"])
def test_an_operator_takeover_ends_the_region_task_without_scouting(
    drone_module, sim_module, kind
):
    """The operator took the drone off the region (a goal cancelled, a
    drive, Explore switched off), even while exploration awaits MGG's
    terminal status: recorded where it happens, it ends the task without
    scouting, and a later `complete` does not restart scouting."""
    import asyncio

    from adapters.session import dispatch_command

    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, empty_path = real_exploration()
    bridge.exploration = explorer
    bridge.flight_command("explore_region", goal=HERE)
    empty_path()  # MGG's terminal status still to come
    msg = {
        "cancel_goal": {"type": "cancel_goal"},
        "drive": {"type": "drive", "linear": 0.0, "angular": 0.0},
        "explore_off": {"type": "explore", "enabled": False},
    }[kind]

    class InlineLoop:
        def run_in_executor(self, _executor, fn, *args):
            future = asyncio.get_running_loop().create_future()
            future.set_result(fn(*args))
            return future

    async def run():
        await dispatch_command(bridge, msg, InlineLoop())

    asyncio.run(run())
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_leave_fleet.reset_mock()
    status("complete")
    bridge._flight_tick()
    assert not explorer.active
    bridge._call_leave_fleet.assert_not_called()


def test_explore_here_rides_out_a_controller_patience_retry_and_ends_on_terminal_tilt(
    drone_module, sim_module
):
    """planning-refactor's bounded controller recovery inside "Explore here":
    a patience failure is retried on a fresh MGG plan within the same
    exploration session, so exploration records no end and the region task
    goes on; a terminal tilt stops exploration (the adapter's own end, with
    the trip recorded), and the task ends without scouting."""
    from concurrent.futures import Future

    from adapters.test.test_exploration import path

    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, _empty_path = real_exploration()
    bridge.exploration = explorer
    controller = explorer.bridge  # the controller exploration drives
    assert bridge.flight_command("explore_region", goal=HERE) is None
    explorer.on_path(path(stamp=2))
    assert explorer.status == "exploring"
    session = explorer.generation
    replan = Future()
    explorer.replan_client.call_async.return_value = replan
    bridge._call_leave_fleet.reset_mock()

    controller.nav_status = "failed"
    controller._nav_failure_reason = "Controller patience exceeded; error_code=104"
    explorer.tick()
    for _ in range(3):
        bridge._flight_tick()
    state = explorer.end_state()
    assert state.active and state.ended == 0
    assert explorer.generation == session  # retried, not restarted
    assert explorer.status == "waiting" and explorer.controller_replan_attempts == 1
    assert bridge.supervisor.operator_task == "explore_region"
    assert bridge._region is not None
    replan.set_result(SimpleNamespace(success=True, message=""))
    explorer.on_path(path(stamp=3, points=[(0.5, 0.0, 0.0), (1.5, 0.0, 0.0)]))
    assert explorer.status == "exploring"
    bridge._flight_tick()
    assert bridge.supervisor.operator_task == "explore_region"

    controller.nav_status = "failed"
    controller._nav_failure_reason = (
        "tilt 32° exceeds the 30° terminal limit (roll -13°, pitch 29°)"
    )
    explorer.tick()
    state = explorer.end_state()
    assert not state.active and state.ended == 1
    assert state.end == ("blocked", None, False)
    explorer.terrain_exclusions.record_trip.assert_called_once_with()
    bridge._flight_tick()
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_leave_fleet.assert_not_called()
    assert not explorer.active


# ------------------------------------------------ Task 19 fix round 1: I5


def region_task(bridge):
    return bridge.supervisor.operator_task


def test_exploration_waits_until_mgg_holds_the_region_and_target(
    drone_module, sim_module
):
    bridge = with_mgg(make_bridge(drone_module, sim_module), auto=False)
    assert bridge.flight_command("explore_region", goal=HERE) is None
    assert region_task(bridge) == "explore_region"
    bridge._flight_tick()
    assert not bridge.exploration.active  # nothing confirmed yet
    bridge.mgg.leave.deliver()
    bridge.mgg.region.deliver()
    bridge._flight_tick()
    assert not bridge.exploration.active  # the target still is not
    bridge.mgg.target.deliver()
    bridge._flight_tick()
    assert bridge.exploration.active
    assert bridge.mgg.region.state == (True, (5.0, -5.0, -8.7), (15.0, 5.0, 3.3))
    assert bridge.mgg.target.state == (10.0, 0.0, 1.3)


@pytest.mark.parametrize("was_in_fleet", [True, False])
def test_a_region_mgg_does_not_confirm_in_time_is_refused_and_rolled_back(
    drone_module, sim_module, monkeypatch, was_in_fleet
):
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    if not was_in_fleet:
        bridge.leave_fleet()  # hovering out of the fleet after a stop
    bridge.mgg.region.ready = False  # MGG's region service is not there
    bridge.flight_command("explore_region", goal=HERE)
    assert bridge.mgg.leave.state is True
    while region_task(bridge) is not None and clock[0] < 1100.0:
        clock[0] += 0.2
        bridge._flight_tick()
    assert clock[0] - 1000.0 == pytest.approx(
        drone_module.REGION_CONFIRM_WAIT_S, abs=0.3
    )
    assert not bridge.exploration.active
    alert = next(a for a in bridge.supervisor.alerts() if a.code == "explore_region")
    assert "region" in alert.message and "confirm" in alert.message
    assert bridge.mgg.target.state is None  # set, then cleared again
    assert bridge.mgg.leave.state is (not was_in_fleet)
    assert bridge.in_fleet is was_in_fleet
    bridge.mgg.region.ready = True
    bridge._flight_tick()
    assert bridge.mgg.region.state == (False, None, None)
    # A later region task clears the refusal.
    bridge.flight_command("explore_region", goal=HERE)
    assert "explore_region" not in [a.code for a in bridge.supervisor.alerts()]


def test_scouting_resumes_only_once_mgg_has_cleared_the_region(
    drone_module, sim_module
):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    assert bridge.exploration.active
    bridge.mgg.region.auto = bridge.mgg.target.auto = False
    explored(bridge, "locally_exhausted")
    bridge._flight_tick()
    bridge._flight_tick()
    assert region_task(bridge) == "explore_region"
    assert not bridge.exploration.active and not bridge.in_fleet
    bridge.mgg.region.deliver()
    bridge._flight_tick()
    assert not bridge.exploration.active  # the target is not cleared yet
    bridge.mgg.target.deliver()
    bridge._flight_tick()
    assert region_task(bridge) is None
    assert bridge.in_fleet and bridge.mgg.leave.state is False
    assert bridge.exploration.active


def test_a_region_clear_mgg_never_confirms_ends_the_task_without_scouting(
    drone_module, sim_module, monkeypatch
):
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    bridge.mgg.region.ready = False
    explored(bridge)
    while region_task(bridge) is not None and clock[0] < 1100.0:
        clock[0] += 0.2
        bridge._flight_tick()
    assert clock[0] - 1000.0 == pytest.approx(drone_module.REGION_CLEAR_WAIT_S, abs=0.3)
    assert not bridge.exploration.active and not bridge.in_fleet
    alert = next(a for a in bridge.supervisor.alerts() if a.code == "explore_region")
    assert "clear" in alert.message


def test_a_refused_exploration_start_is_retried_until_it_runs(
    drone_module, sim_module, monkeypatch
):
    """Exploration refuses to start while its previous MGG request is
    unanswered: the resume is retried with a bounded backoff, not
    dropped."""
    from concurrent.futures import Future

    from adapters.flight_supervisor import StartExploration

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, _path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.start()
    stopping = Future()
    explorer.stop_client.call_async.side_effect = lambda _request: stopping
    explorer.stop()  # pci_stop in flight
    bridge._apply([StartExploration()])
    assert not explorer.active
    for _ in range(40):
        clock[0] += 0.2
        bridge._flight_tick()
    assert not explorer.active
    assert explorer.start_client.call_async.call_count == 1
    stopping.set_result(SimpleNamespace(success=True, message=""))
    for _ in range(25):  # within the backoff's cap
        clock[0] += 0.2
        bridge._flight_tick()
    assert explorer.active
    assert explorer.start_client.call_async.call_count == 2


def test_a_start_retry_is_dropped_when_the_drone_stops_flying_or_is_stopped(
    drone_module, sim_module, monkeypatch
):
    from adapters.flight_supervisor import StartExploration, StopExploration

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.exploration.start = Mock()
    bridge._apply([StartExploration()])
    bridge._apply([StopExploration()])
    clock[0] += 5.0
    bridge._flight_tick()
    assert bridge.exploration.start.call_count == 1


def region_explored_and_cleared(bridge, clock):
    for _ in range(5):
        clock[0] += 0.2
        bridge._flight_tick()
    return region_task(bridge) is None and bridge.mgg.leave.state is False


def test_a_completion_planned_under_the_old_bounds_is_ignored_and_exploring_goes_on(
    drone_module, sim_module, monkeypatch
):
    """Review r2 F2, contract A2: MGG computed `complete` under the old
    bounds (its last plan's generation is older than the region's); it
    arrives after MGG applied the region. It is waited on for 2 s, then
    taken for stale: exploration starts again under the region. A
    completion planned under the region then ends the task."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, _path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.start()  # scouting, at 1 s
    bridge.mgg.sim.plan()  # planned under the old configuration
    bridge.flight_command("explore_region", goal=HERE)
    assert bridge._region.applied[1] > bridge.mgg.sim.last_plan_generation
    bridge.node.get_clock().now().nanoseconds = 2_000_000_000
    status("complete", stamp_s=2)
    for _ in range(9):  # 1.8 s: still waiting for MGG's state to catch up
        clock[0] += 0.2
        bridge._flight_tick()
    assert not explorer.active and region_task(bridge) == "explore_region"
    bridge.node.get_clock().now().nanoseconds = 3_000_000_000
    for _ in range(3):  # 2 s passed: stale; exploration starts again
        clock[0] += 0.2
        bridge._flight_tick()
    assert explorer.active and region_task(bridge) == "explore_region"
    bridge._call_leave_fleet.assert_called_once_with(True)
    bridge.mgg.sim.plan()  # planned under the region, after the restart
    status("complete", stamp_s=3.5)
    assert region_explored_and_cleared(bridge, clock)


def test_a_completion_whose_plan_generation_is_published_late_counts(
    drone_module, sim_module, monkeypatch
):
    """PCI publishes `complete` after the planner's answer, but on another
    publisher: MGG's state may show the plan's generation up to 2 s
    later."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, _path = real_exploration(bridge)
    bridge.exploration = explorer
    bridge.flight_command("explore_region", goal=HERE)
    assert explorer.active
    bridge.mgg.sim.hold_publications = True
    bridge.mgg.sim.plan()
    status("complete", stamp_s=2)
    for _ in range(8):  # 1.6 s
        clock[0] += 0.2
        bridge._flight_tick()
    assert region_task(bridge) == "explore_region" and not explorer.active
    bridge.mgg.sim.hold_publications = False
    bridge.mgg.sim.publish()
    assert region_explored_and_cleared(bridge, clock)
    assert bridge.exploration.active  # scouting again


def test_a_retried_start_that_completes_between_flight_ticks_counts(
    drone_module, sim_module, monkeypatch
):
    """Review r2 F3: exploration starts on a retry at the end of a flight
    tick and MGG completes it at once, before the next tick. The end is
    recorded, not sampled from `active`: it counts."""
    from concurrent.futures import Future

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, _path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.start()
    stopping = Future()
    explorer.stop_client.call_async.side_effect = lambda _request: stopping
    explorer.stop()  # an earlier stop, pci_stop unanswered
    bridge.flight_command("explore_region", goal=HERE)
    assert not explorer.active  # its start waits for the stop's answer
    stopping.set_result(SimpleNamespace(success=True, message=""))
    bridge.node.get_clock().now().nanoseconds = 2_000_000_000
    while not explorer.active:
        clock[0] += 0.2
        bridge._flight_tick()  # the retry starts it at the end of a tick
        assert clock[0] < 1010.0
    bridge.mgg.sim.plan()
    status("complete", stamp_s=2.1)  # at once, before the next tick
    assert not explorer.active
    assert region_explored_and_cleared(bridge, clock)


def test_pci_answering_an_earlier_stop_cannot_end_the_task(
    drone_module, sim_module, monkeypatch
):
    """Review r2 F2: PCI answers a stop with an empty path and `blocked` /
    `stopped`, stamped at the instant the region's exploration then starts
    (equal simulation timestamps pass the stamp filters). That is the
    adapter's own stop, not the region's end: ignored, exploration starts
    again."""
    from concurrent.futures import Future

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.start()
    stopping = Future()
    explorer.stop_client.call_async.side_effect = lambda _request: stopping
    bridge.node.get_clock().now().nanoseconds = 2_000_000_000
    explorer.stop()  # the adapter's stop, at 2 s
    bridge.flight_command("explore_region", goal=HERE)
    stopping.set_result(SimpleNamespace(success=True, message=""))
    while not explorer.active:  # started at 2 s too
        clock[0] += 0.2
        bridge._flight_tick()
        assert clock[0] < 1010.0
    empty_path(stamp_s=2)  # PCI's answer to the stop, delivered late
    status("blocked", stamp_s=2, reason="stopped")
    assert not explorer.active and explorer.end == ("blocked", "stopped", True)
    for _ in range(10):
        clock[0] += 0.2
        bridge._flight_tick()
    assert region_task(bridge) == "explore_region"
    assert explorer.active
    bridge._call_leave_fleet.assert_called_once_with(True)
    assert "explore_region" not in [a.code for a in bridge.supervisor.alerts()]


@pytest.mark.parametrize("safety", ["land", "stop", "low_battery"])
def test_safety_actions_do_not_wait_for_mgg(
    drone_module, sim_module, monkeypatch, safety
):
    monkeypatch.setattr(drone_module.threading, "Thread", MagicMock())
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module), auto=False)
    bridge.ground.add_points(
        np.array([[x / 10, y / 10, 0.0] for x in range(-5, 30) for y in range(-5, 45)]),
        (1.0, 2.0, 3.0),
    )
    bridge.flight_command("explore_region", goal=HERE)
    if safety == "land":
        assert bridge.flight_command("land") is None
        assert bridge.supervisor.state == "landing"
    elif safety == "stop":
        bridge.stop()
    else:
        bridge.battery_model.charge = 0.2
        bridge.map_pose = lambda: {"x": 300.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
        bridge._flight_tick()
        assert bridge.supervisor.state == RETURNING
    assert region_task(bridge) is None
    # MGG catches up: every request it gets is applied from here on.
    for _ in range(30):
        clock[0] += 0.2
        while bridge.mgg.sim.pending:
            bridge.mgg.sim.deliver()
        bridge._flight_tick()
    assert not bridge.exploration.active
    assert bridge.mgg.region.state == (False, None, None)
    assert bridge.mgg.target.state is None
    assert bridge.mgg.leave.state is True and not bridge.in_fleet


# ------------------------------------------------ Task 19 fix round 1: M1


@pytest.mark.parametrize(
    "goal",
    [
        None,
        {},
        {"x": 1.0},
        {"y": 1.0, "z": 1.3},
        {"x": float("nan"), "y": 0.0},
        {"x": "far", "y": 0.0},
        {"x": True, "y": 0.0},
        {"x": 1.0, "y": 2.0, "z": float("inf")},
        {"component_goal": {"x": 1.0}},
    ],
)
def test_explore_here_needs_a_whole_centre_through_the_real_resolver(
    drone_module, sim_module, monkeypatch, goal
):
    """Review M1: the objective planner's resolver fills a missing y with 0
    and a missing z with the current altitude, so the centre's x and y are
    checked before it resolves the point."""
    from adapters.test.test_objective_planning import response_for, rig

    _rig_bridge, planner, _client = rig(monkeypatch, response_for)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.objective_planner = planner
    reason = bridge.flight_command("explore_region", goal=goal)
    assert reason is not None and "centre" in reason
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_not_called()
    bridge._call_leave_fleet.assert_not_called()


@pytest.mark.parametrize(
    "goal, center",
    [
        # A 2-D click keeps the drone's current altitude (0 in the rig).
        ({"x": 10.0, "y": 0.0}, (10.0, 0.0, 0.0)),
        ({"x": 10, "y": -2, "z": 1.3}, (10.0, -2.0, 1.3)),
        ({"component_goal": {"x": 4.0, "y": 5.0, "z": 1.0}}, (4.0, 5.0, 1.0)),
    ],
)
def test_explore_here_resolves_a_whole_centre_through_the_real_resolver(
    drone_module, sim_module, monkeypatch, goal, center
):
    from adapters.test.test_objective_planning import response_for, rig

    _rig_bridge, planner, _client = rig(monkeypatch, response_for)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.objective_planner = planner
    assert bridge.flight_command("explore_region", goal=goal) is None
    assert bridge.mgg.target.state == center


# ------------------------------------------------ Task 19 fix round 2: R5


def held_here(bridge):
    """The drone was last told to hold where it is, on adapter setpoints."""
    hold = bridge._publish_setpoint.call_args.args[0]
    pose = bridge.map_pose()
    return (hold.x, hold.y, hold.z) == (pose["x"], pose["y"], pose["z"]) and (
        bridge._publish_source.call_args.args[0] == "adapter"
    )


def test_resume_scouting_that_mgg_cannot_clear_holds_out_of_the_fleet(
    drone_module, sim_module, monkeypatch
):
    """Review r1 R5: resume_scouting while the region's exploration runs,
    and MGG never clears the region: exploration stops at once and the drone
    hovers; after the wait it holds out of the fleet with an alert, and
    nothing rejoins it."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    assert bridge.exploration.active
    bridge.mgg.region.ready = False
    assert bridge.flight_command("resume_scouting") is None
    assert not bridge.exploration.active and held_here(bridge)
    while region_task(bridge) is not None and clock[0] < 1100.0:
        clock[0] += 0.2
        bridge._flight_tick()
    assert clock[0] - 1000.0 == pytest.approx(drone_module.REGION_CLEAR_WAIT_S, abs=0.3)
    for _ in range(10):
        clock[0] += 0.2
        bridge._flight_tick()
    assert not bridge.exploration.active and not bridge.in_fleet
    assert bridge.mgg.leave.state is True
    alert = next(a for a in bridge.supervisor.alerts() if a.code == "explore_region")
    assert "clear" in alert.message


def test_a_rollback_rejoins_only_once_mgg_shows_the_region_cleared(
    drone_module, sim_module, monkeypatch
):
    """Review r1 R5: the region was applied, its reply lost; the target
    never was. The task is refused, exploration stops and the drone hovers,
    and it rejoins the fleet and scouts again only once MGG's state shows the
    region cleared."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module), auto=False)
    bridge.exploration.start()  # scouting
    bridge.mgg.target.ready = False
    bridge.flight_command("explore_region", goal=HERE)
    bridge.mgg.leave.deliver()
    bridge.mgg.region.deliver(reply=False)  # applied, unacknowledged
    while "explore_region" not in [a.code for a in bridge.supervisor.alerts()]:
        clock[0] += 0.2
        bridge._flight_tick()
        assert clock[0] < 1100.0
    assert not bridge.exploration.active and held_here(bridge)
    assert bridge.mgg.region.state[0] is True
    for _ in range(20):  # the clear is sent, MGG has not applied it
        clock[0] += 0.2
        bridge._flight_tick()
    assert bridge.mgg.region.sent[-1] == (False, None, None)
    assert not bridge.in_fleet and bridge.mgg.leave.state is True
    assert not bridge.exploration.active
    bridge.mgg.region.deliver()
    clock[0] += 0.2
    bridge._flight_tick()
    while bridge.mgg.sim.pending:
        bridge.mgg.sim.deliver()
    assert bridge.in_fleet and bridge.exploration.active  # as before the task
    assert region_task(bridge) is None


# ------------------------------------------------ Task 19 fix round 2: R6


@pytest.mark.parametrize("kind", ["cancel_goal", "drive", "explore_off"])
def test_a_flight_tick_cannot_rejoin_between_the_takeover_and_the_stop(
    drone_module, sim_module, kind
):
    """Review r1 R6: the ROS flight tick runs on its own thread. Forced in
    right after the takeover hook retires the region task, it must not see
    the task gone with exploration still running (and rejoin the fleet):
    retiring the task and stopping exploration are one critical section."""
    import asyncio

    from adapters.session import dispatch_command

    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    assert bridge.exploration.active and not bridge.in_fleet
    barrier = threading.Barrier(2, timeout=2.0)
    hook = bridge.exploration_taken_over

    def tick_between():
        barrier.wait()
        bridge._flight_tick()

    def hook_then_tick():
        hook()
        ticker = threading.Thread(target=tick_between)
        ticker.start()
        barrier.wait()
        ticker.join(2.0)
        assert not ticker.is_alive()

    bridge.exploration_taken_over = hook_then_tick
    msg = {
        "cancel_goal": {"type": "cancel_goal"},
        "drive": {"type": "drive", "linear": 0.0, "angular": 0.0},
        "explore_off": {"type": "explore", "enabled": False},
    }[kind]

    class InlineLoop:
        def run_in_executor(self, _executor, fn, *args):
            future = asyncio.get_running_loop().create_future()
            future.set_result(fn(*args))
            return future

    async def run():
        await dispatch_command(bridge, msg, InlineLoop())

    asyncio.run(run())
    bridge._flight_tick()
    if kind == "drive":
        # A release packet in a live session is not an explicit takeover.
        assert bridge.supervisor.operator_task is not None
        assert bridge.exploration.active
        assert not bridge.in_fleet
        return
    assert bridge.supervisor.operator_task is None
    assert not bridge.exploration.active
    assert not bridge.in_fleet and bridge.mgg.leave.state is True


# ------------------------------------------------ Task 19 fix round 4


def test_a_planner_completion_racing_a_command_worker_is_counted_as_explored(
    drone_module, sim_module, monkeypatch
):
    """Review r3 finding 2: a command worker holds the goal lock and steps
    the region task while MGG's terminal status is handled on the ROS
    thread, whose stop waits for that lock to cancel navigation. The worker
    must see the planner's whole end (explored), not a provisional adapter
    end (which would end the task without scouting)."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, _path = real_exploration(bridge)
    bridge.exploration = explorer
    bridge.flight_command("explore_region", goal=HERE)
    assert explorer.active
    bridge.mgg.sim.plan()  # MGG plans under the region
    reached = threading.Barrier(2, timeout=2.0)

    def cancel_goal():
        explorer.bridge.cancel_goal.side_effect = None  # only this stop waits
        reached.wait()
        with bridge._goal_lock:
            pass

    explorer.bridge.cancel_goal.side_effect = cancel_goal
    callback = threading.Thread(target=status, args=("complete",))
    with bridge._goal_lock:  # the command worker
        callback.start()
        reached.wait()  # the status callback waits for the worker's lock
        clock[0] += 0.2
        bridge._flight_tick()  # the worker steps the region task
    callback.join(2.0)
    assert not callback.is_alive()
    for _ in range(5):
        clock[0] += 0.2
        bridge._flight_tick()
    # Explored: back in the fleet and scouting (not hovering out of it).
    assert region_task(bridge) is None
    assert bridge.in_fleet and bridge.mgg.leave.state is False
    assert explorer.active


def test_an_old_completion_awaited_across_the_region_start_is_not_its_completion(
    drone_module, sim_module, monkeypatch
):
    """Review r3 finding 1, the reviewer's sequence: scouting completes under
    the old bounds; its empty path arrives while the region task is
    starting, its status later. Exploration must not be started while that
    status is awaited: a start would let MGG plan under the region (its
    new path delayed), and the old `complete`, stamped at the same instant
    as the start, would then pass as the region's."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module), auto=False)
    explorer, status, empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.start()  # scouting, at 1 s
    bridge.mgg.sim.plan()  # planned under the old configuration
    bridge.flight_command("explore_region", goal=HERE)  # starting
    bridge.node.get_clock().now().nanoseconds = 2_000_000_000
    empty_path(stamp_s=2)  # the old completion's path
    assert explorer.end_state().awaiting_terminal
    for view in (bridge.mgg.leave, bridge.mgg.region, bridge.mgg.target):
        view.deliver()
    clock[0] += 0.2
    bridge._flight_tick()  # MGG holds the region: running
    assert bridge._region.phase == drone_module.RUNNING
    if explorer.start_client.call_async.call_count > 1:
        bridge.mgg.sim.plan()  # a start let MGG plan under the region
    status("complete", stamp_s=2)  # the old completion's status, late

    def ticks(count):
        for _ in range(count):
            clock[0] += 0.2
            bridge._flight_tick()
            while bridge.mgg.sim.pending:  # MGG applies what it is asked
                bridge.mgg.sim.deliver()

    ticks(5)
    assert region_task(bridge) == "explore_region"
    assert bridge._region.phase == drone_module.RUNNING
    assert not explorer.active  # judged first: stale, waiting to be sure
    ticks(10)  # past COMPLETION_CATCH_UP_S: exploring again
    assert region_task(bridge) == "explore_region" and explorer.active
    bridge._call_leave_fleet.assert_called_once_with(True)


def test_a_terminal_status_that_never_comes_is_dropped_before_starting(
    drone_module, sim_module, monkeypatch
):
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.start()
    empty_path(stamp_s=2)  # MGG's status never follows
    bridge.flight_command("explore_region", goal=HERE)
    started = []
    while not explorer.active and clock[0] < 1020.0:
        clock[0] += 0.2
        bridge._flight_tick()
        started.append(clock[0])
    assert explorer.active and region_task(bridge) == "explore_region"
    assert clock[0] - 1000.0 == pytest.approx(
        drone_module.TERMINAL_STATUS_WAIT_S, abs=0.5
    )


def test_a_resumed_scouting_start_also_waits_for_an_awaited_terminal(
    drone_module, sim_module, monkeypatch
):
    """Every start goes through the retry pump, which holds it while a
    terminal status is awaited, then starts once it has come."""
    from adapters.flight_supervisor import StartExploration

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, empty_path = real_exploration(bridge)
    bridge.exploration = explorer
    explorer.start()
    empty_path(stamp_s=2)
    bridge._apply([StartExploration()])
    for _ in range(5):
        clock[0] += 0.2
        bridge._flight_tick()
    assert not explorer.active and explorer.end_state().awaiting_terminal
    status("complete", stamp_s=2)
    for _ in range(3):
        clock[0] += 0.2
        bridge._flight_tick()
    assert explorer.active


def test_a_restart_between_confirmation_and_identity_cannot_lend_its_generation(
    drone_module, sim_module, monkeypatch
):
    """Review r3 finding 3: planner A is seen holding the region and target;
    right then MGG restarts as B (no region, no target). The task's applied
    generation must be A's, from the same observation, not B's: B's plans
    under its defaults then complete nothing."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, _path = real_exploration(bridge)
    bridge.exploration = explorer
    held = bridge._region_held
    restarted = []

    def held_then_restart(*args, **kwargs):
        result = held(*args, **kwargs)
        if result and not restarted:
            restarted.append(True)
            bridge.mgg.sim.auto = False  # B does not get the region yet
            bridge.mgg.sim.restart()
        return result

    monkeypatch.setattr(bridge, "_region_held", held_then_restart)
    bridge.flight_command("explore_region", goal=HERE)
    assert restarted and bridge._region.phase == drone_module.RUNNING
    b = bridge.mgg.sim.incarnation
    assert bridge._region.applied[0] != b
    bridge.mgg.sim.plan()  # B plans under its defaults
    status("complete", stamp_s=2)
    for _ in range(5):
        clock[0] += 0.2
        bridge._flight_tick()
    assert region_task(bridge) == "explore_region"
    assert bridge._region.phase == drone_module.RUNNING


def test_a_completion_published_before_the_regions_start_cannot_count(
    drone_module, sim_module, monkeypatch
):
    """MGG review r0 §2: PCI's `complete` at generation G-1, stamped at the
    very instant the adapter starts the region's exploration (equal
    simulation timestamps), is delivered after MGG's first answer under the
    region has raised last_plan_generation past G. It was not published
    after the start: it does not count, and exploration starts again."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, status, _path = real_exploration(bridge)
    bridge.exploration = explorer
    bridge.flight_command("explore_region", goal=HERE)  # started at 1 s
    assert explorer.active
    bridge.mgg.sim.plan()  # the first answer under the region
    status("complete", stamp_s=1)  # the older answer's, delivered late
    for _ in range(5):
        clock[0] += 0.2
        bridge._flight_tick()
    assert region_task(bridge) == "explore_region"
    assert bridge._region.phase == drone_module.RUNNING
    assert explorer.active  # exploring the region again
    bridge._call_leave_fleet.assert_called_once_with(True)


def test_a_task_repeating_the_region_mgg_holds_needs_a_new_plan(
    drone_module, sim_module, monkeypatch
):
    """MGG review r0 §2: MGG still holds the very region and target a new
    task asks for (an earlier task's, never seen cleared), and its latest
    plan used them. Setting them again changes nothing, so the generation
    would stay that plan's: the region is cleared first and set again, and
    only a plan after that counts."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    sim = bridge.mgg.sim
    sim.state["region"] = (True, (5.0, -5.0, -8.7), (15.0, 5.0, 3.3))
    sim.state["target"] = (10.0, 0.0, 1.3)
    sim.generation += 1
    sim._announce()
    sim.plan()  # the earlier task's plan, under this very region
    before = sim.generation
    bridge.exploration.start()  # scouting
    bridge.flight_command("explore_region", goal=HERE)
    for _ in range(3):
        clock[0] += 0.2
        bridge._flight_tick()
    assert bridge._region.phase == drone_module.RUNNING
    assert bridge._region.applied[1] > before
    assert sim.state["region"] == (True, (5.0, -5.0, -8.7), (15.0, 5.0, 3.3))
    bridge.exploration.finish("complete")  # no plan since the region was set
    for _ in range(15):  # stale after 2 s: exploring again
        clock[0] += 0.2
        bridge._flight_tick()
    assert region_task(bridge) == "explore_region"
    assert bridge.exploration.active
    sim.plan()  # a plan under the region set again
    bridge.exploration.finish("complete")
    for _ in range(15):
        clock[0] += 0.2
        bridge._flight_tick()
    assert region_task(bridge) is None and bridge.mgg.leave.state is False


def test_a_start_that_mgg_ends_before_the_pump_looks_is_not_retried(
    drone_module, sim_module, monkeypatch
):
    """MGG may end a session on the ROS thread between the start and the
    retry pump's look at it: the end is recorded, and the start is not taken
    for refused (which would start exploration over and over)."""
    from adapters.flight_supervisor import StartExploration

    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    exploration = bridge.exploration
    real_start = exploration.start

    def start_and_end_at_once():
        real_start()
        exploration.finish("complete")

    exploration.start = start_and_end_at_once
    bridge._apply([StartExploration()])
    for _ in range(40):
        clock[0] += 0.2
        bridge._flight_tick()
    assert exploration.starts == 1 and bridge._start_retry is None


def fake_camera_hit(monkeypatch, sim_module, bridge, x, y, height):
    """Only the depth sample is faked: the runtime's `_depth_hit` still reads
    the pose and hands it to the drone. The level-camera projection returns
    (x, y) and records each pose it projects from."""
    from types import SimpleNamespace

    projected_from = []
    bridge._camera_depth = SimpleNamespace(header=None)
    bridge._camera_info = SimpleNamespace()
    bridge.camera_x = 0.0
    bridge.camera_z = 0.0
    monkeypatch.setattr(
        sim_module,
        "point_for_depth_image",
        lambda *args, **kwargs: (0.0, bridge.base_height - height, 1.0),
    )

    def project(point, pose, camera_x, camera_z):
        projected_from.append(dict(pose))
        return {"x": x, "y": y}

    monkeypatch.setattr(sim_module, "camera_point_to_map", project)
    return projected_from


def test_a_camera_hit_reports_its_navigation_frame_height(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    fake_camera_hit(monkeypatch, sim_module, bridge, 5.0, 0.0, -3.0)
    position, reason = bridge._depth_hit((0, 0, 1, 1), None, with_height=True)
    assert reason is None
    # base_link at 1.3, floor reference at 1.175, hit 3 m below that.
    assert position["z"] == pytest.approx(1.3 - 0.125 - 3.0)


@pytest.mark.parametrize(
    "hit_z,ground_z,ceiling,expected_z,surface,refusal",
    [
        (0.6, 0.0, None, 1.075, "side", None),  # lower wall
        (0.0, 0.0, None, 1.075, "top", None),  # wall's foot
        (-4.0, -4.0, None, -2.925, "top", None),  # pit bottom
        (3.0, 0.0, (4.75, 0.0, 2.0), 1.725, "side", None),  # roof at footprint edge
        (3.0, 0.0, (4.75, 0.0, 1.2), None, "side", "no_safe_height"),
        (0.6, None, None, None, "side", "no_safe_height"),
        (1.8, 0.0, None, 1.525, "side", None),  # roof seen only by depth
        (1.31, 0.0, None, None, "side", "no_safe_height"),
    ],
)
def test_drone_map_camera_goals_through_the_projection_path(
    drone_module,
    sim_module,
    monkeypatch,
    hit_z,
    ground_z,
    ceiling,
    expected_z,
    surface,
    refusal,
):
    """The real map -> adapter projection -> server endpoint -> objective path.

    Only the camera depth sample and command socket are simulated. A ceiling
    cell centred at x=4.7 is outside the goal centre but inside its footprint.
    """
    import asyncio
    import json
    from swarmdeck_server.api import pixel_projection, state, teleop_routes
    from swarmdeck_server.fleet.registry import Registry

    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    if ground_z is not None:
        bridge.ground.add_points(plane(ground_z, 3.5, 5.5, -1, 1), (0, 0, 1.3))
    if ceiling:
        bridge.obstacles.add_points([ceiling], (0, 0, 1.3))
    fake_camera_hit(monkeypatch, sim_module, bridge, 5.0, 0.0, hit_z - 1.175)
    messages = []
    projected = []

    class Socket:
        async def send_json(self, message):
            messages.append(message)
            if message["type"] == "project_pixel":
                point, reason = bridge._depth_hit((0, 0, 1, 1), with_height=True)
                projected.append(point)
                pixel_projection.resolve_pixel_projection(
                    {
                        "robot_id": "robot_4",
                        "request_id": message["request_id"],
                        "point": point,
                        "reason": reason,
                    }
                )

    registry = Registry()
    registry.hello(
        {
            "robot_id": "robot_4",
            "coordinate_frame": "merged",
            "capabilities": ["navigate", "plan_objective", "project_pixel", "flight"],
        },
        Socket(),
    )
    # Deliberately newer/different telemetry: the server must not recompute XY.
    registry.robots["robot_4"].pose = {"x": 1, "y": 2, "z": 1.4, "yaw": 0.5}
    monkeypatch.setattr(state, "registry", registry)
    monkeypatch.setattr(teleop_routes, "navigation_goal_refusal", lambda rid: None)
    monkeypatch.setattr(state.events, "log", lambda *args, **kwargs: None)

    class Request:
        async def json(self):
            return {"u": 0.5, "v": 0.5}

    response = asyncio.run(teleop_routes.post_robot_camera_goal("robot_4", Request()))
    assert projected[0]["surface"] == surface
    if refusal:
        assert response.status_code == 422
        assert json.loads(response.body) == {
            "error": "No safe height there",
            "reason": refusal,
        }
        assert [m["type"] for m in messages] == ["project_pixel"]
    else:
        assert response["ok"] is True
        goal = messages[-1]["goal"]
        assert goal == pytest.approx(
            {"x": 4.446, "y": 0.0, "z": expected_z, "yaw": 0.0}
        )
        assert messages[-1]["type"] == "plan_objective"


@pytest.mark.parametrize(
    "hit_z,surface", [(0.15, "top"), (0.151, "side"), (-0.15, "top"), (-0.151, "side")]
)
def test_drone_camera_hit_surface_uses_the_map_top_tolerance(
    drone_module,
    sim_module,
    monkeypatch,
    hit_z,
    surface,
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    bridge.ground.add_points([[5, 0, 0]], (0, 0, 1.3))
    fake_camera_hit(monkeypatch, sim_module, bridge, 5, 0, hit_z - 1.175)
    point, _ = bridge._depth_hit((0, 0, 1, 1), with_height=True)
    assert point["surface"] == surface


@pytest.mark.parametrize("hit_x,refused", [(0.553, True), (0.554, False), (0.6, False)])
def test_drone_camera_backoff_refuses_only_when_there_is_no_room(
    drone_module,
    sim_module,
    monkeypatch,
    hit_x,
    refused,
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    bridge._level_ground = 0.0
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    fake_camera_hit(monkeypatch, sim_module, bridge, hit_x, 0, 0.125)
    point, _ = bridge._depth_hit((0, 0, 1, 1), with_height=True)
    if refused:
        assert point["camera_goal_reason"] == "too_close"
        assert "camera_goal" not in point
    else:
        assert point["camera_goal"]["x"] == pytest.approx(hit_x - 0.554)


def lower_wall(angle_deg, top=0.95):
    """Lidar returns off a wall through (5, 0) up to `top`, turned
    `angle_deg` from facing a drone at the origin head-on."""
    angle = math.radians(angle_deg)
    along = np.arange(-3.0, 3.0, 0.05)
    points = []
    for depth in (0.05, 0.15):  # the wall's two faces, 0.2 m thick
        for z in np.arange(0.0, top + 1e-9, 0.05):
            points.append(
                np.column_stack(
                    [
                        5.0 + depth * math.cos(angle) - along * math.sin(angle),
                        depth * math.sin(angle) + along * math.cos(angle),
                        np.full(along.size, z),
                    ]
                )
            )
    return np.vstack(points)


@pytest.mark.parametrize(
    "angle_deg,refusal",
    [
        (0.0, None),  # head-on: the backed-off goal clears the wall's cells
        (60.0, "too_close"),  # at an angle: the goal sits beside the wall
    ],
)
def test_drone_camera_goal_at_a_lidar_seen_lower_wall(
    drone_module, sim_module, monkeypatch, angle_deg, refusal
):
    """A lower wall the lidar has seen: its cells reach down to the floor.
    A goal beside such a wall is too close to it, not short of a safe
    height under a ceiling."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge.ground.add_points(plane(0.0, 3.5, 5.5, -1, 1), (0, 0, 1.3))
    wall = lower_wall(angle_deg)
    bridge.ground.add_points(wall, (0, 0, 1.3))
    bridge.obstacles.add_points(wall, (0, 0, 1.3))
    fake_camera_hit(monkeypatch, sim_module, bridge, 5.0, 0.0, 0.6 - 1.175)
    point, reason = bridge._depth_hit((0, 0, 1, 1), with_height=True)
    assert reason is None and point["surface"] == "side"
    if refusal:
        assert point["camera_goal_reason"] == refusal
        assert "camera_goal" not in point
    else:
        assert point["camera_goal"] == pytest.approx(
            {"x": 4.446, "y": 0.0, "z": 1.075, "yaw": 0.0}
        )


def camera_goal_through_the_adapter_session(
    bridge, sim_module, monkeypatch, *, before_objective=None
):
    """Click the camera: the real server endpoint, the adapter's session,
    projection and objective handling. Only the depth sample is faked.
    Returns the endpoint's response, the command types the server sent, and
    the objectives the planner claimed."""
    import asyncio

    from adapters.session import dispatch_command
    from swarmdeck_server.api import pixel_projection, state, teleop_routes
    from swarmdeck_server.fleet.registry import Registry

    claims = []
    bridge.objective_planner = MagicMock(
        frame=None,
        claim_objective=lambda *args, **kwargs: claims.append(args),
        execute_claimed=lambda owned: claims.append(owned),
    )
    fake_camera_hit(monkeypatch, sim_module, bridge, 3.0, 0.0, 0.0)
    bridge._pixel_projection_lock = threading.Lock()
    bridge._pixel_projections_in_flight = 0
    bridge._depth_is_fresh = lambda: True
    sent = []

    async def to_server(message):
        if message["type"] == "command_result":
            await registry.command_result(bridge.id, message)
        else:
            pixel_projection.resolve_pixel_projection(message)

    class Socket:
        async def send_json(self, message):
            sent.append(message["type"])
            if message["type"] == "plan_objective" and before_objective:
                before_objective()
            loop = asyncio.get_running_loop()
            await dispatch_command(bridge, message, loop, to_server)

    registry = Registry()
    registry.hello(
        {
            "robot_id": "robot_4",
            "coordinate_frame": "merged",
            "capabilities": ["navigate", "plan_objective", "project_pixel", "flight"],
        },
        Socket(),
    )
    monkeypatch.setattr(state, "registry", registry)
    monkeypatch.setattr(teleop_routes, "navigation_goal_refusal", lambda rid: None)
    monkeypatch.setattr(state.events, "log", lambda *args, **kwargs: None)

    class Request:
        async def json(self):
            return {"u": 0.5, "v": 0.5}

    response = asyncio.run(teleop_routes.post_robot_camera_goal("robot_4", Request()))
    return response, sent, claims


@pytest.mark.parametrize("known_ground", [True, False])
def test_a_landed_drones_camera_goal_is_refused_as_not_flying(
    drone_module, sim_module, monkeypatch, known_ground
):
    """Refused before any goal is computed: a drone that has never flown has
    no ground to place one over, and must not read "No safe height there"."""
    import json

    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge.base_height = 0.125
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 0.125, "yaw": 0.0}
    bridge._level_ground = 0.0 if known_ground else None
    assert bridge.supervisor.takeoff_ground_z is None
    response, sent, claims = camera_goal_through_the_adapter_session(
        bridge, sim_module, monkeypatch
    )
    assert response.status_code == 422
    assert json.loads(response.body) == {
        "error": "Landed: take off first",
        "reason": "not_flying",
    }
    assert sent == ["project_pixel"] and claims == []


def test_a_never_flown_drone_taking_off_refuses_a_camera_goal_as_busy(
    drone_module, sim_module, monkeypatch
):
    import json

    from adapters.flight_state import TAKING_OFF

    bridge = make_bridge(drone_module, sim_module, state=TAKING_OFF)
    bridge.base_height = 0.125
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 0.4, "yaw": 0.0}
    assert bridge._level_ground is None
    response, sent, claims = camera_goal_through_the_adapter_session(
        bridge, sim_module, monkeypatch
    )
    assert response.status_code == 422
    assert json.loads(response.body) == {
        "error": "The drone is taking off",
        "reason": "busy",
    }
    assert sent == ["project_pixel"] and claims == []


def test_a_drone_landing_after_its_camera_goal_raises_a_readable_alert(
    drone_module, sim_module, monkeypatch
):
    """The UI's and the projection's view of the flight can both be stale:
    a drone that lands between the projection and the objective refuses the
    objective itself, and the operator reads why in its flight alert."""
    import asyncio

    from swarmdeck_server.api import state

    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._level_ground = 0.0

    def lands():
        bridge.supervisor._machine.state = LANDED
        bridge._last_landed_clear = None

    response, sent, claims = camera_goal_through_the_adapter_session(
        bridge, sim_module, monkeypatch, before_objective=lands
    )
    # The server handed the drone the goal; the drone itself refused it.
    assert response["ok"] is True
    assert sent == ["project_pixel", "plan_objective"]
    assert claims == []
    alerts = bridge.state()["flight"]["alerts"]
    assert {
        "code": "objective_refused",
        "level": "warn",
        "message": LANDED_REASON,
    } in alerts

    raised = []

    async def raise_alert(alert_id, level, kind, message, robot_id=None, detail=None):
        raised.append((alert_id, level, kind, message, robot_id))

    monkeypatch.setattr(state, "raise_alert", raise_alert)
    monkeypatch.setattr(state, "_flight_alerts", {})
    robot = state.registry.robots["robot_4"]
    robot.flight = {"alerts": alerts}
    asyncio.run(state.sync_flight_alerts(robot))
    assert (
        "flight_robot_4_objective_refused",
        "warn",
        "flight",
        "the drone is landed; take off first",
        "robot_4",
    ) in raised


def test_a_drone_camera_goal_uses_the_pose_its_hit_was_projected_from(
    drone_module, sim_module, monkeypatch
):
    """One pose snapshot: the height, surface and back-off come from the pose
    the runtime projected the hit with, not from a second, newer read."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    bridge._level_ground = 0.0
    poses = iter(
        [
            {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "z": 1.8, "yaw": 0.0},
        ]
    )
    reads = []

    def map_pose():
        reads.append(next(poses))
        return reads[-1]

    bridge.map_pose = map_pose
    projected_from = fake_camera_hit(monkeypatch, sim_module, bridge, 5.0, 0.0, 0.0)
    point, reason = bridge._depth_hit((0, 0, 1, 1), with_height=True)
    assert reason is None
    assert len(reads) == 1 and projected_from == reads
    # Floor reference 1.3 - 0.125; the hit lies on it.
    assert point["z"] == pytest.approx(1.175)
    assert point["camera_goal"]["x"] == pytest.approx(5.0 - 0.554)


@pytest.mark.parametrize("owner", ["automatic", "operator"])
def test_an_automatic_retry_is_fenced_by_its_own_epoch(
    drone_module, sim_module, monkeypatch, owner
):
    """Review r7 I1 ruling: the retry carries its origin and epoch, fenced
    with or without a restart marker; an operator-owned retry is not."""
    clock, bridge, explorer = holding_rig(drone_module, sim_module, monkeypatch)
    bridge._blocked_restart = None
    epoch = bridge.operator_epoch if owner == "automatic" else None
    bridge._start_retry = (clock[0], 0.5, epoch)
    bridge.note_operator_command("plan_objective")
    starts = explorer.start_client.call_async.call_count
    bridge._pump_start(clock[0])
    started = explorer.start_client.call_async.call_count - starts
    assert started == (0 if owner == "automatic" else 1)
    if owner == "automatic":
        assert bridge._start_retry is None


def test_a_stale_restart_marker_never_drops_an_operator_start(
    drone_module, sim_module, monkeypatch
):
    """Review r8 M1: an automatic restart pending (exploration inactive),
    the operator's Explore here; its region start (owner None) was dropped
    by the old marker's fence, and the task rolled back 5 s later. The
    marker fences automatic retries only, and an operator-owned start
    retires it."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    explorer, _status, _path = real_exploration(bridge)
    bridge.exploration = explorer
    bridge._blocked_restart = (clock[0] + 20.0, explorer.end_state().ended, 0)
    operator(
        bridge, {"type": "flight_command", "action": "explore_region", "goal": HERE}
    )
    assert bridge.operator_epoch != 0  # the marker is stale
    for _ in range(40):  # 8 s, past the region's 5 s rollback
        clock[0] += 0.2
        bridge._flight_tick()
    assert explorer.active
    assert region_task(bridge) == "explore_region"
    assert bridge._blocked_restart is None


def test_an_operator_owned_retry_starts_despite_a_stale_marker(
    drone_module, sim_module, monkeypatch
):
    clock, bridge, explorer = holding_rig(drone_module, sim_module, monkeypatch)
    bridge._blocked_restart = (clock[0] + 20.0, explorer.end_state().ended, 0)
    bridge.note_operator_command("flight_command", True)
    bridge._start_retry = (clock[0], 0.5, None)
    starts = explorer.start_client.call_async.call_count
    bridge._pump_start(clock[0])
    assert explorer.start_client.call_async.call_count == starts + 1
    assert bridge._blocked_restart is None


@pytest.mark.parametrize(
    "clearance,refused", [(0.349, True), (0.353, True), (0.355, False), (0.36, False)]
)
def test_final_clearance_boundary_is_the_footprint_budget(
    drone_module, sim_module, clearance, refused
):
    """A scouting route's last goal, where the drone hovers, is refused
    inside the footprint budget (lane drone-door; it was EGO's inflation
    plus its executing tolerance, 0.35 m)."""
    bridge = make_bridge(drone_module, sim_module)
    assert bridge.flight_config.footprint_radius_m == 0.354
    bridge.obstacles.add_points(
        [(x, 2.11, 1.31) for x in np.arange(0, 10, 0.1)], (1, 2, 1.3)
    )
    bridge.follow_path(
        scouting_route((1.1, 2.1 - clearance, 1.3), (9.1, 2.1 - clearance, 1.3)), 0
    )
    assert (bridge.nav_status == "failed") == refused


@pytest.mark.parametrize(
    "objective,refused",
    [("explore", True), ("navigate", False), ("return_home", False)],
)
def test_wall_hugging_endpoint_is_refused_only_for_scouting(
    drone_module, sim_module, objective, refused
):
    from adapters.exploration import is_unflown_route_refusal

    bridge = make_bridge(drone_module, sim_module)
    bridge._objectives[0] = objective
    # Entire route parallels a seen wall, 0.1m away: pullback cannot help.
    bridge.obstacles.add_points(
        [(x, 2.11, 1.31) for x in np.arange(0, 10, 0.1)], (1, 2, 1.3)
    )
    bridge.follow_path(plan(), 0)
    assert (bridge.nav_status == "failed") == refused
    if refused:
        assert is_unflown_route_refusal(bridge._nav_failure_reason)
        bridge._send_ego_goal.assert_not_called()
        assert bridge.flight_counters()["clearance_refusals"] == 1
    else:
        bridge._send_ego_goal.assert_called_once()


@pytest.mark.parametrize(
    "reason",
    [
        "trajectory failed: EGO-Planner found no collision-free trajectory for 3 s; replanning",
        "no progress along the route: the drone came no closer than 2 m to its EGO goal for 20 s; replanning",
    ],
)
def test_first_sortie_planning_failures_feed_actual_ego_target_back(
    drone_module, sim_module, monkeypatch, reason
):
    bridge = make_bridge(drone_module, sim_module)
    pads = MagicMock()
    monkeypatch.setattr(drone_module, "shared_scouting_exclusions", lambda _: pads)
    generation = bridge.follow_path(plan())
    target = bridge._goal_handle.target()
    assert target != (9.0, 2.0, 1.3)  # failed intermediate, not original MGG endpoint
    bridge._finish_route("failed", generation, reason)
    pads.record_failed_site.assert_called_once_with(target, 0.75, "robot_4/odom", 60.0)


def test_flight_counters_keep_one_route_snapshot_during_completion(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)

    class CompletingRoute(EgoRoute):
        def target(self):
            bridge._goal_handle = None
            return super().target()

    bridge._goal_handle = CompletingRoute([(1.0, 2.0, 3.0)], "robot_4/odom", 0.0)
    assert bridge.flight_counters()["ego_endpoint"] == {
        "point": (1.0, 2.0, 3.0),
        "frame_id": "robot_4/odom",
        "final": True,
    }


@pytest.mark.parametrize("kind", ["normal", "handshake"])
def test_resend_counters_distinguish_budget_and_handshake(
    drone_module, sim_module, monkeypatch, kind
):
    """A new EGO session resends nothing (lane ego-health): the route is
    dropped and its objective planned afresh (ego_restarts counts it)."""
    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    bridge._ego_state = "SEQUENTIAL_START" if kind == "handshake" else "WAIT_TARGET"
    bridge._ego_tick()
    clock[0] += 3.1
    bridge._ego_tick()
    counters = bridge.flight_counters()
    assert counters["ego_resends"] == int(kind == "normal")
    assert counters["ego_handshake_resends"] == int(kind == "handshake")
    assert "ego_session_resends" not in counters
    warnings = " ".join(
        str(c.args[0]) for c in bridge.node.get_logger().warn.call_args_list
    )
    assert "(0 of 3)" not in warnings
    assert ("(1 of 3)" in warnings) == (kind == "normal")


@pytest.mark.parametrize("objective", ["explore", "navigate", "return_home"])
def test_last_ego_event_identifies_its_objective(drone_module, sim_module, objective):
    bridge = make_bridge(drone_module, sim_module)
    bridge._objectives[0] = objective
    bridge.follow_path(plan(), 0)
    bridge.map_pose = lambda: {"x": 4.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    assert bridge.flight_counters()["last_ego_event"]["objective"] == objective


def test_clearance_refusal_records_adjusted_endpoint_disc_and_cell_height(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    exclusions = MagicMock()
    monkeypatch.setattr(
        drone_module, "shared_scouting_exclusions", lambda _: exclusions
    )
    # A low ceiling in the current slab, not a change to the admission rule.
    bridge.obstacles.add_points(
        [(x, 2.11, 1.71) for x in np.arange(0, 10, 0.1)], (1, 2, 1.3)
    )
    bridge.follow_path(plan(), 0)
    assert bridge.nav_status == "failed"
    exclusions.record_failed_site.assert_called_once_with(
        (9.0, 2.0, 1.3), 0.75, "robot_4/odom", 60.0
    )
    assert "nearest_cell_xy_m=0.141" in bridge._nav_failure_reason
    assert "nearest_cell_dz_m=+0.400" in bridge._nav_failure_reason


def test_scouting_send_logs_the_nearest_slab_cells_xy_and_dz(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    legacy_link(bridge)
    bridge.obstacles.add_points([(5.11, 3.11, 1.71)], (1, 2, 1.3))
    bridge.follow_path(plan(), 0)
    messages = " ".join(
        str(c.args[0]) for c in bridge.node.get_logger().info.call_args_list
    )
    assert "nearest_cell_xy_m=1.105" in messages
    assert "nearest_cell_dz_m=+0.400" in messages


def test_scouting_success_clears_failed_site_discs_at_bridge(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    exclusions = MagicMock()
    monkeypatch.setattr(
        drone_module, "shared_scouting_exclusions", lambda _: exclusions
    )
    bridge._record_failed_site((9.0, 2.0, 1.3), 0.75, "robot_4/odom")
    generation = bridge.follow_path(plan())
    bridge.map_pose = lambda: {"x": 2.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._odom_at = time.monotonic()
    bridge._finish_route("succeeded", generation)
    exclusions.clear_failed_sites.assert_called_once_with()


# Lane ego-health (diag-drone7, run drone-r5): EGO-Planner was OOM-killed at
# sim 264 and never came back; the adapter retried exploration 3 times and
# the way home 40 times over 290 s, all for nothing. Operator policy: EGO is
# respawned; while it is down the retries pause; if it is not back within
# fleet.drone.ego_down_land_s (20 s) the drone lands at the nearest safe
# site; back before that, the objective resumes from a fresh plan.


class EgoPausedExploration:
    """Exploration as the bridge reads and stops it."""

    def __init__(self, active=True):
        self.active = active
        self.status = "exploring" if active else "idle"
        self.reason = None
        self.ended = 0
        self.coordinator = None

    def end_state(self):
        from adapters.exploration import ExplorationEnds

        return ExplorationEnds(self.active, False, self.ended, None)

    def stop(self, status="stopped", **_kwargs):
        if self.active:
            self.active = False
            self.ended += 1
        self.status = status

    def controller_accepted(self, _generation):
        pass

    def controller_finished(self):
        pass


EGO_LISTED = [("ego_planner", "/robot_4/ego"), ("traj_server", "/robot_4/ego")]


def ego_rig(drone_module, sim_module, monkeypatch, state=FLYING, config=None):
    """A drone bridge watching EGO's health on a fake clock, EGO's node in
    the ROS graph."""
    from adapters.ego_health import EgoHealth

    clock = fake_clock(monkeypatch, drone_module)
    bridge = make_bridge(drone_module, sim_module, state=state)
    if config is not None:
        battery = DroneBattery(config.battery, config.cruise_mps)
        bridge.flight_config, bridge.battery_model = config, battery
        bridge.supervisor = FlightSupervisor(config, battery, clock[0])
        bridge.supervisor._machine.state = state
    bridge.supervisor._last_now = clock[0]
    bridge.ego_health = EgoHealth(clock[0])
    bridge.node.get_node_names_and_namespaces.return_value = list(EGO_LISTED)
    bridge._request_start = MagicMock()
    return clock, bridge


def run_timers(clock, bridge, seconds, beat=None, dt=0.2, period=1.0):
    """The bridge's timers for `seconds`; EGO's state heartbeat `beat` on
    `planning/fsm_state` every `period`, or none."""
    end = clock[0] + seconds
    next_beat = clock[0] + period
    while clock[0] < end - 1e-9:
        clock[0] += dt
        bridge._odom_at = clock[0]
        if beat is not None and clock[0] >= next_beat - 1e-9:
            bridge._on_ego_state(SimpleNamespace(data=beat))
            next_beat += period
        bridge._ego_tick()
        bridge._flight_tick()


def alert_codes(bridge):
    return {a.code: a for a in bridge.supervisor.alerts()}


def test_ego_death_pauses_exploration_and_a_respawn_within_the_grace_resumes_it(
    drone_module, sim_module, monkeypatch
):
    from adapters.ego_health import EGO_HEARTBEAT_TIMEOUT_S

    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    bridge.exploration = EgoPausedExploration()
    run_timers(clock, bridge, 3.0, beat="EXEC_TRAJ")
    bridge.follow_path(plan())
    goals = bridge._send_ego_goal.call_count
    run_timers(clock, bridge, 3.0, beat="EXEC_TRAJ")
    assert "ego_down" not in alert_codes(bridge)
    # Killed: the heartbeat stops and the node leaves the graph.
    bridge.node.get_node_names_and_namespaces.return_value = [EGO_LISTED[1]]
    run_timers(clock, bridge, EGO_HEARTBEAT_TIMEOUT_S + 0.4)
    alert = alert_codes(bridge)["ego_down"]
    assert alert.level == "critical" and "left the ROS graph" in alert.message
    assert bridge._goal_handle is None and bridge.nav_status == "idle"
    assert not bridge.exploration.active
    bridge._publish_ego_cancel.assert_called()
    assert bridge._publish_source.call_args.args[0] == drone_module.SOURCE_ADAPTER
    assert "trajectory planner" in bridge.exploration_refusal()
    run_timers(clock, bridge, 8.0)
    bridge._request_start.assert_not_called()
    assert bridge.supervisor.state == FLYING
    # Respawned: a new process, in INIT, then waiting for a target.
    bridge.node.get_node_names_and_namespaces.return_value = list(EGO_LISTED)
    bridge._on_ego_state(SimpleNamespace(data="INIT"))
    run_timers(clock, bridge, 3.0, beat="WAIT_TARGET")
    bridge._request_start.assert_called_once()
    codes = alert_codes(bridge)
    assert "ego_down" not in codes and "resuming exploration" in (
        codes["ego_recovered"].message
    )
    assert bridge.exploration_refusal() is None
    # The dead EGO's goal is never sent again: exploration plans afresh.
    assert bridge._send_ego_goal.call_count == goals


def test_ego_never_back_lands_at_a_safe_site_after_the_grace_without_retrying_home(
    drone_module, sim_module, monkeypatch
):
    from adapters.ego_health import EGO_HEARTBEAT_TIMEOUT_S

    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch, state=RETURNING)
    see(bridge, hangar_corner())
    bridge.map_pose = lambda: {"x": 5.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    applied = []
    apply = bridge._apply

    def record(actions):
        applied.extend(actions)
        apply([a for a in actions if not isinstance(a, drone_module.FlyHome)])

    bridge._apply = record
    run_timers(clock, bridge, 2.0, beat="EXEC_TRAJ")
    sup = bridge.supervisor
    inputs = bridge._flight_inputs(clock[0])
    sup.route_finished(inputs, "return_home", False, None)
    sup.route_finished(inputs, "return_home", False, None)  # a retry pending
    bridge.node.get_node_names_and_namespaces.return_value = []
    run_timers(clock, bridge, EGO_HEARTBEAT_TIMEOUT_S + 0.2)
    assert "ego_down" in alert_codes(bridge)
    applied.clear()
    run_timers(clock, bridge, sup.config.ego_down_land_s - 0.6)
    assert sup.state == RETURNING
    assert not [a for a in applied if isinstance(a, drone_module.FlyHome)]
    run_timers(clock, bridge, 1.0)
    assert sup.state == LANDING
    assert math.hypot(sup._landing_site[0] - 5.0, sup._landing_site[1]) <= 0.2
    alert = alert_codes(bridge)["landing_away"]
    assert "trajectory planner down" in alert.message.lower()
    assert not [a for a in applied if isinstance(a, drone_module.FlyHome)]


def test_an_ego_down_landing_keeps_off_another_robots_pad(
    drone_module, sim_module, monkeypatch
):
    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    see(bridge, hangar_corner())
    bridge.map_pose = lambda: {"x": 5.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    foreign_pads(bridge, (5.0, 0.0, 0.0, 2.1))
    bridge.node.get_node_names_and_namespaces.return_value = []
    run_timers(clock, bridge, 26.0)
    sup = bridge.supervisor
    assert sup.state == LANDING
    assert math.hypot(sup._landing_site[0] - 5.0, sup._landing_site[1]) > 2.1


def test_a_stalled_ego_whose_node_stays_listed_pauses_until_its_heartbeat_returns(
    drone_module, sim_module, monkeypatch
):
    """Run drone-r5's first 32 s: EGO hung in replan 8399, its node still
    up. Its heartbeat comes from its planning thread: a stall is a silence
    with the node listed; the same session's heartbeat back ends it."""
    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    bridge.exploration = EgoPausedExploration()
    run_timers(clock, bridge, 3.0, beat="EXEC_TRAJ")
    bridge.follow_path(plan())
    run_timers(clock, bridge, 7.0)
    alert = alert_codes(bridge)["ego_down"]
    assert "stalled" in alert.message
    assert bridge._goal_handle is None and not bridge.exploration.active
    run_timers(clock, bridge, 3.0, beat="REPLAN_TRAJ")
    bridge._request_start.assert_called_once()
    assert "ego_down" not in alert_codes(bridge)
    assert bridge.flight_counters()["ego_restarts"] == 0


def test_an_idle_ego_waiting_for_a_target_raises_nothing(
    drone_module, sim_module, monkeypatch
):
    """No false positive: hovering with no goal, EGO stays in WAIT_TARGET
    and its state never changes; its heartbeat (at most 1.25 s apart) is
    what says it is alive. Its node is not even looked up."""
    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    run_timers(clock, bridge, 120.0, beat="WAIT_TARGET", period=1.25)
    assert not bridge.supervisor.ego_down
    assert not {"ego_down", "ego_recovered"} & set(alert_codes(bridge))
    bridge.node.get_node_names_and_namespaces.assert_not_called()


def test_a_blocked_exploration_hold_is_paused_while_ego_is_down(
    drone_module, sim_module, monkeypatch
):
    """The blocked-exploration retries do not run while EGO is down, and
    a block met then is not one of them; back, exploration resumes."""
    from adapters.drone_blocked import BLOCKED_HOLD_S

    clock, bridge = ego_rig(
        drone_module, sim_module, monkeypatch, config=DroneConfig(ego_down_land_s=120.0)
    )
    bridge.exploration = blocked_exploration()
    run_timers(clock, bridge, 2.0, beat="WAIT_TARGET")
    assert "exploration_blocked" in alert_codes(bridge)
    run_timers(clock, bridge, BLOCKED_HOLD_S + 10.0)
    assert "ego_down" in alert_codes(bridge)
    assert "exploration_blocked" not in alert_codes(bridge)
    bridge._request_start.assert_not_called()
    assert bridge._blocked_retry.retries == 0
    assert bridge.supervisor.state == FLYING
    run_timers(clock, bridge, 3.0, beat="WAIT_TARGET")
    bridge._request_start.assert_called_once()
    assert bridge._blocked_retry.retries == 0


def test_an_ego_restart_drops_the_route_goal_and_resumes_from_a_fresh_plan(
    drone_module, sim_module, monkeypatch
):
    """Lane ego-exec's new session (the command sequence falls to 0) after a
    respawn quicker than the heartbeat timeout: the new EGO holds no goal,
    and the dead one's is not replayed blindly; the route is dropped and
    exploration plans afresh once EGO has been back for a moment."""
    from itertools import count

    from adapters.ego_link import OrderedEgoLink

    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    bridge.exploration = EgoPausedExploration()
    sent = []
    command = type("Command", (), {"GOAL": 1, "CANCEL": 2})
    bridge.ego_link = OrderedEgoLink(
        sent.append, command, SimpleNamespace(take=count(10).__next__)
    )
    del bridge._send_ego_goal
    bridge._pose_msg = lambda x, y, z, yaw: (x, y, z)

    def state(sequence, text):
        bridge._on_command_state(
            SimpleNamespace(
                command_sequence=sequence, goal_sequence=sequence, state=text
            )
        )

    bridge.follow_path(plan())
    state(10, "EXEC_TRAJ")
    clock[0] += 0.2
    bridge._ego_tick()
    bridge._flight_tick()
    state(0, "WAIT_TARGET")
    clock[0] += 0.1
    bridge._ego_tick()
    bridge._flight_tick()
    assert [m.sequence for m in sent if m.command == command.GOAL] == [10]
    assert bridge._goal_handle is None
    assert "restarted" in alert_codes(bridge)["ego_down"].message
    for _ in range(3):
        clock[0] += 1.0
        state(0, "WAIT_TARGET")
        bridge._ego_tick()
        bridge._flight_tick()
    bridge._request_start.assert_called_once()
    assert [m.sequence for m in sent if m.command == command.GOAL] == [10]
    assert bridge.flight_counters()["ego_restarts"] == 1


def ordered_rig(drone_module, sim_module, monkeypatch):
    """ego_rig with the adapter's ordered link to EGO, its goals recorded."""
    from itertools import count

    from adapters.ego_link import OrderedEgoLink

    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    bridge.exploration = EgoPausedExploration()
    sent = []
    command = type("Command", (), {"GOAL": 1, "CANCEL": 2})
    bridge.ego_link = OrderedEgoLink(
        sent.append, command, SimpleNamespace(take=count(10).__next__)
    )
    del bridge._send_ego_goal
    bridge._pose_msg = lambda x, y, z, yaw: (x, y, z)

    def state(sequence, text):
        bridge._on_command_state(
            SimpleNamespace(
                command_sequence=sequence, goal_sequence=sequence, state=text
            )
        )

    def goals():
        return [m.sequence for m in sent if m.command == command.GOAL]

    return clock, bridge, state, goals


def test_a_restart_at_the_resend_deadline_sends_the_dead_goal_nowhere(
    drone_module, sim_module, monkeypatch
):
    """Review r1 #1: the restart is seen on the command state; EGO's tick
    may run before the flight tick drops the route. A goal whose resend is
    due then is not sent to the new session, and no route is accepted."""
    clock, bridge, state, goals = ordered_rig(drone_module, sim_module, monkeypatch)
    state(5, "WAIT_TARGET")  # an older goal's state: ours not yet taken
    bridge.follow_path(plan())
    assert goals() == [10]
    bridge._ego_tick()
    clock[0] += 3.1  # the resend is due
    state(0, "WAIT_TARGET")  # a new session
    bridge._ego_tick()
    assert goals() == [10]
    bridge._objectives[bridge._goal_generation + 1] = "explore"
    assert not bridge.follow_path(plan(), bridge._goal_generation)
    assert goals() == [10]
    assert "trajectory planner" in bridge._nav_failure_reason


def test_repeated_short_lived_respawns_still_land_after_the_grace(
    drone_module, sim_module, monkeypatch
):
    """Review r1 #2: a respawn that dies after a second never counts as EGO
    back, so the landing grace runs from the first outage."""
    clock, bridge, state, goals = ordered_rig(drone_module, sim_module, monkeypatch)
    see(bridge, hangar_corner())
    bridge.map_pose = lambda: {"x": 5.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    state(5, "EXEC_TRAJ")
    run_timers(clock, bridge, 1.0)
    state(0, "INIT")  # the first respawn
    start = clock[0]
    sup = bridge.supervisor
    while clock[0] - start < 30.0 and sup.state != LANDING:
        for k in range(15):  # 3 s: beats for 1 s, then silence
            clock[0] += 0.2
            bridge._odom_at = clock[0]
            if k in (0, 5):
                state(0, "WAIT_TARGET")
            bridge._ego_tick()
            bridge._flight_tick()
            assert "ego_recovered" not in alert_codes(bridge)
            if sup.state == LANDING:
                break
        state(0, "INIT")
        state(5, "EXEC_TRAJ")  # alive a moment
        state(0, "INIT")  # and respawned again
    assert sup.state == LANDING
    assert clock[0] - start <= sup.config.ego_down_land_s + 0.5


def test_a_planner_beating_but_never_moving_the_drone_is_stalled(
    drone_module, sim_module, monkeypatch
):
    """Review r1 #4: heartbeat alive, REPLAN_TRAJ on every beat, a route
    commanded, and the drone where it was: EGO is stalled after EGO_STALL_S;
    the route is dropped and the landing grace starts."""
    from adapters.ego_health import EGO_STALL_S

    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    bridge.exploration = EgoPausedExploration()
    bridge.follow_path(plan())
    route = bridge._goal_handle
    route.observe = lambda *a, **k: __import__("adapters.ego_route").ego_route.CONTINUE
    run_timers(clock, bridge, EGO_STALL_S - 1.0, beat="REPLAN_TRAJ")
    assert "ego_down" not in alert_codes(bridge)
    run_timers(clock, bridge, 1.5, beat="REPLAN_TRAJ")
    alert = alert_codes(bridge)["ego_down"]
    assert "without progress" in alert.message
    assert bridge._goal_handle is None and not bridge.exploration.active


def test_a_planner_flying_its_route_is_never_stalled(
    drone_module, sim_module, monkeypatch
):
    from adapters.ego_health import EGO_STALL_S

    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    bridge.follow_path(plan())
    route = bridge._goal_handle
    route.observe = lambda *a, **k: __import__("adapters.ego_route").ego_route.CONTINUE
    x = [1.0]

    def moving():
        x[0] += 0.04  # 0.2 m/s at the 5 Hz flight tick... and 10 Hz EGO tick
        return {"x": x[0], "y": 2.0, "z": 1.3, "yaw": 0.0}

    bridge.map_pose = moving
    run_timers(clock, bridge, 2 * EGO_STALL_S, beat="REPLAN_TRAJ")
    assert "ego_down" not in alert_codes(bridge)


# Review r2 #1: a restart recorded on the ROS thread and a goal published by
# a planning worker are mutually exclusive (one fence), and the publish
# checks EGO's health again inside it.


def reset_on_another_thread(state):
    """EGO's new session, delivered on a thread of its own (the ROS
    executor's), to its end; whether it finished within 2 s."""
    ros = threading.Thread(target=state, args=(0, "WAIT_TARGET"), daemon=True)
    ros.start()
    ros.join(timeout=2.0)
    return not ros.is_alive()


def test_a_restart_during_a_workers_submission_sends_no_goal(
    drone_module, sim_module, monkeypatch
):
    """The worker passes follow_path's health check; the reset lands before
    it publishes. The publish, inside the fence, sees EGO down."""
    clock, bridge, state, goals = ordered_rig(drone_module, sim_module, monkeypatch)
    state(5, "EXEC_TRAJ")
    checks = []
    check = bridge._ego_status

    def down_then_reset(now):
        status = check(now)
        if not checks:
            checks.append(reset_on_another_thread(state))
        return status

    bridge._ego_status = down_then_reset
    worker = threading.Thread(target=bridge.follow_path, args=(plan(),), daemon=True)
    worker.start()
    worker.join(timeout=5.0)
    assert checks == [True]
    assert goals() == []
    assert "restarted" in bridge.ego_health.down(clock[0])


def test_the_recovery_threads_submission_never_reaches_a_restarted_ego(
    drone_module, sim_module, monkeypatch
):
    """objective_planning's controller recovery submits from its own thread
    with `pre_submit` (its epoch check, under the goal lock, after the
    health check): a reset delivered right then sends nothing."""
    clock, bridge, state, goals = ordered_rig(drone_module, sim_module, monkeypatch)
    state(5, "EXEC_TRAJ")
    generation = bridge._goal_generation
    bridge._objectives[generation] = "explore"
    delivered = []

    def epoch_still_ours():
        delivered.append(reset_on_another_thread(state))
        return True

    results = []
    worker = threading.Thread(
        target=lambda: results.append(
            bridge.follow_path(
                plan(), expected_generation=generation, pre_submit=epoch_still_ours
            )
        ),
        daemon=True,
    )
    worker.start()
    worker.join(timeout=5.0)
    assert delivered == [True]
    assert goals() == []
    # Flown nowhere: the outage drops the route at the next flight tick.
    bridge._flight_tick()
    assert bridge._goal_handle is None
    assert "ego_down" in alert_codes(bridge)


def test_a_restart_waits_for_a_goal_being_published(
    drone_module, sim_module, monkeypatch
):
    """The fence the other way: a reset arriving while a goal is being
    published is recorded after it, never interleaved."""
    clock, bridge, state, goals = ordered_rig(drone_module, sim_module, monkeypatch)
    state(5, "EXEC_TRAJ")
    publishing, release = threading.Event(), threading.Event()
    send = bridge.ego_link._publish

    def slow_send(message):
        publishing.set()
        release.wait(timeout=5.0)
        return send(message)

    bridge.ego_link._publish = slow_send
    worker = threading.Thread(target=bridge.follow_path, args=(plan(),), daemon=True)
    worker.start()
    assert publishing.wait(timeout=5.0)
    ros = threading.Thread(target=state, args=(0, "WAIT_TARGET"), daemon=True)
    ros.start()
    ros.join(timeout=0.3)
    assert ros.is_alive(), "the reset was recorded during the publish"
    # Read without the fence (down() itself now waits for it).
    assert bridge.ego_health.restarts == 0
    release.set()
    worker.join(timeout=5.0)
    ros.join(timeout=5.0)
    assert not ros.is_alive()
    assert goals() == [10]
    assert "restarted" in bridge.ego_health.down(clock[0])


# Review r3: one invalidation generation, bumped under the publication fence
# by every outage or restart, captured by every route at follow_path's entry.


def test_a_telemetry_timeout_waits_for_a_paused_publish_and_stops_the_next(
    drone_module, sim_module, monkeypatch
):
    """Review r3 #1: the last heartbeat at t = 0; a worker publishes at
    4.99 s and pauses inside the publish; telemetry (state() reads the
    flight inputs) at 5.01 s would record the timeout. It waits for the
    publish to end, then records it; nothing is published after it."""
    clock, bridge, state, goals = ordered_rig(drone_module, sim_module, monkeypatch)
    state(5, "EXEC_TRAJ")
    before = bridge.ego_health.capture()
    clock[0] += 4.99
    publishing, release = threading.Event(), threading.Event()
    publish = bridge.ego_link._publish

    def paused(message):
        publishing.set()
        release.wait(timeout=5.0)
        publish(message)

    bridge.ego_link._publish = paused
    worker = threading.Thread(target=bridge.follow_path, args=(plan(),), daemon=True)
    worker.start()
    assert publishing.wait(timeout=5.0)
    clock[0] += 0.02
    telemetry = threading.Thread(
        target=bridge._current_space_above_clear, args=(clock[0],), daemon=True
    )
    telemetry.start()
    telemetry.join(timeout=0.3)
    assert telemetry.is_alive(), "the timeout was recorded during the publish"
    release.set()
    worker.join(timeout=5.0)
    telemetry.join(timeout=5.0)
    assert goals() == [10]  # published before the timeout was recorded
    assert bridge.ego_health.capture() > before
    clock[0] += 3.1  # the route's resend would be due
    bridge._ego_tick()
    assert goals() == [10]


def test_a_restart_and_its_recovery_while_a_worker_holds_the_goal_lock(
    drone_module, sim_module, monkeypatch
):
    """Review r3 #2: the worker has passed its checks and holds the goal
    lock; EGO restarts and is back 2 s later, steady, and the flight ticks
    meanwhile cannot take the lock. EGO is up when the worker publishes,
    but its route was planned before the restart: refused. The next
    flight tick sees the generation moved and resumes from a fresh plan."""
    clock, bridge, state, goals = ordered_rig(drone_module, sim_module, monkeypatch)
    state(5, "EXEC_TRAJ")
    bridge._flight_tick()  # the supervisor has seen EGO's generation
    generation = bridge._goal_generation
    meanwhile = []

    def restart_and_recover():
        def ros():
            state(0, "WAIT_TARGET")
            for _ in range(3):
                clock[0] += 1.0
                state(0, "WAIT_TARGET")
            bridge._flight_tick()  # skipped: the goal lock is the worker's

        thread = threading.Thread(target=ros, daemon=True)
        thread.start()
        thread.join(timeout=5.0)
        meanwhile.append(bridge.ego_health.down(clock[0]))
        return True

    worker = threading.Thread(
        target=bridge.follow_path,
        args=(plan(),),
        kwargs=dict(expected_generation=generation, pre_submit=restart_and_recover),
        daemon=True,
    )
    worker.start()
    worker.join(timeout=5.0)
    assert meanwhile == [None]  # EGO was back before the publish
    assert goals() == []
    assert "ego_down" not in alert_codes(bridge)
    bridge._flight_tick()
    assert bridge._goal_handle is None
    bridge._request_start.assert_called_once()
    assert "ego_recovered" in alert_codes(bridge)
    assert goals() == []


def test_randomized_threads_never_publish_across_an_invalidation(
    drone_module, sim_module, monkeypatch
):
    """Property, on real threads: a ROS thread delivering heartbeats and
    restarts, a telemetry thread reading the flight inputs, a ticking
    thread and a worker submitting routes, on a shared clock moved at
    random. Every goal published carries the generation current when it
    went out, which is the one its route captured, with EGO up."""
    import random

    clock, bridge, state, goals = ordered_rig(drone_module, sim_module, monkeypatch)
    health = bridge.ego_health
    published = []
    publish = bridge.ego_link._publish

    def record(message):
        # Inside the fence: the generation and outage are the publish's own.
        published.append(
            (health.generation, health._outage, bridge._route_ego_generation)
        )
        publish(message)

    bridge.ego_link._publish = record
    stop = threading.Event()
    rng = random.Random(7)
    lock = threading.Lock()

    def jitter():
        with lock:
            clock[0] += rng.choice((0.0, 0.05, 0.3, 1.0, 2.5))
        time.sleep(rng.random() * 0.002)

    def ros():
        sequence = 5
        while not stop.is_set():
            jitter()
            if rng.random() < 0.15:
                sequence = 0  # a new session
            else:
                sequence += 1
            state(sequence, rng.choice(("EXEC_TRAJ", "WAIT_TARGET")))

    def telemetry():
        while not stop.is_set():
            jitter()
            bridge._current_space_above_clear(clock[0])

    def ticks():
        while not stop.is_set():
            jitter()
            bridge._ego_tick()

    def worker():
        while not stop.is_set():
            jitter()
            bridge.follow_path(plan())

    threads = [
        threading.Thread(target=f, daemon=True) for f in (ros, telemetry, ticks, worker)
    ]
    for thread in threads:
        thread.start()
    time.sleep(1.5)
    stop.set()
    for thread in threads:
        thread.join(timeout=5.0)
    assert published, "nothing was published: the test exercised nothing"
    assert health.generation >= 3, "no invalidations: the test exercised nothing"
    for generation, outage, captured in published:
        assert outage is None
        assert captured == generation


def test_no_plan_active_waiting_drone_r6_replay(drone_module, sim_module, monkeypatch):
    """Idle healthy EGO + endlessly active MGG waiting must not burn the sortie."""
    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    bridge.exploration = EgoPausedExploration()
    bridge.exploration.status = "waiting"
    bridge.exploration.reason = "planner returned no path; retrying in 10.0 s"
    bridge.map_pose = lambda: {"x": 8.45, "y": 1.70, "z": 1.67, "yaw": 0.0}
    site = LandingCheck(True, 7.5, 1.7, 0.0)
    bridge._away_landing_site = MagicMock(return_value=site)
    applied = []
    apply = bridge._apply

    def record(actions):
        applied.extend(actions)
        apply([a for a in actions if not isinstance(a, drone_module.FlyHome)])

    bridge._apply = record
    run_timers(clock, bridge, 89, beat="WAIT_TARGET")
    assert bridge.supervisor.state == FLYING
    assert "ego_down" not in alert_codes(bridge)
    run_timers(clock, bridge, 2, beat="WAIT_TARGET")
    assert bridge.supervisor.state == RETURNING
    assert "no_plan" in alert_codes(bridge)
    assert sum(isinstance(a, drone_module.FlyHome) for a in applied) == 1
    # The existing asynchronous return-refusal seam used by MGG's no route.
    bridge._return_generation = bridge._goal_generation
    bridge.nav_status = "failed"
    run_timers(clock, bridge, 1, beat="WAIT_TARGET")
    assert "return_retry" in alert_codes(bridge)
    run_timers(clock, bridge, 30, beat="WAIT_TARGET")
    assert bridge.supervisor.state == LANDING
    assert "no plan" in alert_codes(bridge)["landing_away"].message.lower()


@pytest.mark.parametrize("where", ["live", "remembered"])
def test_landing_approach_can_leave_start_margin_but_not_cross_wall(
    drone_module, sim_module, where
):
    bridge = make_bridge(drone_module, sim_module)
    point = (0.43, 0.0, 1.67)
    if where == "live":
        bridge._latest_points = np.array([point])
    else:
        bridge.obstacles.add_points([point], (0, 0, 1.67))
    assert bridge._approach_clear((0, 0, 1.67), LandingCheck(True, -1, 0, 0))
    assert not bridge._approach_clear((0, 0, 1.67), LandingCheck(True, 1, 0, 0))


@pytest.mark.parametrize(
    "ground_case, detail",
    [
        ("clear", None),
        ("unknown", "unobserved_fraction=1.000"),
        ("step", "step_range_m=0.300"),
        ("above", "underside_z_m=1.175"),
        ("peer", "distance_m=0.100"),
        ("pad", "pad_xy=(5.000, 0.000)"),
    ],
)
def test_no_route_vertical_fallback_checks_and_reports_measured_refusals(
    drone_module, sim_module, monkeypatch, ground_case, detail
):
    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch, state=RETURNING)
    bridge.map_pose = lambda: {"x": 5.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    xs, ys = np.meshgrid(np.arange(4, 6, 0.05), np.arange(-1, 1, 0.05))
    zs = np.zeros(xs.size)
    if ground_case == "step":
        zs[xs.ravel() > 5.0] = 0.3
    elif ground_case == "above":
        zs[:] = 1.2
    if ground_case != "unknown":
        bridge.ground.add_points(
            np.column_stack([xs.ravel(), ys.ravel(), zs]), (5, 0, 3)
        )
    if ground_case == "pad":
        foreign_pads(bridge, (5.0, 0.0, 0.0, 2.1))
    if ground_case == "peer":
        bridge.exploration = EgoPausedExploration(active=False)
        bridge.exploration.coordinator = SimpleNamespace(
            peer_positions_in_map=lambda: [(5.1, 0)]
        )
    # Away search unavailable/refused; the directly-under check is separate.
    bridge._away_landing_site = MagicMock(
        return_value=LandingCheck(False, 5, 0, None, "no qualified site")
    )
    bridge.supervisor._no_plan_return = True
    bridge.supervisor._no_plan_refused_since = clock[0] - 30
    run_timers(clock, bridge, 0.4, beat="WAIT_TARGET", period=0.2)
    alerts = alert_codes(bridge)
    if detail is None:
        assert bridge.supervisor.state == LANDING
        assert bridge.supervisor._landing_site == (5.0, 0.0, 0.0)
        assert (
            alerts["landing_away"].message == "no route and no site: vertical descent"
        )
        assert not bridge.supervisor._recharge_authorized
        assert bridge._publish_setpoint.call_args.args[0].z < 1.3
    else:
        assert bridge.supervisor.state == RETURNING
        assert alerts["no_landing_site"].level == "critical"
        assert detail in alerts["no_landing_site"].message
        logged = " ".join(
            str(c.args[0]) for c in bridge.node.get_logger().warn.call_args_list
        )
        assert "vertical landing refused" in logged and detail in logged
        assert bridge._publish_setpoint.call_args.args[0].z == 1.3


def test_default_no_plan_deadline_has_headroom_for_healthy_r4_wait(
    drone_module, sim_module, monkeypatch
):
    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    assert bridge.flight_config.no_plan_return_s == 90
    bridge.exploration = EgoPausedExploration()
    bridge.exploration.status = "waiting"
    run_timers(clock, bridge, 75, beat="WAIT_TARGET")
    assert bridge.supervisor.state == FLYING
    assert "no_plan" not in alert_codes(bridge)
    bridge.follow_path(plan())
    bridge._flight_tick()
    assert bridge.supervisor.telemetry(clock[0])["no_plan_s"] is None


# One clearance budget (lane drone-door, after run drone-r7).


def door_face(y=2.0, left=-0.45, width=0.9, height=2.0, top=3.0, step=0.05):
    """A wall's face at `y` with a door `width` wide from `left`, `height`
    tall, its jambs 0.2 m deep, as the lidar sees it from y < `y`."""
    right = left + width
    xs, zs = np.meshgrid(np.arange(-5.0, 5.0, step), np.arange(0.0, top, step))
    xs, zs = xs.ravel(), zs.ravel()
    face = ~((xs > left) & (xs < right) & (zs < height))
    ys, jz = np.meshgrid(np.arange(y, y + 0.2, step), np.arange(0.0, height, step))
    jambs = [
        np.column_stack([np.full(ys.size, x), ys.ravel(), jz.ravel()])
        for x in (left, right)
    ]
    return np.vstack(
        [np.column_stack([xs[face], np.full(face.sum(), y), zs[face]]), *jambs]
    )


@pytest.mark.parametrize("left", [-0.45, -0.35])
def test_a_scouting_route_through_a_door_the_body_fits_is_flown_unchanged(
    drone_module, sim_module, left
):
    """A 0.9 m door seen as 0.2 m cells: the route through it is not cut,
    and its EGO goal in the doorway is kept (it used to be dropped below the
    metre a dwell point keeps)."""
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles.add_points(door_face(left=left), (0.0, 0.0, 1.3))
    x = left + 0.45
    bridge.map_pose = lambda: {"x": x, "y": -2.0, "z": 1.3, "yaw": 0.0}
    bridge._objectives[0] = "explore"
    route = scouting_route((x, -2.0, 1.3), (x, 6.0, 1.3))
    assert bridge.follow_path(route, expected_generation=0) == 0
    assert bridge.nav_status == "active"
    if left == -0.35:  # rasterizes to .6m: cut before the ineligible run
        assert bridge._goal_handle.waypoints[-1][1] < 2.0
        return
    assert bridge._goal_handle.waypoints == ((x, 2.0, 1.3), (x, 6.0, 1.3))
    bridge._send_ego_goal.assert_called_once_with((x, 2.0, 1.3))


def test_a_scouting_route_that_clips_the_jamb_is_cut_before_it(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles.add_points(door_face(), (0.0, 0.0, 1.3))
    bridge._objectives[0] = "explore"
    route = scouting_route((0.4, -4.0, 1.3), (0.4, 6.0, 1.3))
    assert bridge.follow_path(route, expected_generation=0) == 0
    final = bridge._goal_handle.waypoints[-1]
    # Its path meets the jamb's cells (0.2 m) at y 2.0; ended a metre before.
    assert final == pytest.approx((0.4, 1.0, 1.3), abs=0.11)


def beside_a_pillar(bridge, hover=(0.5, 0.95, 1.3)):
    """A pillar's face 0.1 m from the drone (its cells' centres 0.15 m)."""
    out = []
    for x in np.arange(0.0, 1.0001, 0.05):
        out += [(x, y, z) for y in (1.05, 1.55) for z in np.arange(0.0, 3.0, 0.05)]
    for y in np.arange(1.05, 1.5501, 0.05):
        out += [(x, y, z) for x in (0.0, 1.0) for z in np.arange(0.0, 3.0, 0.05)]
    bridge.obstacles.add_points(np.asarray(out), (0.5, -1.0, 1.3))
    bridge.map_pose = lambda: {"x": hover[0], "y": hover[1], "z": hover[2], "yaw": 0}
    bridge._objectives[0] = "explore"
    return hover


@pytest.mark.parametrize(
    "end, flown",
    [
        ((0.5, -5.0, 1.3), True),  # straight away
        ((-3.0, -3.0, 1.3), True),  # away and aside
        ((5.0, 0.95, 1.3), False),  # along the face
        ((0.5, 3.0, 1.3), False),  # into the pillar
    ],
)
def test_a_drone_inside_the_wall_budget_may_leave_but_not_follow_or_enter(
    drone_module, sim_module, end, flown
):
    """The departure rule at the bridge: 0.1 m from a pillar, a route away
    is flown; along it or into it is not (drone-r7: every route was refused,
    '0.0 m along it'): a hop straight out of the pillar's budget is flown in
    its place (fleet23: refused for 12 minutes, the drone never moved)."""
    from adapters.adapter_sim.drone_bridge import WALL_ESCAPE_M

    bridge = make_bridge(drone_module, sim_module)
    hover = beside_a_pillar(bridge)
    assert bridge.follow_path(scouting_route(hover, end), expected_generation=0) == 0
    assert bridge.nav_status == "active"
    bridge._send_ego_goal.assert_called_once()
    if not flown:
        assert bridge._goal_handle.waypoints == (
            pytest.approx((hover[0], hover[1] - WALL_ESCAPE_M, hover[2]), abs=0.05),
        )


R7_NAV = dict(x=-18.0, y=-3.0, z=0.05, yaw=0.3805)  # robot_states, robot_4


def r7_odom(points):
    """World points (drone-r7) in robot_4/odom."""
    c, s = math.cos(R7_NAV["yaw"]), math.sin(R7_NAV["yaw"])
    d = np.asarray(points, dtype=float) - (R7_NAV["x"], R7_NAV["y"], R7_NAV["z"])
    return np.column_stack(
        [c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]]
    )


def r7_gate(step=0.05):
    """The SubT hangar gate as diag-drone8 sliced its collision mesh: the
    pillars at x [-10.36, -9.34], |y| [1.25, 1.75] and the wall beyond, the
    lintel from 2.45 m; their faces, in world coordinates."""
    out = []
    for y0, y1 in ((1.25, 4.0), (-4.0, -1.25)):
        for x in np.arange(-10.36, -9.34 + 1e-9, step):
            out += [(x, y, z) for y in (y0, y1) for z in np.arange(0.0, 3.0, step)]
        for y in np.arange(y0, y1 + 1e-9, step):
            out += [(x, y, z) for x in (-10.36, -9.34) for z in np.arange(0, 3.0, step)]
    for x in np.arange(-10.36, -9.34, step):
        out += [(x, y, 2.45) for y in np.arange(-1.25, 1.25, step)]
    return np.asarray(out)


@pytest.mark.parametrize(
    "target, flown",
    [
        ((-11.5, 0.0, 1.8), True),  # back into the hangar, away from it
        ((-8.0, 0.0, 1.8), True),  # out through the gate
        ((-9.8, 1.5, 1.8), False),  # into the pillar
    ],
)
def test_drone_r7_hover_beside_the_gate_pillar(drone_module, sim_module, target, flown):
    """drone-r7's hover at world (-10.306, 0.945, 1.769), 0.31 m from the +y
    pillar's mesh, in robot_4's odom frame: routes away from the pillar are
    flown, into it refused. This synthetic mesh fixture complements the
    correctly decoded archived-keyframe replay in test_drone_clearance."""
    bridge = make_bridge(drone_module, sim_module)
    hover = tuple(r7_odom([(-10.306, 0.945, 1.769)])[0])
    bridge.obstacles.add_points(r7_odom(r7_gate()), hover)
    bridge.map_pose = lambda: {"x": hover[0], "y": hover[1], "z": hover[2], "yaw": 0}
    bridge._objectives[0] = "explore"
    end = tuple(r7_odom([target])[0])
    assert bridge.follow_path(scouting_route(hover, end), expected_generation=0) == 0
    assert (bridge.nav_status == "active") == flown


def test_the_nearest_seen_wall_is_tracked_while_airborne_only(
    drone_module, sim_module, monkeypatch
):
    """The run report's min_wall_clearance_m (lane drone-door): each scan
    while airborne measures the drone's wall clearance to the cells seen."""
    wall = np.asarray(
        [(x, 2.5, z) for x in np.arange(0.0, 3.0, 0.05) for z in np.arange(0, 3, 0.05)]
    )
    monkeypatch.setattr(drone_module, "cloud_xyz", lambda msg: wall)
    landed = make_bridge(drone_module, sim_module, state=LANDED)
    landed._on_points(SimpleNamespace())
    assert landed.flight_counters()["min_wall_clearance_m"] is None
    bridge = make_bridge(drone_module, sim_module)  # map_pose (1.0, 2.0, 1.3)
    bridge._on_points(SimpleNamespace())
    # Cell centres at y 2.5 (and x every 0.2 m from 0.1): 0.51 m.
    assert bridge.flight_counters()["min_wall_clearance_m"] == pytest.approx(0.51)


@pytest.mark.parametrize("origin_first", [True, False])
def test_clearing_uses_capture_origin_even_when_messages_are_reordered(
    drone_module, sim_module, monkeypatch, origin_first
):
    bridge = make_bridge(drone_module, sim_module)
    header = SimpleNamespace(
        frame_id="robot_4/odom", stamp=SimpleNamespace(sec=3, nanosec=1)
    )
    cloud = SimpleNamespace(header=header)
    # Delayed pitched capture: deliberately different from receive-time pose.
    origin = SimpleNamespace(
        header=header, point=SimpleNamespace(x=-0.049, y=0.0, z=1.737)
    )
    points = np.array([[4.0, 0.0, 1.737]])
    monkeypatch.setattr(drone_module, "cloud_xyz", lambda msg: points)
    fused = []
    bridge._fuse_scan = lambda p, s, clearing, **kwargs: fused.append((s, clearing))
    if origin_first:
        bridge._on_scan_origin(origin)
        bridge._on_points(cloud)
    else:
        bridge._on_points(cloud)
        bridge._on_scan_origin(origin)
    assert fused == [((-0.049, 0.0, 1.737), True)]
    assert bridge.flight_counters()["scan_clearing_skipped"] == 0


def test_missing_or_mismatched_origin_keeps_hits_but_never_clears(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.ground.add_points = Mock(wraps=bridge.ground.add_points)
    now = [10.0]
    monkeypatch.setattr(drone_module.time, "monotonic", lambda: now[0])
    header = SimpleNamespace(
        frame_id="robot_4/odom", stamp=SimpleNamespace(sec=3, nanosec=1)
    )
    wrong = SimpleNamespace(
        frame_id="robot_4/odom", stamp=SimpleNamespace(sec=3, nanosec=2)
    )
    monkeypatch.setattr(
        drone_module, "cloud_xyz", lambda msg: np.array([[4.0, 2.0, 1.3]])
    )
    bridge._on_scan_origin(
        SimpleNamespace(header=wrong, point=SimpleNamespace(x=0.0, y=0.0, z=1.0))
    )
    bridge._on_points(SimpleNamespace(header=header))
    # Await reordered origin before fusing; expiry retains obstacle hits only.
    assert len(bridge.obstacles.snapshot().keys) == 0
    now[0] += 0.21
    bridge._expire_scan_origins()
    bridge.ground.add_points.assert_not_called()
    assert bridge.flight_counters()["scan_clearing_skipped"] == 1
    assert len(bridge.obstacles.snapshot().keys) == 1


def test_wall_refusal_logs_cell_and_keeps_bounded_archive_evidence(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    start = beside_a_pillar(bridge)
    for _ in range(6):
        bridge._cut_before_wall(((0.5, 3.0, 1.3),), (start, (0.5, 3.0, 1.3)))
    events = bridge.flight_counters()["wall_refusals"]
    assert len(events) == 1
    assert events[-1]["sequence"] == 1
    assert "cells" not in events[-1]
    import json
    from adapters.drone_diagnostics import WALL_REFUSAL_PREFIX

    line = next(
        call.args[0]
        for call in bridge.node.get_logger().info.call_args_list
        if call.args[0].startswith(WALL_REFUSAL_PREFIX)
    )
    event = json.loads(line.removeprefix(WALL_REFUSAL_PREFIX))
    assert len(event["cells"]) <= 128
    assert event["offenders"][0]["distance_m"] < 0.2
    assert event["offenders"][0]["hit_count"] == 1
    assert "wall refusal evidence" in str(bridge.node.get_logger().warn.call_args)


@pytest.mark.parametrize("objective", ["navigate", "return_home"])
def test_narrow_run_backstop_also_refuses_operator_and_home_routes(
    drone_module, sim_module, objective
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles.add_points(door_face(left=-0.35), (0.0, 0.0, 1.3))
    bridge._objectives[0] = objective
    bridge.follow_path(
        scouting_route((0.1, -2.0, 1.3), (0.1, 6.0, 1.3)), expected_generation=0
    )
    assert bridge.nav_status == "failed"
    bridge._send_ego_goal.assert_not_called()
    assert bridge.flight_counters()["wall_refusals"][-1]["reason"] == "narrow free run"


def test_reordered_scan_is_fused_once_with_capture_provenance(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    header = SimpleNamespace(
        frame_id="robot_4/odom", stamp=SimpleNamespace(sec=3, nanosec=1)
    )
    monkeypatch.setattr(
        drone_module, "cloud_xyz", lambda msg: np.array([[1.1, 2.1, 1.3]])
    )
    bridge._on_points(SimpleNamespace(header=header))
    assert len(bridge.obstacles.snapshot().keys) == 0
    bridge._on_scan_origin(
        SimpleNamespace(header=header, point=SimpleNamespace(x=0.0, y=0.0, z=1.737))
    )
    row = bridge.obstacles.diagnostics((1.0, 2.0, 1.3))[0]
    assert row["hit_count"] == 1
    assert row["scan"] == "('robot_4/odom', 3, 1)"


@pytest.mark.parametrize("objective", ["explore", "navigate", "return_home"])
@pytest.mark.parametrize("delta", [(-3, 0, 0), (-3, 0.05, 0)])
def test_r7_opposing_noise_column_does_not_strand_any_objective(
    drone_module, sim_module, objective, delta
):
    from test_drone_clearance import narrow_r7_columns

    start, cells = narrow_r7_columns()
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles = cells
    bridge.map_pose = lambda: dict(x=start[0], y=start[1], z=start[2], yaw=0)
    bridge._objectives[0] = objective
    bridge.follow_path(scouting_route(start, start + delta), expected_generation=0)
    assert bridge.nav_status == "active"
    bridge._send_ego_goal.assert_called_once()


def test_wall_refusal_poll_has_no_cells_and_warnings_are_deduplicated(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    start = beside_a_pillar(bridge)
    for _ in range(6):
        bridge._cut_before_wall(((0.5, 3, 1.3),), (start, (0.5, 3, 1.3)))
    events = bridge.flight_counters()["wall_refusals"]
    assert len(events) == 1
    assert "cells" not in events[0] and "offenders" not in events[0]
    assert bridge.node.get_logger().warn.call_count == 1


def test_cut_route_does_not_log_a_wall_refusal(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles.add_points(door_face(), (0, -4, 1.3))
    refusal, _, _ = bridge._cut_before_wall(
        ((0.4, 6, 1.3),), ((0.4, -4, 1.3), (0.4, 6, 1.3))
    )
    assert refusal is None
    bridge.node.get_logger().warn.assert_not_called()


@pytest.mark.parametrize("objective", ["explore", "navigate", "return_home"])
def test_departure_does_not_exempt_another_narrow_run_later(
    drone_module, sim_module, objective
):
    from test_drone_clearance import narrow_r7_columns
    from adapters.drone_clearance import first_narrow_run_crossing
    from adapters.ray_clearing import cast_rays

    start, cells = narrow_r7_columns()
    cells.add_points(
        [[start[0] - 1.4, y, z] for y in (0.5, 1.1) for z in (1.7, 1.9, 2.1)],
        start,
        rays=cast_rays([], start),
    )
    end = start + [-3, 0, 0]
    assert 0.5 < first_narrow_run_crossing([start, end], cells) < 2
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles = cells
    bridge._objectives[0] = objective
    bridge.follow_path(scouting_route(start, end), expected_generation=0)
    assert bridge.nav_status == "failed"
    bridge._send_ego_goal.assert_not_called()


def test_wall_evidence_caps_count_drops_and_warning_throttle(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    now = [10.0]
    monkeypatch.setattr(drone_module.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(drone_module, "WALL_REFUSAL_EVENT_BYTES", 1)
    bridge._record_wall_refusal((1, 2, 1.3), "one")
    bridge._record_wall_refusal((1, 2, 1.3), "two")
    assert bridge.flight_counters()["wall_evidence_dropped"] == 2
    bridge.node.get_logger().info.assert_not_called()
    assert bridge.node.get_logger().warn.call_count == 1
    now[0] += 5
    monkeypatch.setattr(drone_module, "WALL_REFUSAL_EVENT_BYTES", 64 * 1024)
    monkeypatch.setattr(drone_module, "WALL_REFUSAL_RUN_BYTES", 1)
    bridge._record_wall_refusal((1, 2, 1.3), "one")
    assert bridge.flight_counters()["wall_evidence_dropped"] == 3
    assert bridge.node.get_logger().warn.call_count == 2
    bridge.node.get_logger().info.assert_not_called()


def test_wall_evidence_never_dumps_cells_beyond_two_metres_of_pose(
    drone_module, sim_module
):
    import json
    from adapters.drone_diagnostics import WALL_REFUSAL_PREFIX

    bridge = make_bridge(drone_module, sim_module)
    start = beside_a_pillar(bridge)
    bridge.map_pose = lambda: dict(x=-10, y=0, z=1.3, yaw=0)
    bridge._record_wall_refusal(start, "distant route crossing")
    line = bridge.node.get_logger().info.call_args.args[0]
    event = json.loads(line.removeprefix(WALL_REFUSAL_PREFIX))
    assert event["cells"] == event["offenders"] == []


@pytest.mark.parametrize("objective", ["explore", "navigate", "return_home"])
@pytest.mark.parametrize("rows", [2, 3])
@pytest.mark.parametrize("start_y", [0.2, 0.3])
@pytest.mark.parametrize("direction", [-1, 1])
def test_multirow_narrow_exit_flies_for_every_objective(
    drone_module, sim_module, objective, rows, start_y, direction
):
    from test_drone_clearance import multirow_narrow_run

    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles = multirow_narrow_run(rows)
    start = (0.1, start_y, 1.3)
    bridge.map_pose = lambda: dict(x=start[0], y=start[1], z=start[2], yaw=0)
    bridge._objectives[0] = objective
    bridge.follow_path(
        scouting_route(start, (0.1, start_y + direction * 3, 1.3)),
        expected_generation=0,
    )
    assert bridge.nav_status == "active"
    bridge._send_ego_goal.assert_called_once()


@pytest.mark.parametrize("objective", ["explore", "navigate", "return_home"])
@pytest.mark.parametrize("rows", [2, 3])
@pytest.mark.parametrize("start_y", [0.2, 0.3])
def test_multirow_departure_still_refuses_later_narrow_entry(
    drone_module, sim_module, objective, rows, start_y
):
    from test_drone_clearance import multirow_narrow_run
    from adapters.drone_clearance import first_narrow_run_crossing
    from adapters.ray_clearing import cast_rays

    cells = multirow_narrow_run(rows)
    start, end = (0.1, start_y, 1.3), (0.1, 3, 1.3)
    cells.add_points(
        [[x, y, z] for x in (-0.3, 0.5) for y in (1.1, 1.3) for z in (1.3, 1.5)],
        start,
        rays=cast_rays([], start),
    )
    assert 0.5 < first_narrow_run_crossing([start, end], cells) < 1.2
    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles = cells
    bridge.map_pose = lambda: dict(x=start[0], y=start[1], z=start[2], yaw=0)
    bridge._objectives[0] = objective
    bridge.follow_path(scouting_route(start, end), expected_generation=0)
    assert bridge.nav_status == "failed"
    bridge._send_ego_goal.assert_not_called()


def test_dense_wall_refusal_event_fits_below_fifteen_kib(drone_module, sim_module):
    import json

    from adapters.drone_diagnostics import WALL_REFUSAL_PREFIX, WALL_REFUSAL_EVENT_BYTES

    bridge = make_bridge(drone_module, sim_module)
    pose = np.array([125.3123456789, -145.72123456789, 1.3])
    bridge.map_pose = lambda: dict(x=pose[0], y=pose[1], z=pose[2], yaw=0)
    hits = (
        np.array(
            [
                [x, y, z]
                for x in np.arange(-1.8, 1.9, 0.2)
                for y in np.arange(-1.8, 1.9, 0.2)
                for z in np.arange(-1, 1.1, 0.2)
            ]
        )
        + pose
    )
    bridge.obstacles.add_points(
        hits, pose, scan_id="('robot_4/odom', 2147483647, 999999999)"
    )
    bridge._record_wall_refusal(tuple(pose), "initial narrow free run")
    line = bridge.node.get_logger().info.call_args.args[0]
    event = json.loads(line.removeprefix(WALL_REFUSAL_PREFIX))
    assert len(event["cells"]) == 48
    assert len(event["offenders"]) == 4
    assert all(v == round(v, 4) for cell in event["cells"] for v in cell["centre"])
    assert len((line + "\n").encode()) <= WALL_REFUSAL_EVENT_BYTES < 15 * 1024
    assert bridge.flight_counters()["wall_evidence_dropped"] == 0


def test_takeover_retires_block_alert_and_handback_restores_retry_budget(
    drone_module, sim_module, monkeypatch
):
    clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    bridge._blocked_retry.retries = 2
    bridge._flight_tick()
    operator(bridge, {"type": "drive", "linear": 0.0, "angular": 0.0})
    bridge._flight_tick()
    assert "exploration_blocked" not in [a.code for a in bridge.supervisor.alerts()]
    clock[0] += 46
    bridge._flight_tick()
    bridge._request_start.assert_not_called()
    operator(bridge, {"type": "explore", "enabled": True})
    assert bridge._blocked_retry.retries == 0
    bridge.exploration.start.assert_called_once()


@pytest.mark.parametrize(
    "charge, alert", [(0.15, "low_battery_return"), (0.02, "critical_battery")]
)
def test_operator_takeover_keeps_battery_safety(
    drone_module, sim_module, monkeypatch, charge, alert
):
    _clock, bridge = blocked_rig(drone_module, sim_module, monkeypatch)
    operator(bridge, {"type": "drive", "linear": 0.0, "angular": 0.0})
    bridge.supervisor.battery.charge = charge
    bridge._flight_tick()
    assert bridge.supervisor.state != FLYING or any(
        a.code == alert for a in bridge.supervisor.alerts()
    )
    bridge._request_start.assert_not_called()


@pytest.mark.parametrize("goal_with_explore", [False, True])
def test_takeover_then_operator_handback_starts_real_exploration(
    drone_module, sim_module, monkeypatch, goal_with_explore
):
    from adapters.test.test_objective_planning import Response, response_for

    def unreachable(request, _count):
        return response_for(
            request,
            status=Response.UNREACHABLE,
            reason="goal cannot be linked to the global graph",
        )

    bridge, requests, current, _navigate = flying_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch, respond=unreachable
    )
    toward_goal = with_goal_exploration(bridge)
    exploration = bridge.exploration
    exploration.stop(status="blocked")
    bridge._blocked_retry.retries = 2
    bridge._flight_tick()
    assert "exploration_blocked" in [a.code for a in bridge.supervisor.alerts()]
    operator(bridge, {"type": "drive", "linear": 0, "angular": 0})
    bridge._flight_tick()
    assert not exploration.active
    assert "exploration_blocked" not in [a.code for a in bridge.supervisor.alerts()]
    # A late automatic-start marker must not stop the newly admitted goal's
    # exploration merely because the operator used goal-with-explore.
    bridge._blocked_restart = (
        math.inf,
        exploration.end_state().ended,
        bridge.operator_epoch,
    )
    pose_at(bridge, 1.0, 0.0, 1.3)
    command = (
        {
            "type": "plan_objective",
            "objective": "navigate",
            "goal": {"x": 2.0, "y": 0.0, "z": 1.3},
            "explore_if_unknown": True,
        }
        if goal_with_explore
        else {"type": "explore", "enabled": True}
    )
    operator(
        bridge,
        {
            **command,
            "mission_id": current["mission_id"],
            "robot_map_epoch": 0,
            "map_run_id": "run-1",
        },
    )
    bridge._flight_tick()
    assert exploration.active
    assert bridge._blocked_retry.retries == 0
    assert not bridge._teleop_in_progress()
    assert toward_goal.active is goal_with_explore
    assert bool(requests) is goal_with_explore
    assert bridge.map_pose()["x"] == 1.0


def _drive_results(bridge, packets):
    import asyncio

    from adapters.session import dispatch_command

    results = []

    async def run():
        async def send(result):
            results.append(result.copy())

        for i, packet in enumerate(packets):
            await dispatch_command(
                bridge,
                {"type": "drive", "command_id": f"d{i}", **packet},
                asyncio.get_running_loop(),
                send,
            )

    asyncio.run(run())
    return results


@pytest.mark.parametrize("state", [LANDED, RETURNING])
def test_zero_drive_release_and_stop_are_never_refused_when_not_flying(
    drone_module, sim_module, state
):
    """DrivePanel sends drive(0, 0, 0) on release and on hardStop: with the
    drone landed or returning that is not a refused takeover (review-r1
    P2-3). A packet that actually moves still is."""
    bridge = make_bridge(drone_module, sim_module, state)
    results = _drive_results(
        bridge,
        [
            {"linear": 0.0, "angular": 0.0, "vertical": 0.0, "drive_stream": "stop"},
            {"linear": 0.0, "angular": 0.0, "vertical": 0.0},
        ],
    )
    assert results and all(r["outcome"] == "accepted" for r in results)
    warnings = " ".join(str(c) for c in bridge.node.get_logger().warning.call_args_list)
    assert "Takeover motion refused" not in warnings
    assert bridge.supervisor.state == state
    assert bridge._teleop_command is None

    moving = _drive_results(bridge, [{"linear": 0.5, "angular": 0.0, "vertical": 0.0}])
    assert moving[-1]["outcome"] == "refused"
    assert "teleop requires stable flight" in moving[-1]["reason"]
    assert bridge._teleop_command is None


@pytest.mark.parametrize("explicit_z", [None, 8.0])
def test_navigate_90m_away_never_borrows_ground_under_drone(
    drone_module, sim_module, monkeypatch, explicit_z
):
    bridge, requests, _current, navigate = flying_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch
    )
    bridge.supervisor._ground_z = 0.0
    goal = {"x": 90.0, "y": 0.0, "yaw": 0.0}
    if explicit_z is not None:
        goal["z"] = explicit_z
    navigate(goal)
    if explicit_z is None:
        assert not requests
        assert "no mapped ground or free space at that point yet" in str(
            bridge.node.get_logger().warning.call_args_list
        )
    else:
        assert len(requests) == 1
        assert requests[0].goal.position.z == pytest.approx(explicit_z)


def test_2d_navigate_replan_does_not_turn_current_altitude_into_explicit_height(
    drone_module, sim_module, monkeypatch
):
    def respond(request, count):
        if count == 1:
            from adapters.landing_ground import GroundPatchMap
            from adapters.test.test_objective_planning import Response, response_for

            bridge.ground = GroundPatchMap()
            stale = response_for(request)
            stale.status = Response.STALE_REVISION
            return stale
        return None

    bridge, requests, _current, navigate = flying_drone_with_objective_planner(
        drone_module, sim_module, monkeypatch, respond
    )
    navigate({"x": 2.0, "y": 0.0, "yaw": 0.0})
    assert len(requests) == 1
    assert bridge.nav_status == "failed"
    state = bridge.objective_planner.decorate_state({"nav_status": "failed"})
    assert "no mapped ground or free space" in state["nav_failure_reason"]


@pytest.mark.parametrize("identified", [False, True])
@pytest.mark.parametrize("continuation", [False, True])
def test_selector_wall_refusal_excludes_original_endpoint(
    drone_module, sim_module, monkeypatch, identified, continuation
):
    from adapters.test.test_drone_continuity import continuity_rig

    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    bridge.exploration.identified = identified
    exclusions = MagicMock()
    monkeypatch.setattr(
        drone_module, "shared_scouting_exclusions", lambda _: exclusions
    )
    bridge.obstacles.add_points(l_corner_walls(), (6.0, 0.0, 1.3))
    rig.fly(6.0, y=0.0)
    # The endpoint height is deliberately above the clamp: exclude MGG's
    # original goal, not the adjusted EGO endpoint.
    viewpoint = (10.0, 8.0, 3.0)
    generation = bridge.follow_path(scouting_route((6.0, 0.0, 1.3), viewpoint))
    route = bridge._goal_handle
    exclusions.record_failed_site.assert_not_called()
    rig.fly(6.5, speed=0.1, y=1.3)
    result = bridge.follow_path(
        scouting_route((6.5, 1.3, 1.3), viewpoint),
        expected_generation=generation,
        continues=route if continuation else None,
    )
    assert result is False if continuation else bridge.nav_status == "failed"
    if identified:
        exclusions.record_failed_site.assert_called_once_with(
            viewpoint, 0.75, "robot_4/odom", 60.0
        )
    else:
        exclusions.record_failed_site.assert_not_called()


def test_home_continuation_arrival_never_starts_landing(drone_module, sim_module):
    from dataclasses import replace

    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    generation = bridge._goal_generation
    bridge._route_objective = "return_home"
    bridge._return_generation = generation
    bridge._follow_path_display = (
        generation,
        replace(shaft_home(), objective_continuation=True),
    )
    bridge.supervisor.route_finished = Mock(return_value=[])
    bridge._finish_route("succeeded", generation)
    bridge.supervisor.route_finished.assert_not_called()
    assert bridge.supervisor.state == RETURNING
    assert bridge._return_generation == generation
    bridge._route_objective = "return_home"
    bridge._follow_path_display = (generation, shaft_home())
    bridge._finish_route("succeeded", generation)
    bridge.supervisor.route_finished.assert_called_once()


def test_home_prefix_energy_estimate_prices_unobserved_full_trail_conservatively(
    drone_module, sim_module
):
    from dataclasses import replace
    from types import SimpleNamespace

    bridge = make_bridge(drone_module, sim_module)
    prefix = replace(
        shaft_home(), objective_continuation=True, estimated_home_route_length_m=40
    )
    bridge.objective_planner = SimpleNamespace(
        probe_home_route=lambda: ("continuation", "", prefix)
    )
    bridge._probe_home_route(time.monotonic())
    bridge._home_probe.join(timeout=5)
    config = bridge.flight_config
    assert bridge._home_route_m == pytest.approx(
        40
        * config.cruise_mps
        / min(config.cruise_mps, config.climb_mps, config.descent_mps)
    )


def test_terminal_attempt_state_cannot_arrive_and_event_retires_exact_route(
    drone_module, sim_module
):
    import json
    from types import SimpleNamespace as NS
    from adapters.test.test_ego_link import ordered, state

    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    link, _ = ordered()
    bridge.ego_link = link
    bridge._ego_goal = link.send_goal("admitted endpoint")
    seq = bridge._ego_goal.sequence
    bridge._route_coverage_identity = ("session-a", "request-a", "goal-a")
    bridge._coverage_drone_attempt_pub = MagicMock()
    bridge._goal_handle.index = len(bridge._goal_handle.waypoints) - 1
    bridge.map_pose = lambda: {"x": 9.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_state = "PLANNING_FAILED"
    link.on_command_state(state(seq, seq, "PLANNING_FAILED"))
    bridge._ego_tick()
    assert bridge.nav_status == "active"
    bridge._coverage_drone_attempt_pub.publish.assert_not_called()
    event = dict(
        planner_epoch=9,
        attempt_sequence=1,
        command_sequence=seq,
        goal_sequence=seq,
        terminal=True,
        outcome="geometric_failure",
        reason="ego_initial_geometric_exhaustion",
    )
    bridge._on_ego_attempt_outcome(NS(data=json.dumps(event)))
    bridge._ego_tick()
    assert bridge.nav_status == "failed"
    assert bridge._goal_handle is None
    message = bridge._coverage_drone_attempt_pub.publish.call_args.args[0]
    payload = json.loads(message.data)
    assert (payload["session_id"], payload["request_id"], payload["goal_id"]) == (
        "session-a",
        "request-a",
        "goal-a",
    )
    assert payload["ego_command_sequence"] == payload["ego_goal_sequence"] == seq
    bridge._on_ego_attempt_outcome(NS(data=json.dumps(event)))
    bridge._ego_tick()
    assert bridge._coverage_drone_attempt_pub.publish.call_count == 1


def test_late_terminal_event_cannot_finish_a_newer_route(drone_module, sim_module):
    import json
    from types import SimpleNamespace as NS
    from adapters.test.test_ego_link import ordered, state

    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    link, _ = ordered()
    bridge.ego_link = link
    old = link.send_goal("old admission")
    bridge._ego_goal = link.send_goal("new admission")
    current = bridge._ego_goal.sequence
    bridge._route_coverage_identity = ("session", "new-request", "new-goal")
    bridge._coverage_drone_attempt_pub = MagicMock()
    route = bridge._goal_handle
    generation = bridge._goal_generation
    bridge._ego_state = "PLANNING_FAILED"
    link.on_command_state(state(current, current, "PLANNING_FAILED"))
    bridge._on_ego_attempt_outcome(
        NS(
            data=json.dumps(
                dict(
                    planner_epoch=9,
                    attempt_sequence=1,
                    command_sequence=old.sequence,
                    goal_sequence=old.sequence,
                    terminal=True,
                    outcome="geometric_failure",
                    reason="ego_initial_geometric_exhaustion",
                )
            )
        )
    )
    bridge._ego_tick()
    assert bridge._goal_handle is route
    assert bridge._goal_generation == generation
    assert bridge.nav_status == "active"
    bridge._coverage_drone_attempt_pub.publish.assert_not_called()


@pytest.mark.parametrize(
    "dx,dz,stale,wrong_frame",
    [
        (0.0, 0.0, False, False),
        (0.4, 0.0, False, False),
        (0.0, 2.0, False, False),
        (1.0, 0.0, True, False),
        (1.0, 0.0, False, True),
    ],
)
def test_scouting_arrival_without_fresh_xy_progress_retains_failed_sites(
    drone_module, sim_module, monkeypatch, dx, dz, stale, wrong_frame
):
    bridge = make_bridge(drone_module, sim_module)
    exclusions = MagicMock()
    monkeypatch.setattr(
        drone_module, "shared_scouting_exclusions", lambda _: exclusions
    )
    bridge._record_failed_site((9.0, 2.0, 1.3), 0.75, "robot_4/odom")
    # A successful route can finish inside arrival tolerance without translating.
    generation = bridge.follow_path(plan())
    bridge.map_pose = lambda: {"x": 1.0 + dx, "y": 2.0, "z": 1.3 + dz, "yaw": 0.0}
    bridge._odom_at = time.monotonic() - (1.0 if stale else 0.0)
    if wrong_frame:
        bridge.navigation_frame = "replacement/odom"
    bridge._finish_route("succeeded", generation)
    assert bridge.nav_status == "succeeded"
    exclusions.clear_failed_sites.assert_not_called()


def test_scouting_progress_is_measured_from_latest_refusal(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    exclusions = MagicMock()
    monkeypatch.setattr(
        drone_module, "shared_scouting_exclusions", lambda _: exclusions
    )
    bridge._record_failed_site((9.0, 2.0, 1.3), 0.75, "robot_4/odom")
    bridge.map_pose = lambda: {"x": 2.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._record_failed_site((10.0, 2.0, 1.3), 0.75, "robot_4/odom")
    # The same progress hook handles an accepted lookahead continuation.
    bridge._scouting_progressed()
    exclusions.clear_failed_sites.assert_not_called()
    bridge.map_pose = lambda: {"x": 2.75, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._odom_at = time.monotonic()
    bridge._scouting_progressed()
    exclusions.clear_failed_sites.assert_called_once_with()


def test_scouting_unknown_refusal_pose_never_establishes_progress(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    exclusions = MagicMock()
    monkeypatch.setattr(
        drone_module, "shared_scouting_exclusions", lambda _: exclusions
    )
    bridge._odom_at = None
    bridge._record_failed_site((9.0, 2.0, 1.3), 0.75, "robot_4/odom")
    bridge.map_pose = lambda: {"x": 4.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._odom_at = time.monotonic()
    bridge._scouting_progressed()
    exclusions.clear_failed_sites.assert_not_called()


def test_scouting_lookahead_does_not_erase_a_new_wall_refusal(
    drone_module, sim_module, monkeypatch
):
    from adapters.test.test_drone_continuity import continuity_rig, level_plan

    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    generation = bridge.follow_path(level_plan(1.0, 5.0))
    rig.ego(10, "EXEC_TRAJ")
    bridge._ego_tick()
    rig.fly(3.5)
    route = bridge.lookahead_route()
    exclusions = MagicMock()
    monkeypatch.setattr(
        drone_module, "shared_scouting_exclusions", lambda _: exclusions
    )
    bridge._record_failed_site((12.0, -1.0, 1.3), 0.75, "robot_4/odom")
    assert (
        bridge.follow_path(
            level_plan(3.5, 9.5, revision=2),
            expected_generation=generation,
            continues=route,
        )
        == generation
    )
    assert bridge._goal_handle is not route
    assert bridge.flight_counters()["continuations"] == 1
    exclusions.clear_failed_sites.assert_not_called()


def wall_feedback_rig(drone_module, sim_module):
    from dataclasses import replace

    bridge = make_bridge(drone_module, sim_module)
    bridge.obstacles.add_points(side_wall(), (4.76, -1.0, 1.3))
    bridge.map_pose = lambda: {"x": 4.76, "y": -1.0, "z": 1.3, "yaw": 0.0}
    bridge._objectives[0] = "explore"
    bridge.exploration = MagicMock(identified=True)
    bridge._coverage_drone_attempt_pub = MagicMock()
    path = replace(
        beyond_the_wall(-1.0),
        session_id="flight",
        request_id="wall-request",
        goal_id=101,
    )
    return bridge, path


def test_wall_feedback_precedes_retry_and_preserves_unflown_guard(
    drone_module, sim_module
):
    import json

    bridge, path = wall_feedback_rig(drone_module, sim_module)
    order = []
    bridge._coverage_drone_attempt_pub.publish.side_effect = lambda _: order.append(
        "feedback"
    )
    bridge.exploration.controller_finished.side_effect = lambda: order.append(
        "finished"
    )
    assert bridge.follow_path(path, expected_generation=0) == 0
    assert order == ["feedback", "finished"]
    message = bridge._coverage_drone_attempt_pub.publish.call_args.args[0]
    assert json.loads(message.data) == dict(
        session_id="flight",
        request_id="wall-request",
        goal_id=101,
        terminal=False,
        reason="adapter_preflight_wall_refusal",
    )
    assert bridge.nav_status == "failed" and bridge._goal_handle is None
    assert bridge._nav_failure_reason.startswith("route refused before flight")
    bridge._send_ego_goal.assert_not_called()


@pytest.mark.parametrize(
    "rejection",
    [
        "generation",
        "expired",
        "pre_submit",
        "identity",
        "legacy",
        "unscoped",
        "stale_continuation",
        "health",
        "pending",
        "band",
    ],
)
def test_wall_feedback_requires_current_identified_submission(
    drone_module, sim_module, rejection
):
    from dataclasses import replace

    bridge, path = wall_feedback_rig(drone_module, sim_module)
    kwargs = dict(expected_generation=0)
    if rejection == "generation":
        kwargs["expected_generation"] = 7
    elif rejection == "expired":
        kwargs["not_after"] = -1
    elif rejection == "pre_submit":
        kwargs["pre_submit"] = lambda: False
    elif rejection == "identity":
        path = replace(path, request_id="")
    elif rejection == "legacy":
        bridge.exploration.identified = False
    elif rejection == "unscoped":
        kwargs.clear()
    elif rejection == "health":
        bridge._ego_status = lambda _: ("planner down", 0)
    elif rejection == "pending":
        bridge._pending_occupied_start = lambda: True
    elif rejection == "band":
        object.__setattr__(bridge.flight_config, "height_band_m", (1.2, 1.3))
    elif rejection == "stale_continuation":
        kwargs["continues"] = object()
    bridge.follow_path(path, **kwargs)
    bridge._coverage_drone_attempt_pub.publish.assert_not_called()
    bridge._send_ego_goal.assert_not_called()


@pytest.mark.parametrize("callback_result", [None, True, False])
def test_wall_feedback_for_current_continuation_preserves_dispatch_callback(
    drone_module, sim_module, callback_result
):
    from types import SimpleNamespace

    bridge, path = wall_feedback_rig(drone_module, sim_module)
    route = SimpleNamespace(waypoints=((4.76, -0.5, 1.3),))
    bridge._goal_handle = route
    bridge.nav_status = "active"
    bridge._route_objective = "explore"
    callback = (
        None if callback_result is None else MagicMock(return_value=callback_result)
    )
    assert (
        bridge.follow_path(
            path, expected_generation=0, continues=route, pre_submit=callback
        )
        is False
    )
    assert bridge._goal_handle is route and bridge.nav_status == "active"
    bridge._send_ego_goal.assert_not_called()
    bridge.exploration.controller_finished.assert_not_called()
    if callback is None:
        bridge._coverage_drone_attempt_pub.publish.assert_called_once()
    else:
        callback.assert_not_called()
        bridge._coverage_drone_attempt_pub.publish.assert_not_called()


def test_an_occupied_start_without_crumbs_or_room_above_moves_away_from_the_wall(
    drone_module, sim_module
):
    """fleet24: no recent corridor to retrace and no fresh scan to climb on,
    the drone hovered at an occupied start for 20 minutes. It now moves
    straight away from the seen cells round it, when that leaves them all."""
    from adapters.drone_retreat import ESCAPE

    bridge = make_bridge(drone_module, sim_module)
    hover = beside_a_pillar(bridge)  # the pillar's face 0.1 m away, +y
    bridge._latest_points = None  # nothing seen above: no climb
    now = time.monotonic()
    bridge._odom_at = now
    bridge._colliding = False
    target = bridge._climb_out(
        now, hover, 0, "no recent continuous collision-free corridor"
    )
    assert bridge._retreat.kind == ESCAPE
    assert target is not None and target[1] < hover[1]
    assert bridge._retreat.length_m == pytest.approx(drone_module.OCCUPIED_ESCAPE_M)


@pytest.mark.parametrize("planner", ["ego", "mgg"])
def test_a_local_path_home_arrival_starts_landing(drone_module, sim_module, planner):
    """MGG-flown local paths end through the executor's nav status, never
    _finish_route: the flight tick hands their arrival home to the
    supervisor. EGO's arrivals keep going through _finish_route."""
    from dataclasses import replace

    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.flight_config = replace(bridge.flight_config, planner=planner)
    bridge._return_generation = bridge._goal_generation
    bridge._goal_handle = None
    bridge.nav_status = "succeeded"
    bridge.supervisor.route_finished = Mock(return_value=[])
    bridge._flight_tick()
    if planner == "mgg":
        bridge.supervisor.route_finished.assert_called_once()
        _inputs, objective, succeeded, _site = (
            bridge.supervisor.route_finished.call_args.args
        )
        assert (objective, succeeded) == ("return_home", True)
        assert bridge._return_generation is None
    else:
        bridge.supervisor.route_finished.assert_not_called()


def test_explore_auto_takeoff_when_landed(drone_module, sim_module):
    """Starting fleet exploration on a landed drone automatically initiates
    takeoff when space above is clear, and stays safely landed if blocked."""
    from adapters.flight_supervisor import TAKING_OFF

    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge._space_above_clear = lambda inputs: True
    bridge.prepare_operator_exploration()
    assert bridge.supervisor.state == TAKING_OFF

    blocked = make_bridge(drone_module, sim_module, state=LANDED)
    blocked._space_above_clear = lambda inputs: False
    blocked.prepare_operator_exploration()
    assert blocked.supervisor.state == LANDED
