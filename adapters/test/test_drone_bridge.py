"""The simulated drone's adapter, without a ROS graph."""

import importlib
import threading
import time
from unittest.mock import MagicMock

import numpy as np
import pytest

from adapters.drone_battery import DroneBattery
from adapters.drone_config import DroneConfig
from adapters.drone_teleop import TeleopSetpoint
from adapters.ego_route import EgoRoute
from adapters.exploration import PlannerPath, PlannerPose
from adapters.flight_state import FLYING, LANDED, LANDING, RETURNING
from adapters.flight_supervisor import LANDED_REASON, FlightSupervisor, Hold
from adapters.landing_ground import GroundPatchMap


@pytest.fixture(scope="module")
def drone_module(sim_module):
    module = importlib.import_module("drone_bridge")
    yield module
    import sys

    sys.modules.pop("drone_bridge", None)


def make_bridge(drone_module, sim_module, state=FLYING):
    bridge = drone_module.DroneBridge.__new__(drone_module.DroneBridge)
    bridge.id = "robot_4"
    bridge.t0 = time.monotonic()
    bridge.navigation_frame = "robot_4/odom"
    bridge.node = MagicMock()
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
    bridge.supervisor = FlightSupervisor(config, battery, time.monotonic())
    bridge.supervisor._machine.state = state
    bridge.ground = GroundPatchMap()
    bridge.lidar_z = -0.08
    bridge._latest_points = None
    bridge._ego_state = "WAIT_TARGET"
    bridge._armed = state != LANDED
    bridge._colliding = False
    bridge._setpoints_lost = False
    bridge._velocity = (0.0, 0.0, 0.0)
    bridge._pad = (0.0, 0.0, 0.125)
    bridge._home_route_m = None
    bridge._home_probe = None
    bridge._next_home_probe = 0.0
    bridge._objectives = {}
    bridge._route_objective = None
    bridge._return_generation = None
    bridge.teleop = TeleopSetpoint()
    bridge._teleop_command = None
    bridge._last_drive_at = 0.0
    bridge.map_pose = lambda: {"x": 1.0, "y": 2.0, "z": 1.3, "yaw": 0.5}
    for name in (
        "_publish_source",
        "_publish_setpoint",
        "_publish_arm",
        "_send_ego_goal",
        "_publish_ego_cancel",
        "_reset_route_watchdog",
    ):
        setattr(bridge, name, MagicMock())
    return bridge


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
    bridge._send_ego_goal.assert_called_once_with((5.0, 2.0, 2.5))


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


def test_an_ego_failure_fails_the_route_for_replanning(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    route = bridge._goal_handle
    route._planning_since = time.monotonic() - 10.0
    bridge._ego_state = "GEN_NEW_TRAJ"
    bridge._ego_tick()
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith("trajectory failed")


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
    bridge._fly_home.assert_called_once_with()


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


def test_state_carries_flight_telemetry_and_height(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.objective_planner = None
    state = bridge.state()
    assert state["pose"]["z"] == 1.3
    assert state["flight"]["state"] == FLYING
    assert state["battery"] == pytest.approx(1.0)
    assert "flight" in bridge.capabilities()
