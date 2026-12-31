"""Drone teleoperation as a moving position setpoint."""

import math

import pytest

from adapters.drone_config import DroneConfig
from adapters.drone_teleop import (
    TELEOP_ACCEL_MPS2,
    TELEOP_LEAD_S,
    TELEOP_RELEASE_S,
    TELEOP_STOP_S,
    TELEOP_YAW_ACCEL_RPS2,
    TeleopCommand,
    TeleopSetpoint,
    teleop_command,
)

CONFIG = DroneConfig()


def test_commands_are_held_within_the_teleop_limits():
    assert teleop_command(9.0, -9.0, 9.0, CONFIG) == TeleopCommand(
        CONFIG.teleop_mps, -CONFIG.teleop_yaw_rate_rps, CONFIG.climb_mps
    )
    assert teleop_command(0, 0, -9.0, CONFIG).climb_mps == -CONFIG.descent_mps
    assert teleop_command(float("nan"), "x", None, CONFIG) == TeleopCommand(
        0.0, 0.0, 0.0
    )
    assert not teleop_command(0, 0, 0, CONFIG).moving
    assert teleop_command(0, 0, 0.2, CONFIG).moving


def test_move_up_ramps_the_reference_and_the_setpoint_leads_it():
    """Lane drone-smooth: the reference's climb rate ramps at
    TELEOP_ACCEL_MPS2 and the setpoint leads it by TELEOP_LEAD_S of it."""
    teleop = TeleopSetpoint()
    teleop.start((1.0, 2.0, 1.3, 0.0), now=0.0)
    hold = teleop.step(0.1, (1.0, 2.0, 1.3, 0.0), TeleopCommand(0.0, 0.0, 0.8), 0.0)
    assert (hold.x, hold.y, hold.yaw) == (1.0, 2.0, 0.0)
    climb = TELEOP_ACCEL_MPS2 * 0.1
    assert hold.z == pytest.approx(1.3 + climb * 0.1 + climb * TELEOP_LEAD_S)
    here = (1.0, 2.0, 1.3, 0.0)
    for i in range(2, 40):  # the drone keeps up with the reference
        hold = teleop.step(i * 0.1, here, TeleopCommand(0.0, 0.0, 0.8), 0.0)
        here = (1.0, 2.0, hold.z - 0.8 * TELEOP_LEAD_S, 0.0)
    assert teleop._vel[2] == pytest.approx(0.8)


def test_forward_follows_the_heading_and_turns_at_the_yaw_rate():
    teleop = TeleopSetpoint(leash_m=2.0)  # the lead within the leash
    here = (0.0, 0.0, 1.3, math.pi / 2)
    teleop.start(here, now=0.0, velocity=(0.0, 1.0, 0.0))  # already flying
    hold = teleop.step(0.2, here, TeleopCommand(1.0, 0.5, 0.0), None)
    rate = min(0.5, TELEOP_YAW_ACCEL_RPS2 * 0.2)  # ramped, up to the command
    heading = math.pi / 2 + rate * 0.2
    assert hold.yaw == pytest.approx(heading)
    vx, vy, _vz = teleop._vel
    assert math.hypot(vx, vy) == pytest.approx(1.0, abs=1e-6)
    assert math.atan2(vy, vx) == pytest.approx(heading)
    assert hold.x == pytest.approx(0.2 * vx + vx * TELEOP_LEAD_S)
    assert hold.y == pytest.approx(0.2 * vy + vy * TELEOP_LEAD_S)
    assert hold.z == pytest.approx(1.3)


def test_a_drive_resumes_from_the_drones_speed():
    teleop = TeleopSetpoint(leash_m=2.0)
    teleop.start((0.0, 0.0, 1.3, 0.0), now=0.0, velocity=(0.9, 0.0, 0.0))
    hold = teleop.step(0.05, (0.0, 0.0, 1.3, 0.0), TeleopCommand(1.0, 0.0, 0.0), None)
    assert hold.x == pytest.approx(0.05 * 0.975 + 0.975 * TELEOP_LEAD_S)
    # Never faster than the leash allows the lead.
    fast = TeleopSetpoint()
    fast.start((0.0, 0.0, 1.3, 0.0), now=0.0, velocity=(3.0, 0.0, 0.0))
    assert fast._vel == pytest.approx((1.0, 0.0, 0.0))


def test_a_release_holds_the_stop_point_ahead_of_a_moving_drone():
    """Not the drone's pose, which it overshoots and flies back to."""
    teleop = TeleopSetpoint()
    teleop.start((0.0, 0.0, 1.3, 0.4), now=0.0)
    hold = teleop.release((2.0, 0.0, 1.3, 0.3), (1.0, 0.0, 0.5), TELEOP_RELEASE_S)
    assert (hold.x, hold.y) == pytest.approx((2.0 + TELEOP_RELEASE_S, 0.0))
    assert hold.z == pytest.approx(1.3 + 0.5 * TELEOP_RELEASE_S)
    assert hold.yaw == 0.4  # where the setpoint faced
    assert not teleop.active
    # A drone that does not move (held by a wall), or unknown speed: its pose.
    still = TeleopSetpoint().release((2.0, 1.0, 1.3, 0.3), None, TELEOP_STOP_S)
    assert (still.x, still.y, still.z, still.yaw) == (2.0, 1.0, 1.3, 0.3)
    # Within the leash, and not below the ground clearance.
    far = TeleopSetpoint().release((0.0, 0.0, 0.8, 0.0), (5.0, 0.0, -2.0), 1.0, 0.0)
    assert far.x == pytest.approx(1.0) and far.z == pytest.approx(0.5)


def test_the_setpoint_stays_on_a_leash_to_a_drone_held_back():
    teleop = TeleopSetpoint(leash_m=1.0)
    here = (0.0, 0.0, 1.3, 0.0)  # against a wall: the drone does not move
    teleop.start(here, now=0.0)
    for i in range(1, 51):
        hold = teleop.step(i * 0.1, here, TeleopCommand(1.0, 0.0, 0.8), None)
    assert hold.x == pytest.approx(1.0) and hold.z == pytest.approx(2.3)


def test_move_down_stops_short_of_observed_ground_but_not_over_a_shaft():
    here = (0.0, 0.0, 0.7, 0.0)
    down = TeleopCommand(0.0, 0.0, -0.4)
    teleop = TeleopSetpoint(clearance_m=0.5)
    teleop.start(here, now=0.0)
    assert teleop.step(0.2, here, down, 0.15).z == pytest.approx(0.65)
    shaft = TeleopSetpoint(clearance_m=0.5)
    shaft.start(here, now=0.0)
    descent = TELEOP_ACCEL_MPS2 * 0.2
    assert shaft.step(0.2, here, down, None).z == pytest.approx(
        0.7 - descent * 0.2 - descent * TELEOP_LEAD_S
    )


@pytest.mark.parametrize("ground_z", [0.7, 3.0])
def test_an_overhang_cell_does_not_raise_the_teleop_setpoint(ground_z):
    here = (0, 0, 0.7, 0)
    teleop = TeleopSetpoint()
    teleop.start(here, now=0.0)
    hold = teleop.step(0.2, here, TeleopCommand(0, 0, -0.4), ground_z)
    descent = TELEOP_ACCEL_MPS2 * 0.2
    assert hold.z == pytest.approx(0.7 - descent * 0.2 - descent * TELEOP_LEAD_S)


def test_ground_clearance_never_overrides_the_vertical_leash():
    here = (0, 0, 0.7, 0)
    teleop = TeleopSetpoint(leash_m=0.1, clearance_m=0.5)
    teleop.start(here, now=0.0)
    hold = teleop.step(0.2, here, TeleopCommand(0, 0, -0.4), 0.65)
    assert hold.z == pytest.approx(0.8)


def test_a_late_step_moves_at_most_max_step():
    teleop = TeleopSetpoint()
    teleop.start((0.0, 0.0, 1.3, 0.0), now=0.0)
    hold = teleop.step(5.0, (0.0, 0.0, 1.3, 0.0), TeleopCommand(0.0, 0.0, 0.8), None)
    climb = TELEOP_ACCEL_MPS2 * 0.2
    assert hold.z == pytest.approx(1.3 + climb * 0.2 + climb * TELEOP_LEAD_S)
    teleop.stop()
    assert not teleop.active


def test_reanchor_stops_only_the_released_axes_at_their_stop_points():
    """Task 15 carry 4 (Task 14 M-4), at the stop point (lane drone-smooth):
    the drone's pose when it does not move."""
    setpoint = TeleopSetpoint(leash_m=1.0)
    setpoint.start((0.0, 0.0, 1.0, 0.3), 0.0)
    setpoint.step(0.2, (0.0, 0.0, 1.0, 0.3), TeleopCommand(1.0, 0.0, 0.5), None)
    climbing = setpoint._ref[2]
    setpoint.reanchor((0.05, 0.0, 1.02, 0.0), horizontal=True)
    (x, y, z), (vx, vy, vz) = setpoint._ref, setpoint._vel
    assert (x, y, vx, vy) == (0.05, 0.0, 0.0, 0.0)
    assert z == pytest.approx(climbing) and vz > 0.0 and setpoint._yaw == 0.3
    setpoint.reanchor((0.05, 0.0, 1.02, 0.0), vertical=True, velocity=(0, 0, 0.5))
    assert setpoint._ref[2] == pytest.approx(1.02 + 0.5 * TELEOP_RELEASE_S)
    assert setpoint._vel == (0.0, 0.0, 0.0)
    setpoint.stop()
    setpoint.reanchor((1.0, 1.0, 1.0, 0.0), horizontal=True, vertical=True)
    assert not setpoint.active
