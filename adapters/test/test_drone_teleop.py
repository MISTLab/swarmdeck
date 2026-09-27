"""Drone teleoperation as a moving position setpoint."""

import math

import pytest

from adapters.drone_config import DroneConfig
from adapters.drone_teleop import TeleopCommand, TeleopSetpoint, teleop_command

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


def test_move_up_raises_the_setpoint_at_the_climb_rate():
    teleop = TeleopSetpoint()
    teleop.start((1.0, 2.0, 1.3, 0.0), now=0.0)
    hold = teleop.step(0.1, (1.0, 2.0, 1.3, 0.0), TeleopCommand(0.0, 0.0, 0.8), 0.0)
    assert (hold.x, hold.y, hold.yaw) == (1.0, 2.0, 0.0)
    assert hold.z == pytest.approx(1.38)


def test_forward_follows_the_heading_and_turns_at_the_yaw_rate():
    teleop = TeleopSetpoint()
    here = (0.0, 0.0, 1.3, math.pi / 2)
    teleop.start(here, now=0.0)
    hold = teleop.step(0.2, here, TeleopCommand(1.0, 0.5, 0.0), None)
    heading = math.pi / 2 + 0.1
    assert hold.yaw == pytest.approx(heading)
    assert hold.x == pytest.approx(0.2 * math.cos(heading))
    assert hold.y == pytest.approx(0.2 * math.sin(heading))
    assert hold.z == pytest.approx(1.3)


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
    assert shaft.step(0.2, here, down, None).z == pytest.approx(0.62)


@pytest.mark.parametrize("ground_z", [0.7, 3.0])
def test_an_overhang_cell_does_not_raise_the_teleop_setpoint(ground_z):
    here = (0, 0, 0.7, 0)
    teleop = TeleopSetpoint()
    teleop.start(here, now=0.0)
    hold = teleop.step(0.2, here, TeleopCommand(0, 0, -0.4), ground_z)
    assert hold.z == pytest.approx(0.62)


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
    assert hold.z == pytest.approx(1.3 + 0.8 * 0.2)
    teleop.stop()
    assert not teleop.active


def test_reanchor_brings_only_the_released_axes_back_to_the_drone():
    """Task 15 carry 4 (Task 14 M-4)."""
    setpoint = TeleopSetpoint(leash_m=1.0)
    setpoint.start((0.0, 0.0, 1.0, 0.3), 0.0)
    setpoint.step(0.2, (0.0, 0.0, 1.0, 0.3), TeleopCommand(1.0, 0.0, 0.5), None)
    setpoint.reanchor((0.05, 0.0, 1.02, 0.0), horizontal=True)
    x, y, z, yaw = setpoint._target
    assert (x, y) == (0.05, 0.0) and z == pytest.approx(1.1) and yaw == 0.3
    setpoint.reanchor((0.05, 0.0, 1.02, 0.0), vertical=True)
    assert setpoint._target == (0.05, 0.0, 1.02, 0.3)
    setpoint.stop()
    setpoint.reanchor((1.0, 1.0, 1.0, 0.0), horizontal=True, vertical=True)
    assert not setpoint.active
