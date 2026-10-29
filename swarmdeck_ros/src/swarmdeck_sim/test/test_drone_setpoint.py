"""The setpoint relay between EGO-Planner and the simulated drone."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
from drone_setpoint import (  # noqa: E402
    SOURCE_ADAPTER,
    SOURCE_EGO,
    SOURCE_FOLLOWER,
    STATUS_ADAPTER,
    STATUS_EGO,
    STATUS_FOLLOWER,
    STATUS_LOST,
    STATUS_WAITING,
    EgoCommand,
    Setpoint,
    SetpointRelay,
)


def command(x, trajectory_id=5, vx=0.0):
    return EgoCommand(x, 0.0, 1.2, vx, 0.0, 0.0, 0.1, trajectory_id)


def test_adapter_setpoints_pass_through():
    relay = SetpointRelay()
    assert relay.output(0.0) == (None, STATUS_ADAPTER)
    relay.adapter_setpoint(Setpoint(1.0, 2.0, 1.2, 0.0), 0.0)
    assert relay.output(0.1) == (Setpoint(1.0, 2.0, 1.2, 0.0), STATUS_ADAPTER)
    # EGO commands are ignored while the adapter owns the drone.
    relay.ego_command(command(9.0), 0.1)
    assert relay.output(0.2)[0] == Setpoint(1.0, 2.0, 1.2, 0.0)


def test_switching_to_ego_waits_for_a_new_trajectory():
    """traj_server repeats its last trajectory's end forever; that end may be
    wherever the drone was before it landed. Only a newer trajectory flies."""
    relay = SetpointRelay()
    relay.adapter_setpoint(Setpoint(0.0, 0.0, 1.2, 0.0), 0.0)
    relay.ego_command(command(30.0, trajectory_id=5), 0.0)
    relay.set_source(SOURCE_EGO, 0.1)
    relay.ego_command(command(30.0, trajectory_id=5), 0.2)
    assert relay.output(0.2) == (Setpoint(0.0, 0.0, 1.2, 0.0), STATUS_WAITING)
    relay.ego_command(command(0.5, trajectory_id=6), 0.3)
    assert relay.output(0.3) == (Setpoint(0.5, 0.0, 1.2, 0.1), STATUS_EGO)
    assert relay.source == SOURCE_EGO


def test_ego_targets_lead_along_the_commanded_velocity():
    relay = SetpointRelay(lead_s=1.0)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0, vx=5.0), 0.0)
    target, status = relay.output(0.01)
    assert status == STATUS_EGO
    assert target.x == pytest.approx(7.0)


def test_lost_setpoints_hold_the_last_position_without_lead():
    relay = SetpointRelay(lead_s=1.0, timeout_s=0.5)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0, vx=5.0), 0.0)
    assert relay.output(0.6) == (Setpoint(2.0, 0.0, 1.2, 0.1), STATUS_LOST)
    # A fresh command resumes.
    relay.ego_command(command(2.1, vx=0.0, trajectory_id=6), 0.7)
    assert relay.output(0.7)[1] == STATUS_EGO


def test_non_finite_ego_commands_are_dropped_and_hold_continues():
    relay = SetpointRelay(timeout_s=0.5)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0), 0.0)
    relay.ego_command(EgoCommand(math.nan, 0.0, 1.2, 0.0, 0.0, 0.0, 0.0, 9), 0.1)
    relay.ego_command(EgoCommand(3.0, 0.0, math.inf, 0.0, 0.0, 0.0, 0.0, 9), 0.2)
    assert relay.output(0.3) == (Setpoint(2.0, 0.0, 1.2, 0.1), STATUS_EGO)
    assert relay.output(0.6) == (Setpoint(2.0, 0.0, 1.2, 0.1), STATUS_LOST)


def test_back_to_the_adapter_hands_over_at_once():
    relay = SetpointRelay()
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0), 0.0)
    relay.adapter_setpoint(Setpoint(1.0, 1.0, 1.0, 0.0), 0.1)
    relay.set_source(SOURCE_ADAPTER, 0.1)
    assert relay.output(0.1) == (Setpoint(1.0, 1.0, 1.0, 0.0), STATUS_ADAPTER)


def test_unknown_source_is_refused():
    with pytest.raises(ValueError):
        SetpointRelay().set_source("px4", 0.0)


def test_a_restarted_ego_is_followed_although_its_trajectory_ids_start_again():
    """Task 15 F5: EGO numbers its trajectories from the start again after a
    restart. The relay, which outlived it, must not keep waiting for an id
    above the old process's last one."""
    relay = SetpointRelay()
    relay.adapter_setpoint(Setpoint(0.0, 0.0, 1.2, 0.0), 0.0)
    relay.ego_command(command(30.0, trajectory_id=40), 0.0)
    relay.set_source(SOURCE_EGO, 0.1)
    relay.ego_command(command(30.0, trajectory_id=40), 0.2)
    assert relay.output(0.2)[1] == STATUS_WAITING
    # EGO restarts and plans the goal again.
    relay.ego_command(command(0.5, trajectory_id=1), 3.0)
    assert relay.output(3.0) == (Setpoint(0.5, 0.0, 1.2, 0.1), STATUS_EGO)
    relay.ego_command(command(0.6, trajectory_id=2), 3.1)
    assert relay.output(3.1) == (Setpoint(0.6, 0.0, 1.2, 0.1), STATUS_EGO)


def test_a_restart_while_flying_is_followed():
    relay = SetpointRelay()
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0, trajectory_id=40), 0.0)
    relay.ego_command(command(0.7, trajectory_id=1), 2.0)
    assert relay.output(2.0) == (Setpoint(0.7, 0.0, 1.2, 0.1), STATUS_EGO)


def test_a_restart_before_the_switch_keeps_the_gate_on_the_new_numbering():
    """The restarted EGO's repeated trajectory end still counts as old."""
    relay = SetpointRelay()
    relay.adapter_setpoint(Setpoint(0.0, 0.0, 1.2, 0.0), 0.0)
    relay.ego_command(command(30.0, trajectory_id=40), 0.0)
    relay.ego_command(command(9.0, trajectory_id=2), 1.0)  # restarted, then idle
    relay.set_source(SOURCE_EGO, 1.1)
    relay.ego_command(command(9.0, trajectory_id=2), 1.2)
    assert relay.output(1.2) == (Setpoint(0.0, 0.0, 1.2, 0.0), STATUS_WAITING)
    relay.ego_command(command(0.5, trajectory_id=3), 1.3)
    assert relay.output(1.3) == (Setpoint(0.5, 0.0, 1.2, 0.1), STATUS_EGO)


def test_vertical_fallback_lead_is_bounded():
    relay = SetpointRelay(lead_s=1.0)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(EgoCommand(0, 0, 2.5, 0, 0, 3.0, 0, 1), 0.0)
    assert relay.output(0.1)[0].z == pytest.approx(2.8)


def test_fallback_is_clamped_to_current_ground_relative_band():
    relay = SetpointRelay(lead_s=1.0)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.flight_band(0.92, 2.62, 0.0)
    relay.ego_command(EgoCommand(0, 0, 2.5, 0, 0, 3.0, 0, 1), 0.0)
    assert relay.output(0.1)[0].z == pytest.approx(2.62)
    relay.flight_band(-4.08, -2.38, 0.2)
    relay.ego_command(EgoCommand(0, 0, -3.9, 0, 0, -3.0, 0, 2), 0.2)
    assert relay.output(0.3)[0].z == pytest.approx(-4.08)


def test_lead_samples_the_spline_and_stops_at_its_endpoint():
    from drone_setpoint import EgoTrajectory

    # A cubic Bezier arch; linear velocity extrapolation would leave the arch.
    traj = EgoTrajectory(
        7,
        100.0,
        3,
        (0, 0, 0, 0, 2, 2, 2, 2),
        ((0, 0, 1), (0, 0, 2.6), (2, 0, 2.6), (2, 0, 1)),
    )
    relay = SetpointRelay(lead_s=1.0)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.trajectory(traj)
    relay.ego_command(EgoCommand(0, 0, 1, 0, 0, 3, 0, 7, 100.0), 0.0)
    p, _ = relay.output(0.1)
    assert (p.x, p.y, p.z) == pytest.approx((1, 0, 2.2))
    relay.ego_command(EgoCommand(1.9, 0, 1.2, 3, 0, -3, 0, 7, 101.9), 0.2)
    p, _ = relay.output(0.3)
    assert (p.x, p.y, p.z) == pytest.approx((2, 0, 1))
    # Wrong trajectory id (DDS ordering/restart): bounded fallback, not old path.
    relay.ego_command(EgoCommand(10, 0, 2, 0, 0, 3, 0, 8, 102.0), 0.4)
    assert relay.output(0.4)[0].z == pytest.approx(2.3)


def test_malformed_spline_is_rejected():
    from drone_setpoint import EgoTrajectory

    with pytest.raises(ValueError):
        EgoTrajectory(1, 0.0, 3, (0, 1), ((0, 0, 1),))


@pytest.mark.parametrize(
    "band, vz, expected",
    [
        ((4.0, 6.0), 3.0, 2.3),
        ((4.0, 6.0), -3.0, 2.0),
        ((-5.0, -3.0), -3.0, 1.7),
        ((-5.0, -3.0), 3.0, 2.0),
    ],
)
def test_fallback_never_jumps_to_a_band_that_shifted_away(band, vz, expected):
    relay = SetpointRelay(lead_s=1.0)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.flight_band(*band, 0.0)
    relay.ego_command(EgoCommand(0, 0, 2.0, 0, 0, vz, 0, 1), 0.0)
    assert relay.output(0.1)[0].z == pytest.approx(expected)


@pytest.mark.parametrize("stamp", [99.9, 102.51])
def test_a_matching_id_outside_the_splines_time_window_uses_fallback(stamp):
    from drone_setpoint import EgoTrajectory

    relay = SetpointRelay(lead_s=1.0, timeout_s=0.5)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.trajectory(
        EgoTrajectory(
            7,
            100.0,
            3,
            (0, 0, 0, 0, 2, 2, 2, 2),
            ((0, 0, 1), (0, 0, 1), (2, 0, 1), (2, 0, 1)),
        )
    )
    relay.ego_command(EgoCommand(10, 0, 2, 1, 0, 3, 0, 7, stamp), 0.0)
    target, status = relay.output(0.1)
    assert status == STATUS_EGO
    assert (target.x, target.z) == pytest.approx((11.0, 2.3))


def test_the_follower_is_flown_without_lead_and_ego_repeats_are_ignored():
    """MGG's path follower (fleet.drone.planner: mgg) has its own command
    topic: traj_server's repeated end must not steer the drone meanwhile."""
    relay = SetpointRelay(lead_s=1.0)
    relay.adapter_setpoint(Setpoint(0.0, 0.0, 1.2, 0.0), 0.0)
    relay.follower_command(command(9.0, trajectory_id=3), 0.0)
    relay.set_source(SOURCE_FOLLOWER, 0.1)
    # A command from before the switch is a stale goal's: hold the adapter's.
    relay.follower_command(command(9.0, trajectory_id=3), 0.1)
    assert relay.output(0.1) == (Setpoint(0.0, 0.0, 1.2, 0.0), STATUS_WAITING)
    relay.follower_command(command(0.5, trajectory_id=4, vx=1.0), 0.2)
    relay.ego_command(command(30.0, trajectory_id=7), 0.2)
    assert relay.output(0.2) == (Setpoint(0.5, 0.0, 1.2, 0.1), STATUS_FOLLOWER)
    assert relay.output(1.0) == (Setpoint(0.5, 0.0, 1.2, 0.1), STATUS_LOST)
