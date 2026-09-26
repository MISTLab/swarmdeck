"""The setpoint relay between EGO-Planner and the simulated drone."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
from drone_setpoint import (  # noqa: E402
    SOURCE_ADAPTER,
    SOURCE_EGO,
    STATUS_ADAPTER,
    STATUS_EGO,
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
