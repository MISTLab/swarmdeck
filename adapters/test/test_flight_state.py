"""Flight states and the take-off conditions."""

import pytest

from adapters.flight_state import (
    AIRBORNE,
    EMERGENCY_LANDING,
    FLYING,
    LANDED,
    LANDING,
    RETURNING,
    TAKING_OFF,
    FlightStateError,
    FlightStateMachine,
    takeoff_check,
)


def test_the_normal_cycle():
    machine = FlightStateMachine(0.0)
    for step, state in enumerate(
        (TAKING_OFF, FLYING, RETURNING, LANDING, LANDED), start=1
    ):
        machine.go(state, float(step))
    assert machine.state == LANDED and machine.since == 5.0


@pytest.mark.parametrize("state", [TAKING_OFF, FLYING, RETURNING, LANDING])
def test_emergency_landing_from_any_flying_state(state):
    machine = FlightStateMachine()
    machine.state = state
    assert machine.can(EMERGENCY_LANDING)


@pytest.mark.parametrize(
    "start, target",
    [
        (LANDED, FLYING),
        (LANDED, LANDING),
        (LANDED, EMERGENCY_LANDING),
        (EMERGENCY_LANDING, FLYING),
        (FLYING, TAKING_OFF),
    ],
)
def test_impossible_transitions_are_refused(start, target):
    machine = FlightStateMachine()
    machine.state = start
    with pytest.raises(FlightStateError):
        machine.go(target, 1.0)
    assert machine.state == start


def test_airborne_is_everything_but_landed():
    assert LANDED not in AIRBORNE and FLYING in AIRBORNE and TAKING_OFF in AIRBORNE


def test_takeoff_is_allowed_when_landed_charged_and_clear():
    assert takeoff_check(LANDED, 0.8, 0.4, True, None).allowed


def test_takeoff_reasons():
    assert "40%" in takeoff_check(LANDED, 0.32, 0.4, True, None).reason
    assert "not clear" in takeoff_check(LANDED, 0.8, 0.4, False, None).reason
    assert (
        "already taking off" in takeoff_check(TAKING_OFF, 0.8, 0.4, True, None).reason
    )
    assert "already flying" in takeoff_check(FLYING, 0.8, 0.4, True, None).reason


def test_takeoff_while_recharging_is_refused():
    check = takeoff_check(LANDED, 0.9, 0.4, True, 120.0)
    assert not check.allowed and "recharging" in check.reason and "120" in check.reason
