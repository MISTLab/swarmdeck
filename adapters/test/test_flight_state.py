"""Flight states and the take-off conditions."""

import pytest

from adapters.flight_state import (
    AIRBORNE,
    EMERGENCY_LANDING,
    FLIGHT_STATES,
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


def test_a_landing_whose_site_is_taken_goes_back_to_returning():
    """return-persist review r0 #1: a return's landing whose site is taken
    returns to the return, to choose another site."""
    machine = FlightStateMachine()
    machine.state = LANDING
    machine.go(RETURNING, 1.0)
    assert machine.state == RETURNING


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


ALLOWED = {
    (LANDED, TAKING_OFF),
    (TAKING_OFF, FLYING),
    (TAKING_OFF, LANDING),  # an aborted take-off
    (TAKING_OFF, EMERGENCY_LANDING),
    (FLYING, RETURNING),
    (FLYING, LANDING),  # land in place
    (FLYING, EMERGENCY_LANDING),
    (RETURNING, FLYING),  # a cancelled return
    (RETURNING, LANDING),
    (RETURNING, EMERGENCY_LANDING),
    (LANDING, LANDED),
    (LANDING, FLYING),  # a landing called off: the ground is unsafe
    (LANDING, RETURNING),  # a return's landing whose site is taken
    (LANDING, EMERGENCY_LANDING),
    (EMERGENCY_LANDING, LANDED),
}


@pytest.mark.parametrize("start", FLIGHT_STATES)
@pytest.mark.parametrize("target", FLIGHT_STATES)
def test_every_transition_is_allowed_or_refused_as_designed(start, target):
    machine = FlightStateMachine(0.0)
    machine.state = start
    if (start, target) in ALLOWED:
        assert machine.can(target)
        machine.go(target, 2.0)
        assert (machine.state, machine.since) == (target, 2.0)
    else:
        assert not machine.can(target)
        with pytest.raises(FlightStateError):
            machine.go(target, 2.0)
        assert (machine.state, machine.since) == (start, 0.0)


def test_takeoff_at_exactly_the_minimum_is_allowed():
    assert takeoff_check(LANDED, 0.4, 0.4, True, None).allowed
    assert not takeoff_check(LANDED, 0.3999, 0.4, True, None).allowed


def test_the_refused_battery_level_is_shown_below_the_minimum():
    reason = takeoff_check(LANDED, 0.399, 0.4, True, None).reason
    assert reason.startswith("battery 39% is below the 40%")
    assert takeoff_check(LANDED, 0.29, 0.4, True, None).reason.startswith("battery 29%")
