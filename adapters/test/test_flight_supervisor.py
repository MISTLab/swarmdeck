"""The drone's flight orchestration (drone scout §4)."""

import pytest

from adapters.drone_battery import DroneBattery
from adapters.drone_config import BatteryConfig, DroneConfig
from adapters.flight_state import (
    EMERGENCY_LANDING,
    FLYING,
    LANDED,
    LANDING,
    RETURNING,
    TAKING_OFF,
)
from adapters.flight_supervisor import (
    LANDED_REASON,
    Arm,
    CancelRoute,
    FlightInputs,
    FlightSupervisor,
    FlyHome,
    Hold,
    LeaveFleet,
    RejoinFleet,
    StartExploration,
    StopExploration,
)
from adapters.landing_ground import LandingCheck

GROUND = 0.125  # base_link when landed on z = 0
HOME = (0.0, 0.0, GROUND)
SAFE = LandingCheck(True, 0.0, 0.0, 0.0)


def supervisor(**battery):
    config = DroneConfig(battery=BatteryConfig(**battery))
    return FlightSupervisor(config, DroneBattery(config.battery, 3.0), 0.0)


def inputs(now, pose=(0.0, 0.0, GROUND, 0.0), **fields):
    fields.setdefault("home", HOME)
    return FlightInputs(now=now, pose=pose, **fields)


def fly(sup, now=0.0):
    """Take off and climb until flying; returns the time it got there."""
    sup.takeoff(inputs(now), True)
    t = now
    while sup.state == TAKING_OFF:
        t += 0.2
        sup.tick(inputs(t, pose=(0.0, 0.0, GROUND + 1.2, 0.0), armed=True))
    return t


def holds(actions):
    return [a for a in actions if isinstance(a, Hold)]


def test_takeoff_arms_and_climbs_to_the_takeoff_height_then_flies():
    sup = supervisor()
    reason, actions = sup.takeoff(inputs(0.0), True)
    assert reason is None and actions[0] == Arm(True)
    assert sup.state == TAKING_OFF
    climb = holds(sup.tick(inputs(1.0, armed=True)))[0]
    assert climb.z == pytest.approx(GROUND + 0.8)
    t = 1.0
    actions = []
    while sup.state == TAKING_OFF:
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, GROUND + 1.2, 0), armed=True))
    assert sup.state == FLYING
    assert RejoinFleet() in actions
    assert holds(actions)[0].z == pytest.approx(GROUND + 1.2)


def test_takeoff_twice_is_refused_without_rearming():
    sup = supervisor()
    sup.takeoff(inputs(0.0), True)
    reason, actions = sup.takeoff(inputs(0.1), True)
    assert "already taking off" in reason and actions == []


def test_takeoff_refusal_is_an_alert():
    sup = supervisor()
    sup.battery.charge = 0.3
    reason, actions = sup.takeoff(inputs(0.0), True)
    assert "take-off minimum" in reason and actions == []
    assert [a.code for a in sup.alerts()] == ["takeoff_refused"]


def test_land_during_takeoff_lands():
    sup = supervisor()
    sup.takeoff(inputs(0.0), True)
    reason, actions = sup.land(inputs(0.5, pose=(0, 0, 0.6, 0)), SAFE)
    assert reason is None and sup.state == LANDING
    assert LeaveFleet() in actions and CancelRoute() in actions


def test_unsafe_ground_refuses_landing_and_hovers():
    sup = supervisor()
    fly(sup)
    unsafe = LandingCheck(False, 0.0, 0.0, None, "the ground below is not observed")
    reason, actions = sup.land(inputs(10.0, pose=(1, 2, 1.3, 0.5)), unsafe)
    assert "not observed" in reason and sup.state == FLYING
    assert holds(actions) == [Hold(1, 2, 1.3, 0.5)]
    assert "no_safe_ground" in [a.code for a in sup.alerts()]


def test_landing_descends_touches_down_disarms_and_recharges_at_home():
    sup = supervisor()
    t = fly(sup)
    sup.land(inputs(t, pose=(0, 0, GROUND + 1.2, 0)), SAFE)
    z = GROUND + 1.2
    disarmed = False
    for _ in range(200):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True))
        target = holds(actions)[0].z
        z = max(GROUND, target)  # the drone follows down to the ground
        if Arm(False) in actions:
            disarmed = True
            break
    assert disarmed and sup.state == LANDED
    assert sup.battery.recharge_remaining_s(t) == pytest.approx(300.0)
    assert "recharging" in [a.code for a in sup.alerts()]


def test_takeoff_while_recharging_is_refused():
    sup = supervisor()
    sup.battery.start_recharge(0.0)
    reason, _actions = sup.takeoff(inputs(10.0), True)
    assert "recharging" in reason


def test_recharge_then_automatic_relaunch_resumes_exploring():
    sup = supervisor(auto_relaunch=True, recharge_s=300.0)
    sup._resume_exploration = True
    sup.battery.charge = 0.1
    sup.battery.start_recharge(0.0)
    assert sup.tick(inputs(299.0), space_above_clear=True) == []
    actions = sup.tick(inputs(300.0), space_above_clear=True)
    assert Arm(True) in actions and sup.state == TAKING_OFF
    t = 300.0
    while sup.state == TAKING_OFF:
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, GROUND + 1.2, 0), armed=True))
    assert StartExploration() in actions


def test_low_battery_returns_home_and_leaves_the_fleet():
    sup = supervisor()
    t = fly(sup)
    sup.battery.charge = 0.2  # about 209 s at cruise
    far = (300.0, 0.0, GROUND + 1.2, 0.0)
    actions = sup.tick(inputs(t + 0.2, pose=far, armed=True, exploring=True))
    assert sup.state == RETURNING
    assert StopExploration() in actions and LeaveFleet() in actions
    assert FlyHome() in actions
    assert "low_battery_return" in [a.code for a in sup.alerts()]
    telemetry = sup.telemetry(t + 0.2, far[2])
    assert telemetry["needed_home_s"] > telemetry["remaining_s"]
    assert telemetry["margin_warning"] is True


def test_critical_battery_lands_in_place():
    sup = supervisor()
    t = fly(sup)
    sup.battery.charge = 0.05  # about 52 s
    actions = sup.tick(inputs(t + 0.2, pose=(5, 5, 1.3, 0), armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert CancelRoute() in actions and LeaveFleet() in actions
    alert = next(a for a in sup.alerts() if a.code == "emergency_landing")
    assert alert.level == "critical"


def test_critical_battery_while_landing_keeps_landing():
    sup = supervisor()
    t = fly(sup)
    sup.land(inputs(t, pose=(0, 0, 1.3, 0)), SAFE)
    sup.battery.charge = 0.02
    sup.tick(inputs(t + 0.2, pose=(0, 0, 1.3, 0), armed=True))
    assert sup.state == LANDING


def test_a_failed_route_home_is_retried_then_hovers():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=(10, 0, 1.3, 0)))
    here = inputs(t + 1, pose=(10, 0, 1.3, 0))
    assert FlyHome() in sup.route_finished(here, "return_home", False, None)
    assert FlyHome() in sup.route_finished(here, "return_home", False, None)
    last = sup.route_finished(here, "return_home", False, None)
    assert FlyHome() not in last and holds(last) == [Hold(10, 0, 1.3, 0)]
    assert "return_failed" in [a.code for a in sup.alerts()]


def test_arriving_home_lands_there():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=(10, 0, 1.3, 0)))
    actions = sup.route_finished(
        inputs(t + 5, pose=(0.1, 0, 1.3, 0)), "return_home", True, SAFE
    )
    assert sup.state == LANDING and holds(actions)


def test_stop_hovers_in_place_and_never_disarms():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=(10, 0, 1.3, 0)))
    actions = sup.stop(inputs(t + 1, pose=(9, 0, 1.3, 0.2)))
    assert sup.state == FLYING
    assert holds(actions) == [Hold(9, 0, 1.3, 0.2)]
    assert Arm(False) not in actions and CancelRoute() in actions


def test_goal_while_landed_is_refused_with_take_off_first():
    sup = supervisor()
    assert sup.route_refusal("navigate") == LANDED_REASON
    fly(sup)
    assert sup.route_refusal("navigate") is None
    sup.operator_return(inputs(100.0, pose=(10, 0, 1.3, 0)))
    assert sup.route_refusal("return_home") is None
    assert "returning" in sup.route_refusal("navigate")


def test_collisions_are_alerts_only_in_flight():
    sup = supervisor()
    sup.tick(inputs(1.0, colliding=True))
    assert sup.alerts() == []
    t = fly(sup)
    sup.tick(inputs(t + 0.2, pose=(0, 0, 1.3, 0), armed=True, colliding=True))
    assert "collision" in [a.code for a in sup.alerts()]


def test_lost_setpoints_raise_and_clear_an_alert():
    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t + 0.2, pose=(0, 0, 1.3, 0), armed=True, setpoints_lost=True))
    assert "setpoints_lost" in [a.code for a in sup.alerts()]
    sup.tick(inputs(t + 0.4, pose=(0, 0, 1.3, 0), armed=True))
    assert "setpoints_lost" not in [a.code for a in sup.alerts()]


def test_telemetry():
    sup = supervisor(auto_relaunch=True)
    t = fly(sup)
    sup.tick(inputs(t + 0.2, pose=(0, 0, GROUND + 1.2, 0), armed=True))
    telemetry = sup.telemetry(t + 0.2, GROUND + 1.2)
    assert telemetry["state"] == FLYING
    assert 0.0 < telemetry["battery_pct"] <= 100.0
    assert telemetry["height_m"] == pytest.approx(1.2)
    assert telemetry["auto_relaunch"] is True
    assert telemetry["recharge_remaining_s"] is None
    assert telemetry["alerts"] == []
