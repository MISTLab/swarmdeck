"""The drone's flight orchestration (drone scout §4)."""

import math

import pytest

from adapters.drone_battery import DroneBattery, drain_multiplier
from adapters.drone_config import (
    DESCENT_TRACKING,
    SITE_MOVE_MPS,
    BatteryConfig,
    DroneConfig,
)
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
    RELAUNCH_CANCELLED,
    Arm,
    CancelRoute,
    FlightInputs,
    FlightSupervisor,
    FlyHome,
    Hold,
    LeaveFleet,
    Notice,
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
    # The bridge's filtered climb rate of fresh odometry; None when stale.
    fields.setdefault("climb_mps", 0.0)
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
    sup.land(inputs(t, pose=(0, 0, GROUND + 1.2, 0)), SAFE, qualified=True)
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


@pytest.mark.parametrize("emergency", [False, True])
def test_no_touchdown_without_a_climb_rate_from_fresh_odometry(emergency):
    """Task 15 carry 6: an unknown climb rate (stale odometry) never lands."""
    sup = supervisor()
    t = fly(sup)
    if emergency:
        sup._emergency(inputs(t, pose=(0, 0, GROUND + 1.2, 0)), "test")
    else:
        sup.land(inputs(t, pose=(0, 0, GROUND + 1.2, 0)), SAFE, qualified=True)
    for _ in range(100):
        t += 0.2
        actions = sup.tick(
            inputs(t, pose=(0, 0, GROUND, 0), armed=True, climb_mps=None)
        )
        assert Arm(False) not in actions
    assert sup.state in (LANDING, EMERGENCY_LANDING)
    # The battery drains as for a hover meanwhile.
    assert 0.0 < sup.battery.charge < 1.0
    actions = []
    for _ in range(10):
        t += 0.2
        actions += sup.tick(inputs(t, pose=(0, 0, GROUND, 0), armed=True))
    assert Arm(False) in actions and sup.state == LANDED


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


def test_a_stop_while_recharging_cancels_the_automatic_relaunch():
    """After an operator stop the drone never takes off without a new
    operator command: the recharge completes and it stays landed."""
    sup = supervisor(auto_relaunch=True, recharge_s=300.0)
    sup._machine.state = LANDED
    sup.battery.charge = 0.1
    sup.battery.start_recharge(0.0)
    actions = sup.stop(inputs(100.0))
    assert actions == [Notice(RELAUNCH_CANCELLED)]
    assert RELAUNCH_CANCELLED == "automatic relaunch cancelled by operator stop"
    assert sup.telemetry(100.0)["auto_relaunch"] is False
    for t in (299.0, 300.0, 300.2, 600.0):
        assert sup.tick(inputs(t), space_above_clear=True) == []
    assert sup.state == LANDED and sup.battery.charge == 1.0
    # A second stop has nothing left to cancel.
    assert sup.stop(inputs(601.0)) == []


def test_after_a_cancelled_relaunch_an_operator_takeoff_flies_and_relaunches_again():
    sup = supervisor(auto_relaunch=True, recharge_s=300.0)
    sup._machine.state = LANDED
    sup.battery.start_recharge(0.0)
    sup.stop(inputs(100.0))
    sup.tick(inputs(300.0), space_above_clear=True)
    reason, actions = sup.takeoff(inputs(310.0), True)
    assert reason is None and Arm(True) in actions and sup.state == TAKING_OFF
    # The cancel was for that recharge only: the next one relaunches.
    assert sup.telemetry(310.0)["auto_relaunch"] is True
    sup._machine.state = LANDED
    sup.battery.start_recharge(400.0)
    actions = sup.tick(inputs(700.0), space_above_clear=True)
    assert Arm(True) in actions and sup.state == TAKING_OFF


def test_a_stop_cancels_a_due_relaunch_after_an_instant_swap():
    sup = supervisor(auto_relaunch=True, recharge_s=0.0)
    sup._machine.state = LANDED
    sup._relaunch_due = True  # landed at home with an instant swap
    assert sup.stop(inputs(1.0)) == [Notice(RELAUNCH_CANCELLED)]
    assert sup.tick(inputs(1.2), space_above_clear=True) == []
    assert sup.state == LANDED


def test_the_landing_of_an_operator_return_home_is_final():
    """fleet6-integ6-r1: the drone flew home, landed on its pad, recharged
    and took off again 180 s later, ending the run hovering over the pad.
    After the operator's Return Home it stays landed."""
    sup = supervisor(auto_relaunch=True, recharge_s=300.0)
    t = fly(sup)
    here = returned(sup, t)
    t = here.now
    sup.route_finished(here, "return_home", True, SAFE)
    assert sup.state == LANDING
    z = here.pose[2]
    for _ in range(200):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True))
        z = max(GROUND, holds(actions)[0].z)
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    assert sup.telemetry(t)["auto_relaunch"] is False
    for later in (300.0, 300.2, 600.0):
        assert sup.tick(inputs(t + later), space_above_clear=True) == []
    assert sup.state == LANDED and sup.battery.charge == 1.0


def test_a_stop_on_the_pad_without_automatic_relaunch_changes_nothing():
    sup = supervisor(auto_relaunch=False, recharge_s=300.0)
    sup._machine.state = LANDED
    sup.battery.start_recharge(0.0)
    assert sup.stop(inputs(100.0)) == []
    assert sup.tick(inputs(300.0), space_above_clear=True) == []
    reason, _actions = sup.takeoff(inputs(310.0), True)
    assert reason is None


def land_at_home(sup, t, z=GROUND + 1.2):
    """Land from over the pad at `z` on a qualified home site (it passed
    the home checks) until touchdown; returns the time."""
    sup.land(inputs(t, pose=(0, 0, z, 0)), SAFE, qualified=True)
    for _ in range(300):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True))
        z = max(GROUND, holds(actions)[0].z) if holds(actions) else z
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    return t


def test_a_stop_during_a_low_battery_return_cancels_the_next_relaunch():
    """After any operator stop the drone never takes off without a new
    operator command: the stop hovers it, the battery sends it home again
    and it lands, but the completed recharge does not relaunch it."""
    sup = supervisor(auto_relaunch=True, recharge_s=300.0)
    t = fly(sup)
    sup.battery.charge = 0.2
    far = (300.0, 0.0, GROUND + 1.2, 0.0)
    t += 0.2
    sup.tick(inputs(t, pose=far, armed=True, exploring=True))
    assert sup.state == RETURNING
    t += 0.2
    actions = sup.stop(inputs(t, pose=far))
    assert sup.state == FLYING and holds(actions) == [Hold(*far)]
    assert Notice(RELAUNCH_CANCELLED) in actions
    assert sup.telemetry(t, far[2])["auto_relaunch"] is False
    # The battery check sends it home again, as it would without the stop.
    t += 0.2
    sup.tick(inputs(t, pose=far, armed=True))
    assert sup.state == RETURNING
    t = land_at_home(sup, t)
    assert sup.battery.recharge_remaining_s(t) == pytest.approx(300.0)
    for dt in (299.0, 300.0, 300.2, 600.0):
        actions = sup.tick(inputs(t + dt), space_above_clear=True)
        assert Arm(True) not in actions
    assert sup.state == LANDED and sup.battery.charge == 1.0
    assert sup.telemetry(t + 600.0)["auto_relaunch"] is False
    # A successful operator take-off re-enables it.
    reason, actions = sup.takeoff(inputs(t + 610.0), True)
    assert reason is None and Arm(True) in actions
    assert sup.telemetry(t + 610.0)["auto_relaunch"] is True


def test_a_stop_during_an_automatic_takeoff_cancels_the_next_cycles_relaunch():
    sup = supervisor(auto_relaunch=True, recharge_s=300.0)
    sup._machine.state = LANDED
    sup.battery.start_recharge(0.0)
    actions = sup.tick(inputs(300.0), space_above_clear=True)
    assert Arm(True) in actions and sup.state == TAKING_OFF
    actions = sup.stop(inputs(300.4, pose=(0, 0, GROUND + 0.3, 0)))
    assert sup.state == FLYING and Notice(RELAUNCH_CANCELLED) in actions
    t = land_at_home(sup, 301.0, z=GROUND + 0.3)
    actions = sup.tick(inputs(t + 300.0), space_above_clear=True)
    assert Arm(True) not in actions and sup.state == LANDED


@pytest.mark.parametrize("state", [FLYING, RETURNING, LANDING, TAKING_OFF])
def test_every_non_emergency_stop_logs_the_cancel_once_when_relaunch_is_on(state):
    sup = supervisor(auto_relaunch=True)
    t = fly(sup)
    sup._machine.state = state
    if state == LANDING:
        sup._landing_site = (0.0, 0.0, 0.0)
    here = inputs(t, pose=(0, 0, 1.3, 0))
    assert sup.stop(here).count(Notice(RELAUNCH_CANCELLED)) == 1
    assert Notice(RELAUNCH_CANCELLED) not in sup.stop(here)
    off = supervisor(auto_relaunch=False)
    fly(off)
    off._machine.state = state
    assert Notice(RELAUNCH_CANCELLED) not in off.stop(here)
    assert holds(off.stop(here)) == [Hold(0, 0, 1.3, 0)]


def test_a_stop_leaves_an_emergency_landing_alone():
    sup = supervisor(auto_relaunch=True)
    t = fly(sup)
    sup.battery.charge = 0.05
    sup.tick(inputs(t + 0.2, pose=(5, 5, 1.3, 0), armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert sup.stop(inputs(t + 0.4, pose=(5, 5, 1.2, 0))) == []
    assert sup.state == EMERGENCY_LANDING
    assert sup.telemetry(t + 0.4)["auto_relaunch"] is True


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


# --------------------- return persistence (diag-drone6 §5.1, operator policy)

FAR = (40.0, 0.0, 1.3, 0.0)
SITE_FAR = LandingCheck(True, 41.0, 0.5, 0.0)


def leave(sup, remaining_s):
    """Set the charge to leave `remaining_s` of flight at cruise."""
    battery = sup.config.battery
    full = battery.flight_time_s / drain_multiplier(battery, 3.0, 0.0, 3.0)
    sup.battery.charge = remaining_s / full


def codes(sup):
    return {a.code: a for a in sup.alerts()}


def test_route_home_failures_with_ample_battery_keep_retrying():
    """drone-r4: the supervisor gave up after 3 attempts in 12 s with 161 s
    of battery left and hovered into the reserve. The return is now asked
    again for as long as the battery covers it."""
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=FAR))
    now = t
    for attempt in range(1, 21):
        now += 1.0
        actions = sup.route_finished(
            inputs(now, pose=FAR, armed=True), "return_home", False, None
        )
        while FlyHome() not in actions:
            now += 0.2
            actions = sup.tick(inputs(now, pose=FAR, armed=True))
            assert sup.state == RETURNING
        alert = codes(sup)["return_retry"]
        assert f"attempt {attempt}" in alert.message
        assert "battery margin" in alert.message
    assert sup.state == RETURNING
    assert "return_failed" not in codes(sup)


def test_a_route_home_failing_again_without_progress_waits_before_the_next_attempt():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=FAR))
    first = sup.route_finished(inputs(t + 1, pose=FAR), "return_home", False, None)
    assert FlyHome() in first
    second = sup.route_finished(inputs(t + 5, pose=FAR), "return_home", False, None)
    assert FlyHome() not in second
    assert "retrying in 3 s" in codes(sup)["return_retry"].message
    assert FlyHome() not in sup.tick(inputs(t + 7.8, pose=FAR, armed=True))
    assert FlyHome() in sup.tick(inputs(t + 8.0, pose=FAR, armed=True))
    assert FlyHome() not in sup.tick(inputs(t + 8.2, pose=FAR, armed=True))


def test_a_route_home_failing_after_progress_is_retried_at_once():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=FAR))
    sup.route_finished(inputs(t + 1, pose=FAR), "return_home", False, None)
    closer = (37.5, 0.0, 1.3, 0.0)
    actions = sup.route_finished(inputs(t + 9, pose=closer), "return_home", False, None)
    assert FlyHome() in actions
    assert "attempt 2" in codes(sup)["return_retry"].message


def test_a_stop_during_the_retry_backoff_drops_the_pending_attempt():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=FAR))
    sup.route_finished(inputs(t + 1, pose=FAR), "return_home", False, None)
    sup.route_finished(inputs(t + 2, pose=FAR), "return_home", False, None)
    sup.stop(inputs(t + 3, pose=FAR))
    assert sup.state == FLYING
    assert FlyHome() not in sup.tick(inputs(t + 10, pose=FAR, armed=True))


@pytest.mark.parametrize("route", ["failed", "flying"])
def test_once_the_battery_no_longer_covers_the_return_it_lands_at_a_safe_site_with_the_reserve_intact(
    route,
):
    """Operator policy after drone-r4: keep returning while the battery
    covers the trip home and the reserve; once it does not, land at the
    nearest safe site wherever the drone is, before the reserve is used."""
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=FAR))
    if route == "failed":
        sup.route_finished(inputs(t + 1, pose=FAR), "return_home", False, None)
    here = inputs(t + 2, pose=FAR, armed=True)
    leave(sup, sup._time_needed(here) - 5.0)
    # The bridge looks for a site once the supervisor says one is due.
    assert not sup.away_site_wanted
    assert sup.tick(here) == []
    assert sup.state == RETURNING and sup.away_site_wanted
    site = LandingCheck(True, 41.0, 0.5, 0.0)
    actions = sup.tick(inputs(t + 2.2, pose=FAR, armed=True, away_site=site))
    assert sup.state == LANDING and not sup.away_site_wanted
    assert CancelRoute() in actions and LeaveFleet() in actions
    assert holds(actions) == [Hold(41.0, 0.5, 1.3, 0.0)]
    alert = codes(sup)["landing_away"]
    assert "battery no longer covers the return" in alert.message.lower()
    assert "41.0 m from home" in alert.message
    assert "return_retry" not in codes(sup)
    now, z = t + 2.2, 1.3
    pose = (41.0, 0.5, z, 0.0)
    for _ in range(200):
        now += 0.2
        actions = sup.tick(inputs(now, pose=pose, armed=True))
        if Arm(False) in actions:
            break
        z = max(GROUND, holds(actions)[0].z)
        pose = (41.0, 0.5, z, 0.0)
    assert sup.state == LANDED
    assert sup.battery.remaining_flight_s() > sup.config.battery.reserve_s
    assert "no_recharge" in codes(sup) and "landing_away" not in codes(sup)


def test_with_no_safe_site_once_the_battery_no_longer_covers_the_return_it_keeps_returning():
    """No safe site in reach: the return goes on (the route home, or its
    retries), a site is looked for every tick, and the emergency landing at
    the critical level stays the last resort."""
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=FAR))
    sup.route_finished(inputs(t + 1, pose=FAR), "return_home", False, None)
    here = inputs(t + 2, pose=FAR, armed=True)
    leave(sup, sup._time_needed(here) - 5.0)
    sup.tick(here)
    none = LandingCheck(False, 40.0, 0.0, None, "no safe observed ground within 3 m")
    sup.tick(inputs(t + 2.2, pose=FAR, armed=True, away_site=none))
    assert sup.state == RETURNING
    alert = codes(sup)["no_landing_site"]
    assert alert.level == "critical"
    assert "no safe observed ground within 3 m" in alert.message
    retried = sup.route_finished(
        inputs(t + 3, pose=(30.0, 0.0, 1.3, 0.0)), "return_home", False, None
    )
    assert FlyHome() in retried
    sup.battery.charge = 0.02
    actions = sup.tick(inputs(t + 3.2, pose=FAR, armed=True, away_site=none))
    assert sup.state == EMERGENCY_LANDING
    assert holds(actions) == [Hold(*FAR)]


def test_a_safe_site_appearing_after_none_is_landed_on():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=FAR))
    here = inputs(t + 2, pose=FAR, armed=True)
    leave(sup, sup._time_needed(here) - 5.0)
    sup.tick(here)
    none = LandingCheck(False, 40.0, 0.0, None, "no safe observed ground within 3 m")
    sup.tick(inputs(t + 2.2, pose=FAR, armed=True, away_site=none))
    site = LandingCheck(True, 40.4, 0.0, 0.0)
    sup.tick(inputs(t + 2.4, pose=FAR, armed=True, away_site=site))
    assert sup.state == LANDING
    assert "no_landing_site" not in codes(sup) and "landing_away" in codes(sup)


def fly_to_touchdown(sup, now, pose, site, dt=0.2, limit_s=300.0):
    """Follow the supervisor's holds as the drone does: level at
    SITE_MOVE_MPS toward the site, down at DESCENT_TRACKING x descent_mps
    toward the setpoint, never below the site's ground. Returns the time of
    touchdown."""
    x, y, z, yaw = pose
    rest = site.ground_z + GROUND
    end = now + limit_s
    actions = sup.tick(inputs(now, pose=(x, y, z, yaw), armed=True))
    while now < end:
        if Arm(False) in actions:
            return now
        hold = holds(actions)[-1] if holds(actions) else Hold(x, y, z, yaw)
        now += dt
        gap = math.hypot(hold.x - x, hold.y - y)
        step = min(gap, SITE_MOVE_MPS * dt)
        if gap > 0.0:
            x += (hold.x - x) * step / gap
            y += (hold.y - y) * step / gap
        if hold.z < z:
            z = max(rest, hold.z, z - sup.config.descent_mps * DESCENT_TRACKING * dt)
        speed = SITE_MOVE_MPS if step > 1e-9 else 0.0
        actions = sup.tick(
            inputs(now, pose=(x, y, z, yaw), armed=True, speed_mps=speed)
        )
    raise AssertionError(f"no touchdown; state {sup.state}")


@pytest.mark.parametrize(
    "pose, site",
    [
        # Review r0 #3: a site 10 m under the drone (a shaft's floor).
        ((40.0, 0.0, 1.3, 0.0), LandingCheck(True, 40.0, 0.0, -10.0)),
        # A site 3 m off and 2 m under, near home: the approach and the
        # descent cost more than the return's overhead home.
        ((3.0, 0.0, 1.3, 0.0), LandingCheck(True, 6.0, 0.0, -2.0)),
    ],
)
def test_a_landing_away_is_budgeted_for_its_own_site_and_keeps_the_reserve_at_touchdown(
    pose, site
):
    """The land-away starts once the time left no longer covers the costlier
    of the trip home and the landing at the site found (its approach, its
    descent to the site's ground and the settling), each with the reserve:
    so the touchdown keeps the reserve."""
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=pose))
    sup.route_finished(inputs(t + 1, pose=pose), "return_home", False, None)
    leave(sup, sup._time_needed(inputs(t + 1, pose=pose)) + 20.0)
    now = t + 1
    while sup.state == RETURNING:
        now += 0.2
        sup.tick(inputs(now, pose=pose, armed=True, away_site=site))
        assert now < t + 120, "never landed away"
    assert sup.state == LANDING
    # Early: the battery still covered the trip home.
    assert sup._verdict.margin_s > 0.0
    assert "landing_away" in codes(sup)
    fly_to_touchdown(sup, now, pose, site)
    assert sup.state == LANDED
    assert sup.battery.remaining_flight_s() >= sup.config.battery.reserve_s


def test_review_r0_counterexample_a_shaft_floor_under_the_drone_keeps_the_reserve():
    """Review r0 #3, end to end from flying: at (5, 0, 1.3) the trip home
    needs about 134 s with the reserve, the only site is the floor 10 m
    below (about 165 s). The low-battery return starts within the slack of
    the costlier of the two, the route home fails, and the landing at the
    site keeps the reserve at touchdown."""
    sup = supervisor()
    t = fly(sup)
    pose = (5.0, 0.0, 1.3, 0.0)
    site = LandingCheck(True, 5.0, 0.0, -10.0)
    leave(sup, 200.0)
    now = t
    while sup.state == FLYING:
        now += 0.2
        sup.tick(inputs(now, pose=pose, armed=True, away_site=site))
        assert now < t + 120, "never returned"
    assert sup.state == RETURNING
    alert = codes(sup)["low_battery_return"]
    assert "the landing at the nearest safe site" in alert.message
    # The home budget alone would not have called the return yet.
    assert sup._verdict.margin_s > sup.config.battery.return_slack_s
    sup.route_finished(inputs(now, pose=pose), "return_home", False, None)
    while sup.state == RETURNING:
        now += 0.2
        sup.tick(inputs(now, pose=pose, armed=True, away_site=site))
    assert sup.state == LANDING
    fly_to_touchdown(sup, now, pose, site)
    assert sup.state == LANDED
    assert sup.battery.remaining_flight_s() >= sup.config.battery.reserve_s


TAKEN = "a peer robot is there"


def descend_a_little(sup, now, pose, steps=5):
    for _ in range(steps):
        now += 0.2
        actions = sup.tick(inputs(now, pose=pose, armed=True))
        pose = (pose[0], pose[1], holds(actions)[-1].z + 0.05, pose[3])
    return now, pose


@pytest.mark.parametrize("kind", ["away", "home", "operator"])
def test_a_landing_site_taken_during_the_descent_stops_it_and_chooses_again(kind):
    """Review r0 #1: the site is checked against fresh peers (and other
    robots' pads) all through the approach and the descent. Taken, the
    descent stops where the drone is, and a site is chosen again: a
    land-away looks for another site, a home landing holds for another home
    site, an operator landing hovers."""
    sup = supervisor()
    t = fly(sup)
    pose = FAR if kind == "away" else (0.0, 0.0, 1.3, 0.0)
    if kind == "away":
        sup.operator_return(inputs(t, pose=pose))
        here = inputs(t + 1, pose=pose, armed=True)
        leave(sup, sup._time_needed(here) - 5.0)
        sup.tick(here)
        sup.tick(inputs(t + 1.2, pose=pose, armed=True, away_site=SITE_FAR))
    elif kind == "home":
        sup.operator_return(inputs(t, pose=pose))
        sup.route_finished(inputs(t + 1, pose=pose), "return_home", True, SAFE)
    else:
        sup.land(inputs(t + 1, pose=pose), SAFE)
    assert sup.state == LANDING
    now, pose = descend_a_little(sup, t + 1.2, pose)
    actions = sup.tick(inputs(now + 0.2, pose=pose, armed=True, landing_blocked=TAKEN))
    assert sup.state != LANDING
    assert holds(actions) == [Hold(*pose)]
    assert "stopped the descent" in codes(sup)["landing_site_taken"].message
    if kind == "away":
        assert sup.state == RETURNING and not sup.holding_home
        assert sup.away_site_wanted
        other = LandingCheck(True, 38.0, 0.0, 0.0)
        sup.tick(inputs(now + 0.4, pose=pose, armed=True, away_site=other))
        assert sup.state == LANDING and sup._landing_site[:2] == (38.0, 0.0)
    elif kind == "home":
        assert sup.state == RETURNING and sup.holding_home
        other = LandingCheck(True, 0.6, 0.0, 0.0)
        sup.tick(inputs(now + 0.4, pose=pose, armed=True, home_site=other))
        assert sup.state == LANDING and sup._landing_site[:2] == (0.6, 0.0)
    else:
        assert sup.state == FLYING


def test_the_landing_check_is_not_applied_to_an_emergency_landing():
    sup = supervisor()
    t = fly(sup)
    sup.battery.charge = 0.02
    sup.tick(inputs(t + 0.2, pose=(5, 5, 1.3, 0), armed=True))
    assert sup.state == EMERGENCY_LANDING
    sup.tick(inputs(t + 0.4, pose=(5, 5, 1.3, 0), armed=True, landing_blocked=TAKEN))
    assert sup.state == EMERGENCY_LANDING


def test_the_low_battery_return_leaves_slack_above_the_trip_home():
    """drone-r4's return fired at 0 s margin (161 s left, 162 s needed):
    any hiccup ate the reserve. It now fires `return_slack_s` earlier."""
    for slack, margin, returns in (
        (None, 20.0, True),
        (None, 30.0, False),
        (0.0, 20.0, False),
        (40.0, 30.0, True),
    ):
        sup = supervisor() if slack is None else supervisor(return_slack_s=slack)
        t = fly(sup)
        here = inputs(t + 0.2, pose=FAR, armed=True)
        leave(sup, sup._time_needed(here) + margin)
        sup.tick(here)
        assert (sup.state == RETURNING) is returns, (slack, margin)
        if returns:
            assert "slack" in codes(sup)["low_battery_return"].message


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
    assert telemetry["takeoff_ready"] is False
    assert telemetry["takeoff_reason"] == "already flying"


def test_telemetry_takeoff_readiness_low_battery():
    sup = supervisor(takeoff_min=0.30)
    sup.battery.charge = 0.20
    telemetry = sup.telemetry(0.0, space_above_clear=True)
    assert telemetry["takeoff_ready"] is False
    assert (
        telemetry["takeoff_reason"] == "battery 20% is below the 30% take-off minimum"
    )

    sup.battery.charge = 1.0
    telemetry_ready = sup.telemetry(0.0, space_above_clear=True)
    assert telemetry_ready["takeoff_ready"] is True
    assert telemetry_ready["takeoff_reason"] is None


def test_telemetry_takeoff_readiness_space_above_parity():
    sup = supervisor()
    sup.battery.charge = 1.0

    # clear -> ready
    clear_telem = sup.telemetry(0.0, space_above_clear=True)
    assert clear_telem["takeoff_ready"] is True
    assert clear_telem["takeoff_reason"] is None

    # obstructed -> not ready with the takeoff_check reason
    obstructed_telem = sup.telemetry(0.0, space_above_clear=False)
    assert obstructed_telem["takeoff_ready"] is False
    assert obstructed_telem["takeoff_reason"] == "the space above is not clear"

    # None (unknown/default) -> not ready
    none_telem = sup.telemetry(0.0, space_above_clear=None)
    assert none_telem["takeoff_ready"] is False
    assert none_telem["takeoff_reason"] == "the space above is not clear"

    default_telem = sup.telemetry(0.0)
    assert default_telem["takeoff_ready"] is False
    assert default_telem["takeoff_reason"] == "the space above is not clear"


def test_critical_battery_during_takeoff_emergency_lands():
    sup = supervisor()
    sup.takeoff(inputs(0.0), True)
    sup.battery.charge = 0.02
    actions = sup.tick(inputs(0.2, pose=(0, 0, 0.6, 0), armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert CancelRoute() in actions and LeaveFleet() in actions
    assert Arm(False) not in actions


def test_takeoff_requires_an_uninterrupted_hold_at_height():
    sup = supervisor()
    sup.takeoff(inputs(0.0), True)
    high = (0, 0, GROUND + 1.2, 0)
    sup.tick(inputs(2.0, pose=high, armed=True))
    sup.tick(inputs(3.0, pose=(0, 0, GROUND + 0.8, 0), armed=True))
    actions = sup.tick(inputs(4.1, pose=high, armed=True))
    assert sup.state == TAKING_OFF
    assert RejoinFleet() not in actions
    actions = sup.tick(inputs(6.2, pose=high, armed=True))
    assert sup.state == FLYING
    assert RejoinFleet() in actions


def stalled_landing(sup):
    """A drone blocked above an observed pad, rather than resting on it."""
    t = fly(sup)
    pose = (0, 0, 1.3, 0)
    sup.land(inputs(t, pose=pose), SAFE)
    started = t
    for _ in range(150):
        t += 0.2
        actions = sup.tick(inputs(t, pose=pose, armed=True))
        assert Arm(False) not in actions
        if sup.state == FLYING:
            assert 20.0 <= t - started <= 20.5
            return t, actions
    pytest.fail("a blocked landing must time out to an armed hover")


def test_landing_stuck_above_observed_ground_hovers_and_alerts_without_disarming():
    sup = supervisor()
    t, actions = stalled_landing(sup)
    assert t >= 20.0
    assert CancelRoute() in actions and StopExploration() in actions
    assert holds(actions) == [Hold(0, 0, 1.3, 0)]
    alert = next(a for a in sup.alerts() if a.code == "no_safe_ground")
    assert alert.level == "critical"
    assert "Landing stalled away from observed ground" in alert.message


def test_slow_descent_progress_restarts_the_landing_stall_window():
    sup = supervisor()
    t = fly(sup)
    z = 1.3
    sup.land(inputs(t, pose=(0, 0, z, 0)), SAFE)
    # A real descent slower than the commanded 0.4 m/s still makes progress.
    for _ in range(200):
        t += 0.2
        z -= 0.02 * 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True, climb_mps=-0.02))
        assert Arm(False) not in actions
        assert sup.state == LANDING
    assert "no_safe_ground" not in [a.code for a in sup.alerts()]


@pytest.mark.parametrize("emergency", [False, True])
@pytest.mark.parametrize(
    "offset, disarms", [(0.14, True), (-0.12, True), (-0.2, False), (0.16, False)]
)
def test_known_ground_touchdown_requires_proximity(offset, disarms, emergency):
    sup = supervisor()
    t = fly(sup)
    pose = (0, 0, GROUND + offset, 0)
    sup.land(inputs(t, pose=pose), SAFE)
    if emergency:
        sup.stop(inputs(t, pose=pose))
        sup.battery.charge = 0.02
        t += 0.2
        sup.tick(inputs(t, pose=pose, armed=True))
        assert sup.state == EMERGENCY_LANDING
    did_disarm = False
    for _ in range(150):
        t += 0.2
        actions = sup.tick(inputs(t, pose=pose, armed=True))
        if Arm(False) in actions:
            did_disarm = True
            break
        if sup.state == FLYING:
            break
    assert did_disarm is disarms
    if disarms:
        assert sup.state == LANDED
    else:
        assert sup.state == (EMERGENCY_LANDING if emergency else FLYING)
        alert = next(a for a in sup.alerts() if a.code == "no_safe_ground")
        assert alert.level == "critical"
        assert "stalled" in alert.message


def test_sideways_landing_approach_stalls_even_at_the_sites_ground_height():
    sup = supervisor()
    t = fly(sup)
    pose = (2, 0, GROUND, 0)
    sup.land(inputs(t, pose=pose), SAFE)
    sup.tick(inputs(t + 0.2, pose=pose, armed=True))
    actions = sup.tick(inputs(t + 20.3, pose=pose, armed=True))
    assert sup.state == FLYING
    assert holds(actions) == [Hold(*pose)]
    assert Arm(False) not in actions
    assert (
        next(a for a in sup.alerts() if a.code == "no_safe_ground").level == "critical"
    )


def test_touchdown_requires_a_fresh_settle_after_sideways_drift():
    sup = supervisor()
    t = fly(sup)
    sup.land(inputs(t), SAFE)
    # The setpoint is below the stationary drone: touchdown settling starts.
    actions = sup.tick(inputs(t + 0.8, armed=True))
    assert Arm(False) not in actions
    actions = sup.tick(inputs(t + 1.2, pose=(0.21, 0, GROUND, 0), armed=True))
    assert Arm(False) not in actions
    # Returning after the old settle deadline must not disarm immediately.
    actions = sup.tick(inputs(t + 2.0, armed=True))
    assert Arm(False) not in actions and sup.state == LANDING
    actions = sup.tick(inputs(t + 2.8, armed=True))
    assert Arm(False) not in actions
    actions = sup.tick(inputs(t + 3.1, armed=True))
    assert Arm(False) in actions and sup.state == LANDED


@pytest.mark.parametrize("distance", [0.0, 0.2])
def test_emergency_after_stalled_landing_preserves_nearby_ground(distance):
    sup = supervisor()
    t, _actions = stalled_landing(sup)
    sup.battery.charge = 0.02
    pose = (distance, 0, 1.3, 0)
    t += 0.2
    sup.tick(inputs(t, pose=pose, armed=True))
    assert sup.state == EMERGENCY_LANDING
    for _ in range(150):
        t += 0.2
        actions = sup.tick(inputs(t, pose=pose, armed=True))
        assert Arm(False) not in actions
        assert sup.state == EMERGENCY_LANDING
    alerts = [a for a in sup.alerts() if a.code == "no_safe_ground"]
    assert len(alerts) == 1 and alerts[0].level == "critical"
    assert alerts[0].message == "Emergency landing stalled away from observed ground"
    # A persistent stall does not create a new alert on every tick.
    sup.tick(inputs(t + 0.2, pose=pose, armed=True))
    assert next(a for a in sup.alerts() if a.code == "no_safe_ground") is alerts[0]
    # Once it really reaches the pad, emergency landing may disarm.
    for _ in range(15):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(distance, 0, GROUND, 0), armed=True))
        if Arm(False) in actions:
            break
    assert Arm(False) in actions and sup.state == LANDED
    assert "no_safe_ground" not in [a.code for a in sup.alerts()]


def land_on_upper_pad(sup):
    t = fly(sup)
    ground = 2.0
    z = ground + GROUND + 1.2
    sup.land(inputs(t, pose=(0, 0, z, 0)), LandingCheck(True, 0, 0, ground))
    for _ in range(150):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True))
        z = max(ground + GROUND, holds(actions)[0].z)
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    return t


def test_touchdown_forgets_the_previous_landing_site():
    sup = supervisor()
    land_on_upper_pad(sup)
    assert sup._landing_site is None


def test_new_takeoff_forgets_old_level_and_emergency_uses_current_takeoff_ground():
    sup = supervisor(recharge_s=0)
    t = land_on_upper_pad(sup)
    # The disarmed drone was moved to the lower level before its next flight.
    reason, _actions = sup.takeoff(inputs(t), True)
    assert reason is None
    assert sup._landing_site is None
    sup.battery.charge = 0.02
    t += 0.2
    sup.tick(inputs(t, pose=(0, 0, 0.6, 0), armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert sup._landing_site == (0, 0, 0.0)
    # It cannot claim touchdown above the new pad, or descend to the old floor.
    for _ in range(30):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, 0.6, 0), armed=True))
        assert Arm(False) not in actions
    for _ in range(15):
        t += 0.2
        actions = sup.tick(inputs(t, armed=True))
        if Arm(False) in actions:
            break
    assert Arm(False) in actions and sup.state == LANDED


def test_stalled_home_landing_preserves_exploration_after_recharge_and_relaunch():
    sup = supervisor(auto_relaunch=True)
    t = fly(sup)
    sup.battery.charge = 0.2
    t += 0.2
    sup.tick(inputs(t, pose=(300, 0, 1.3, 0), armed=True, exploring=True))
    assert sup.state == RETURNING
    pose = (0, 0, 1.3, 0)
    sup.route_finished(inputs(t, pose=pose), "return_home", True, SAFE)
    for _ in range(150):
        t += 0.2
        actions = sup.tick(inputs(t, pose=pose, armed=True))
        assert Arm(False) not in actions
        if sup.state == FLYING:
            break
    assert sup.state == FLYING
    # Retry after the obstruction clears; exploration has already stopped.
    sup.land(inputs(t, pose=pose), SAFE, qualified=True)
    z = pose[2]
    for _ in range(150):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True))
        z = max(GROUND, holds(actions)[0].z)
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    t += 300.0
    actions = sup.tick(inputs(t), space_above_clear=True)
    assert Arm(True) in actions
    for _ in range(30):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, GROUND + 1.2, 0), armed=True))
        if sup.state == FLYING:
            break
    assert sup.state == FLYING
    assert StartExploration() in actions


def test_critical_battery_during_sideways_landing_approach_lands_in_place():
    sup = supervisor()
    t = fly(sup)
    pose = (2, 0, 1.3, 0)
    sup.land(inputs(t, pose=pose), SAFE)
    sup.battery.charge = 0.02
    actions = sup.tick(inputs(t + 0.2, pose=pose, armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert CancelRoute() in actions and LeaveFleet() in actions
    assert holds(actions) == [Hold(*pose)]
    assert Arm(False) not in actions


@pytest.mark.parametrize(
    "pose, critical",
    [
        ((2, 0, 1.3, 0), False),
        ((0, 0, GROUND - 0.2, 0), False),
        ((0, 0, GROUND - 0.2, 0), True),
    ],
)
def test_landing_stall_covers_sideways_approach_and_below_observed_ground(
    pose, critical
):
    sup = supervisor()
    t = fly(sup)
    sup.land(inputs(t, pose=pose), SAFE)
    sup.tick(inputs(t + 0.2, pose=pose, armed=True))
    if critical:
        sup.battery.charge = 0.02
    actions = sup.tick(inputs(t + 19.0, pose=pose, armed=True))
    assert sup.state == LANDING
    assert Arm(False) not in actions
    actions = sup.tick(inputs(t + 20.3, pose=pose, armed=True))
    assert sup.state == (EMERGENCY_LANDING if critical else FLYING)
    assert holds(actions) == [Hold(*pose)]
    assert CancelRoute() in actions and Arm(False) not in actions
    assert (
        next(a for a in sup.alerts() if a.code == "no_safe_ground").level == "critical"
    )


def test_emergency_away_from_last_landing_site_discards_its_ground():
    sup = supervisor()
    t = fly(sup)
    sup.land(inputs(t, pose=(0, 0, 1.3, 0)), SAFE)
    sup.stop(inputs(t, pose=(0, 0, 1.3, 0)))
    sup.battery.charge = 0.02
    pose = (0.21, 0, 1.3, 0)
    actions = sup.tick(inputs(t + 0.2, pose=pose, armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert sup._landing_site == (0.21, 0, None)
    assert Arm(False) not in actions


def test_critical_battery_while_returning_emergency_lands():
    sup = supervisor()
    t = fly(sup)
    pose = (10, 0, 1.3, 0)
    sup.operator_return(inputs(t, pose=pose))
    assert sup.state == RETURNING
    sup.battery.charge = 0.02
    actions = sup.tick(inputs(t + 0.2, pose=pose, armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert CancelRoute() in actions and LeaveFleet() in actions
    assert holds(actions) == [Hold(*pose)]
    assert Arm(False) not in actions


def test_stop_during_takeoff_hovers_without_disarming():
    sup = supervisor()
    sup.takeoff(inputs(0.0), True)
    pose = (0, 0, 0.6, 0.2)
    actions = sup.stop(inputs(0.5, pose=pose, armed=True))
    assert sup.state == FLYING
    assert CancelRoute() in actions and StopExploration() in actions
    assert holds(actions) == [Hold(*pose)]
    assert Arm(False) not in actions


def test_the_collision_alert_clears_after_a_quiet_spell():
    """Task 15 Step 9: the alert stayed up for the rest of the flight."""
    from adapters.flight_supervisor import COLLISION_CLEAR_S

    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t, pose=(0, 0, 1.3, 0), armed=True, colliding=True))
    assert "collision" in [a.code for a in sup.alerts()]
    t += COLLISION_CLEAR_S - 0.5
    sup.tick(inputs(t, pose=(0, 0, 1.3, 0), armed=True))
    assert "collision" in [a.code for a in sup.alerts()]
    # A new contact restarts the quiet spell.
    sup.tick(inputs(t, pose=(0, 0, 1.3, 0), armed=True, colliding=True))
    t += COLLISION_CLEAR_S - 0.5
    sup.tick(inputs(t, pose=(0, 0, 1.3, 0), armed=True))
    assert "collision" in [a.code for a in sup.alerts()]
    t += 1.0
    sup.tick(inputs(t, pose=(0, 0, 1.3, 0), armed=True))
    assert "collision" not in [a.code for a in sup.alerts()]


def test_touchdown_clears_the_collision_alert():
    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t, pose=(0, 0, GROUND + 1.2, 0), armed=True, colliding=True))
    sup.land(inputs(t, pose=(0, 0, GROUND + 1.2, 0)), SAFE, qualified=True)
    z = GROUND + 1.2
    for _ in range(200):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True, colliding=True))
        z = max(GROUND, holds(actions)[0].z)
        if sup.state == LANDED:
            break
    assert sup.state == LANDED
    assert "collision" not in [a.code for a in sup.alerts()]
    # Resting on the pad is contact, not a collision.
    sup.tick(inputs(t + 1.0, colliding=True))
    assert "collision" not in [a.code for a in sup.alerts()]


@pytest.mark.parametrize("emergency", [False, True])
def test_the_collision_alert_stays_while_contact_lasts_through_a_landing(emergency):
    """Task 15 review r3 F1: a drone blocked in contact while it lands keeps
    its collision alert until the contact ends or it touches down."""
    from adapters.flight_supervisor import COLLISION_CLEAR_S

    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t, pose=(0, 0, 1.3, 0), armed=True, colliding=True))
    if emergency:
        sup._emergency(inputs(t, pose=(0, 0, 1.3, 0)), "test")
        # Over known ground, so 1.3 m up is not taken for a touchdown.
        sup._landing_site = (0.0, 0.0, 0.0)
    else:
        sup.land(inputs(t, pose=(0, 0, 1.3, 0)), SAFE)
    # Held 1.3 m up, against something, well past COLLISION_CLEAR_S.
    end = t + 2 * COLLISION_CLEAR_S
    while t < end:
        t += 0.2
        sup.tick(inputs(t, pose=(0, 0, 1.3, 0), armed=True, colliding=True))
        assert sup.state in (LANDING, EMERGENCY_LANDING, FLYING)
        assert "collision" in [a.code for a in sup.alerts()]


def test_touchdown_clears_a_retreat_failure():
    sup = supervisor()
    t = fly(sup)
    sup._alert("retreat_stopped", "warn", "recovering automatically")
    sup.land(inputs(t, pose=(0, 0, GROUND + 1.2, 0)), SAFE, qualified=True)
    z = GROUND + 1.2
    for _ in range(200):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True))
        z = max(GROUND, holds(actions)[0].z)
        if sup.state == LANDED:
            break
    assert sup.state == LANDED
    assert "retreat_stopped" not in [a.code for a in sup.alerts()]


from adapters.flight_supervisor import RejoinFleet as _Rejoin


def test_an_operator_task_leaves_the_fleet_and_ends_in_scouting():
    sup = supervisor()
    assert sup.start_operator_task(inputs(0.0), "explore_region")[0] == LANDED_REASON
    t = fly(sup)
    reason, actions = sup.start_operator_task(inputs(t), "explore_region")
    assert reason is None and LeaveFleet() in actions
    assert sup.operator_task == "explore_region"
    scout = sup.end_operator_task(inputs(t + 1))
    assert _Rejoin() in scout and StartExploration() in scout
    assert sup.operator_task is None


def test_low_battery_breaks_off_an_operator_task_and_says_so():
    sup = supervisor()
    t = fly(sup)
    sup.start_operator_task(inputs(t), "explore_region")
    sup.battery.charge = 0.2
    sup.tick(inputs(t + 0.2, pose=(300.0, 0.0, 1.325, 0.0), armed=True))
    assert sup.state == RETURNING and sup.operator_task is None
    alert = next(a for a in sup.alerts() if a.code == "low_battery_return")
    assert "operator task" in alert.message


def test_an_operator_task_the_operator_took_over_ends_without_scouting():
    """A Stop, a goal or teleop took the drone off its task: the task ends,
    and nothing starts scouting behind the operator's back."""
    sup = supervisor()
    t = fly(sup)
    sup.start_operator_task(inputs(t), "explore_region")
    assert sup.end_operator_task(inputs(t + 1), resume_scouting=False) == []
    assert sup.operator_task is None


@pytest.mark.parametrize("command", ["stop", "land", "return"])
def test_a_stop_a_landing_or_a_return_ends_the_operator_task(command):
    sup = supervisor()
    t = fly(sup)
    sup.start_operator_task(inputs(t), "explore_region")
    here = inputs(t + 1, pose=(0.0, 0.0, GROUND + 1.2, 0.0), armed=True)
    if command == "stop":
        sup.stop(here)
    elif command == "land":
        sup.land(here, SAFE)
    else:
        sup.operator_return(here)
    assert sup.operator_task is None
    assert sup.telemetry(t + 1)["operator_task"] is None


def test_an_operator_task_ends_with_nothing_to_resume_once_not_flying():
    sup = supervisor()
    t = fly(sup)
    sup.start_operator_task(inputs(t), "explore_region")
    sup.operator_return(inputs(t + 1))
    assert sup.end_operator_task(inputs(t + 2)) == []


# ------------------------------------ landing at home (diag-drone3 §2.1-2.3)

UNSAFE_HOME = LandingCheck(False, 0.0, 0.0, None, "no safe site within 1 m of the pad")


def returned(sup, t):
    """A low-battery-free return, arrived over the pad at 1.3 m."""
    sup.operator_return(inputs(t, pose=(10, 0, 1.3, 0)))
    return inputs(t + 5, pose=(0.1, 0, 1.3, 0.2), armed=True)


def test_no_safe_site_at_home_holds_over_the_pad_and_alerts():
    sup = supervisor()
    t = fly(sup)
    here = returned(sup, t)
    actions = sup.route_finished(here, "return_home", True, UNSAFE_HOME)
    assert sup.state == RETURNING and sup.holding_home
    assert holds(actions) == [Hold(HOME[0], HOME[1], 1.3, 0.2)]
    assert CancelRoute() in actions
    alert = next(a for a in sup.alerts() if a.code == "no_home_site")
    assert "no safe landing site at home" in alert.message.lower()
    # Nothing lands while it holds, and no second return is started.
    for k in range(10):
        actions = sup.tick(
            inputs(
                t + 6 + k, pose=(0.0, 0, 1.3, 0.2), armed=True, home_site=UNSAFE_HOME
            )
        )
        assert FlyHome() not in actions
    assert sup.state == RETURNING


def test_a_home_site_that_clears_is_landed_on():
    sup = supervisor()
    t = fly(sup)
    here = returned(sup, t)
    sup.route_finished(here, "return_home", True, UNSAFE_HOME)
    site = LandingCheck(True, 0.4, 0.0, 0.0)
    sup.tick(inputs(t + 6, pose=(0.0, 0, 1.3, 0), armed=True, home_site=site))
    assert sup.state == LANDING and not sup.holding_home
    assert "no_home_site" not in [a.code for a in sup.alerts()]


def test_critical_battery_while_holding_lands_at_any_safe_site_without_recharge():
    sup = supervisor()
    t = fly(sup)
    here = returned(sup, t)
    sup.route_finished(here, "return_home", True, UNSAFE_HOME)
    sup.battery.charge = 0.02
    away = LandingCheck(True, 1.6, 0.0, 0.0)
    actions = sup.tick(
        inputs(
            t + 6,
            pose=(0.0, 0, 1.3, 0),
            armed=True,
            home_site=UNSAFE_HOME,
            away_site=away,
        )
    )
    assert sup.state == EMERGENCY_LANDING
    assert holds(actions) == [Hold(1.6, 0.0, 1.3, 0.0)]
    codes = {a.code: a for a in sup.alerts()}
    assert "no recharge" in codes["no_recharge"].message


def test_critical_battery_with_no_safe_site_anywhere_lands_in_place():
    sup = supervisor()
    t = fly(sup)
    sup.route_finished(returned(sup, t), "return_home", True, UNSAFE_HOME)
    sup.battery.charge = 0.02
    unsafe = LandingCheck(False, 0.0, 0.0, None, "no safe observed ground within 3 m")
    actions = sup.tick(
        inputs(
            t + 6,
            pose=(0.0, 0, 1.3, 0),
            armed=True,
            home_site=UNSAFE_HOME,
            away_site=unsafe,
        )
    )
    assert sup.state == EMERGENCY_LANDING
    assert holds(actions) == [Hold(0.0, 0.0, 1.3, 0.0)]


def test_an_operator_stop_ends_the_hold_at_home():
    sup = supervisor()
    t = fly(sup)
    sup.route_finished(returned(sup, t), "return_home", True, UNSAFE_HOME)
    sup.stop(inputs(t + 6, pose=(0.0, 0, 1.3, 0)))
    assert sup.state == FLYING and not sup.holding_home


def test_a_touchdown_away_from_home_says_no_recharge_follows():
    sup = supervisor(auto_relaunch=True)
    t = fly(sup)
    sup.land(inputs(t, pose=(3.0, 0, 1.3, 0)), LandingCheck(True, 3.0, 0.0, 0.0))
    z = 1.3
    for _ in range(200):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(3.0, 0, z, 0), armed=True))
        z = max(GROUND, holds(actions)[0].z) if holds(actions) else z
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    alert = next(a for a in sup.alerts() if a.code == "no_recharge")
    assert "3.0 m from home" in alert.message
    assert sup.battery.recharge_remaining_s(t) is None


def test_the_time_needed_home_carries_the_whole_return_overhead():
    sup = supervisor()
    t = fly(sup)
    here = inputs(t + 0.2, pose=(0, 0, GROUND + 1.18, 0), armed=True, home_route_m=4.73)
    sup.tick(here)
    needed = sup.telemetry(t + 0.2, GROUND + 1.18)["needed_home_s"]
    expected = 4.73 * 1.3 / 3.0 + sup.config.return_overhead_s(1.18) + 120.0
    assert needed == pytest.approx(expected, abs=0.05)


def test_a_landing_arriving_at_speed_settles_over_the_site_before_descending():
    """diag-drone3 §3: the return's landing began at about 2 m/s; the drone
    overshot the pad and descended while swinging back."""
    sup = supervisor()
    t = fly(sup)
    sup.land(inputs(t, pose=(0, 0, 1.3, 0)), SAFE)
    fast = sup.tick(inputs(t + 0.2, pose=(0, 0, 1.3, 0), armed=True, speed_mps=1.5))
    assert holds(fast)[0].z == pytest.approx(1.3)
    slow = sup.tick(inputs(t + 0.4, pose=(0, 0, 1.3, 0), armed=True, speed_mps=0.1))
    assert holds(slow)[0].z < 1.3


def test_a_blocked_return_flies_home_and_explores_again_after_the_relaunch():
    """Operator ruling after diag-drone3 §1.5: blocked exploration is
    retried, then the drone returns home; after the recharge and the
    relaunch it explores again, with a fresh map."""
    sup = supervisor()
    t = fly(sup)
    actions = sup.blocked_return(inputs(t, pose=(10, 0, 1.3, 0)), "no route")
    assert sup.state == RETURNING
    assert FlyHome() in actions and StopExploration() in actions
    assert LeaveFleet() in actions
    alert = next(a for a in sup.alerts() if a.code == "blocked_return")
    assert "no route" in alert.message
    assert sup._resume_exploration


def test_a_blocked_return_is_only_from_flying():
    sup = supervisor()
    assert sup.blocked_return(inputs(0.0), "x") == []
    assert sup.state == LANDED


# Fix round 1, C1: a critical landing on a site away from the drone first
# flies there level, at its altitude, then descends vertically over it.


def critical_away(sup, t, away=LandingCheck(True, 1.6, 0.0, 0.0)):
    sup.route_finished(returned(sup, t), "return_home", True, UNSAFE_HOME)
    sup.battery.charge = 0.02
    return sup.tick(
        inputs(
            t + 6,
            pose=(0.0, 0, 1.3, 0),
            armed=True,
            home_site=UNSAFE_HOME,
            away_site=away,
        )
    )


def test_a_critical_landing_away_holds_its_altitude_until_over_the_site():
    sup = supervisor()
    t = fly(sup)
    critical_away(sup, t)
    x, now, heights = 0.0, t + 6, []
    for _ in range(20):
        now += 0.2
        x = min(1.6, x + 0.2)
        actions = sup.tick(inputs(now, pose=(x, 0, 1.3, 0), armed=True))
        hold = holds(actions)[0]
        assert (hold.x, hold.y) == (1.6, 0.0)
        heights.append((x, hold.z))
    approaching = [z for x, z in heights if 1.6 - x > 0.2]
    over = [z for x, z in heights if 1.6 - x <= 0.2]
    assert approaching and all(z == pytest.approx(1.3) for z in approaching)
    assert over[-1] < 1.3 - 0.1  # descending, vertically over the site


def test_an_approach_that_never_arrives_descends_in_place():
    from adapters.flight_supervisor import EMERGENCY_APPROACH_S

    sup = supervisor()
    t = fly(sup)
    critical_away(sup, t)
    now = t + 6
    while now < t + 6 + EMERGENCY_APPROACH_S + 0.5:
        now += 0.2
        actions = sup.tick(inputs(now, pose=(0.3, 0, 1.3, 0), armed=True))
    hold = holds(actions)[0]
    assert (hold.x, hold.y) == (0.3, 0.0) and hold.z < 1.3
    assert (
        "approach"
        in next(a for a in sup.alerts() if a.code == "emergency_landing").message
    )


def test_a_home_site_appearing_at_critical_battery_is_kept_until_landed_on():
    """Review r0 I2: the home site was landed on as an ordinary landing,
    and the next critical tick replaced it with the drone's position."""
    sup = supervisor()
    t = fly(sup)
    sup.route_finished(returned(sup, t), "return_home", True, UNSAFE_HOME)
    sup.battery.charge = 0.02
    site = LandingCheck(True, 0.8, 0.0, 0.0)
    now = t + 6
    sup.tick(inputs(now, pose=(0.0, 0, 1.3, 0), armed=True, home_site=site))
    assert sup.state == EMERGENCY_LANDING
    assert "no_recharge" not in [a.code for a in sup.alerts()]
    x = 0.0
    for _ in range(8):
        now += 0.2
        x += 0.05
        # The bridge's next computations need not find the site again.
        actions = sup.tick(inputs(now, pose=(x, 0, 1.3, 0), armed=True))
        hold = holds(actions)[0]
        assert (hold.x, hold.y, hold.z) == (0.8, 0.0, 1.3)
    assert sup._landing_site[:2] == (0.8, 0.0)


# Fix round 1, I7: only a qualified home landing (its site passed the home
# checks) recharges; `no_recharge` stays until the next take-off.


def land_and_settle(sup, t, x, qualified=None, emergency_site=None):
    site = LandingCheck(True, x, 0.0, 0.0)
    if emergency_site is not None:
        sup._emergency(inputs(t, pose=(x, 0, 1.3, 0)), "test", site=site)
    elif qualified is None:
        sup.land(inputs(t, pose=(x, 0, 1.3, 0)), site)
    else:
        sup.land(inputs(t, pose=(x, 0, 1.3, 0)), site, qualified=qualified)
    z = 1.3
    for _ in range(300):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(x, 0, z, 0), armed=True))
        if holds(actions):
            z = max(GROUND, holds(actions)[0].z)
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    return t


def test_a_qualified_home_landing_recharges():
    sup = supervisor(auto_relaunch=True)
    t = land_and_settle(sup, fly(sup), 0.3, qualified=True)
    assert sup.battery.recharge_remaining_s(t) is not None
    assert "no_recharge" not in [a.code for a in sup.alerts()]


def test_an_unqualified_landing_by_the_pad_never_recharges():
    """Review r0 I7: an emergency site can be the pad's floor while its
    take-off clearance fails; nearness alone started a recharge."""
    for how in ({"qualified": False}, {"emergency_site": True}, {}):
        sup = supervisor(auto_relaunch=True)
        t = land_and_settle(sup, fly(sup), 0.3, **how)
        assert sup.battery.recharge_remaining_s(t) is None, how
        for _ in range(10):
            t += 0.2
            sup.tick(inputs(t))
        alert = next(a for a in sup.alerts() if a.code == "no_recharge")
        assert "not on a qualified home site" in alert.message
        sup.takeoff(inputs(t), True)
        assert "no_recharge" not in [a.code for a in sup.alerts()]


def test_a_descent_never_commands_an_ascent():
    """Review r1 I2: a site's ground above the drone put the descent's
    floor over it; the floor is clamped to the drone's height."""
    sup = supervisor()
    t = fly(sup)
    sup.battery.charge = 0.02
    high = LandingCheck(True, 0.0, 0.0, 1.8)
    sup._emergency(inputs(t, pose=(0.0, 0, 1.3, 0)), "test", site=high)
    for k in range(10):
        actions = sup.tick(inputs(t + 0.2 * (k + 1), pose=(0.0, 0, 1.3, 0), armed=True))
        assert holds(actions)[0].z <= 1.3


def test_a_qualified_home_approach_crossing_the_critical_level_keeps_its_site():
    """Review r1 I3: a home site appeared just above the critical level; the
    ordinary landing's approach crossed 60 s left off-site, and the
    emergency replaced the site with the drone's position."""
    sup = supervisor()
    t = fly(sup)
    sup.route_finished(returned(sup, t), "return_home", True, UNSAFE_HOME)
    sup.tick(inputs(t + 6, pose=(0.0, 0, 1.3, 0), armed=True, home_site=UNSAFE_HOME))
    per_charge = sup.config.battery.flight_time_s / 1.15
    sup.battery.charge = 60.4 / per_charge
    site = LandingCheck(True, 0.8, 0.0, 0.0)
    sup.tick(inputs(t + 6.01, pose=(0.0, 0, 1.3, 0), armed=True, home_site=site))
    assert sup.state == LANDING and sup._recharge_authorized
    sup.battery.charge = 59.8 / per_charge
    actions = sup.tick(inputs(t + 6.2, pose=(0.1, 0, 1.3, 0), armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert (holds(actions)[0].x, holds(actions)[0].y, holds(actions)[0].z) == (
        0.8,
        0.0,
        1.3,
    )
    assert sup._landing_site == (0.8, 0.0, 0.0)
    assert sup._recharge_authorized
    actions = sup.tick(inputs(t + 6.4, pose=(0.3, 0, 1.3, 0), armed=True))
    assert (holds(actions)[0].x, holds(actions)[0].y, holds(actions)[0].z) == (
        0.8,
        0.0,
        1.3,
    )


def test_an_unchecked_approach_turning_critical_descends_in_place():
    """Review r2 I3: recharge authorization is no proof the approach was
    checked. An operator landing with an unchecked approach that turns
    critical off-site descends in place; its recharge then follows the
    in-place site's own home check."""
    sup = supervisor()
    t = fly(sup)
    site = LandingCheck(True, 2.4, 0.0, 0.0)
    sup.land(inputs(t, pose=(0.0, 0, 1.3, 0)), site, qualified=True)
    assert sup._recharge_authorized and not sup._approach_checked
    sup.battery.charge = 0.02
    actions = sup.tick(inputs(t + 0.2, pose=(0.3, 0, 1.3, 0), armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert (holds(actions)[0].x, holds(actions)[0].y) == (0.3, 0.0)
    assert not sup._recharge_authorized


def test_an_unchecked_approach_over_a_home_site_keeps_its_qualification():
    sup = supervisor()
    t = fly(sup)
    site = LandingCheck(True, 2.4, 0.0, 0.0)
    sup.land(inputs(t, pose=(0.0, 0, 1.3, 0)), site, qualified=True)
    sup.battery.charge = 0.02
    here = LandingCheck(True, 0.3, 0.0, 0.0)
    sup.tick(
        inputs(
            t + 0.2, pose=(0.3, 0, 1.3, 0), armed=True, here_site=here, here_home=True
        )
    )
    assert sup.state == EMERGENCY_LANDING
    assert sup._landing_site == (0.3, 0.0, 0.0) and sup._recharge_authorized


def test_a_checked_unqualified_approach_promoted_at_critical_lands_without_recharge():
    """Review r3, choice 1: a checked approach to a site that is not a home
    site is kept at the critical level, and its touchdown, even by the pad,
    recharges nothing."""
    sup = supervisor(auto_relaunch=True)
    t = fly(sup)
    site = LandingCheck(True, 0.6, 0.0, 0.0)
    sup.land(
        inputs(t, pose=(0.0, 0, 1.3, 0)), site, qualified=False, approach_checked=True
    )
    sup.battery.charge = 0.02
    x, z = 0.0, 1.3
    for _ in range(400):
        t += 0.2
        x = min(0.6, x + 0.1)
        actions = sup.tick(inputs(t, pose=(x, 0, z, 0), armed=True))
        if holds(actions):
            hold = holds(actions)[0]
            assert (hold.x, hold.y) == (0.6, 0.0)
            z = max(GROUND, hold.z)
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    assert sup.battery.recharge_remaining_s(t) is None
    assert "no_recharge" in [a.code for a in sup.alerts()]


# Lane ego-health (diag-drone7, run drone-r5): EGO-Planner was OOM-killed and
# never came back; the adapter retried exploration and the return 43 times
# for nothing. Operator policy: pause the retries while EGO is down; if it is
# not back within `ego_down_land_s` (20 s), land at the nearest safe site;
# back before that, resume the objective from a fresh plan.

EGO_GONE = "no heartbeat for over 5 s and its node has left the ROS graph"


def ego_down_flying(sup, t, **fields):
    """EGO goes down while the drone explores at FAR; the actions."""
    return sup.tick(
        inputs(t, pose=FAR, armed=True, exploring=True, ego_down=EGO_GONE, **fields)
    )


def test_ego_down_while_exploring_pauses_it_and_alerts():
    sup = supervisor()
    t = fly(sup)
    actions = ego_down_flying(sup, t + 1)
    assert CancelRoute() in actions and StopExploration() in actions
    assert holds(actions) == [Hold(*FAR)]
    assert sup.state == FLYING and sup.ego_down
    alert = codes(sup)["ego_down"]
    assert alert.level == "critical"
    assert EGO_GONE in alert.message
    assert "trajectory planner" in sup.route_refusal("explore")
    assert "trajectory planner" in sup.route_refusal("navigate")
    # Nothing is retried while it is down.
    for k in range(50):
        actions = sup.tick(
            inputs(t + 1.2 + 0.2 * k, pose=FAR, armed=True, ego_down=EGO_GONE)
        )
        assert StartExploration() not in actions and FlyHome() not in actions
    assert sup.state == FLYING


def test_ego_back_within_the_grace_resumes_exploration_from_a_fresh_plan():
    sup = supervisor()
    t = fly(sup)
    ego_down_flying(sup, t + 1)
    sup.tick(inputs(t + 5, pose=FAR, armed=True, ego_down=EGO_GONE))
    actions = sup.tick(inputs(t + 9, pose=FAR, armed=True))
    assert StartExploration() in actions
    assert not sup.ego_down and sup.route_refusal("explore") is None
    assert "ego_down" not in codes(sup)
    recovered = codes(sup)["ego_recovered"]
    assert recovered.level == "info" and "resuming exploration" in recovered.message
    assert StartExploration() not in sup.tick(inputs(t + 9.2, pose=FAR, armed=True))


def test_a_blocked_exploration_held_for_a_retry_resumes_too():
    sup = supervisor()
    t = fly(sup)
    sup.tick(
        inputs(t + 1, pose=FAR, armed=True, exploration_held=True, ego_down=EGO_GONE)
    )
    assert StartExploration() in sup.tick(inputs(t + 4, pose=FAR, armed=True))


def test_a_hover_with_nothing_to_resume_stays_a_hover_after_recovery():
    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t + 1, pose=FAR, armed=True, ego_down=EGO_GONE))
    actions = sup.tick(inputs(t + 4, pose=FAR, armed=True))
    assert StartExploration() not in actions and FlyHome() not in actions
    assert "nothing to resume" in codes(sup)["ego_recovered"].message


def test_an_operator_stop_while_ego_is_down_resumes_nothing():
    sup = supervisor()
    t = fly(sup)
    ego_down_flying(sup, t + 1)
    sup.stop(inputs(t + 2, pose=FAR))
    assert StartExploration() not in sup.tick(inputs(t + 4, pose=FAR, armed=True))


def test_ego_down_breaks_off_an_operator_task_without_resuming_it():
    sup = supervisor()
    t = fly(sup)
    sup.start_operator_task(inputs(t), "explore_region")
    ego_down_flying(sup, t + 1)
    assert sup.operator_task is None
    assert "operator task" in codes(sup)["ego_down"].message
    assert StartExploration() not in sup.tick(inputs(t + 4, pose=FAR, armed=True))


def test_ego_down_while_returning_pauses_the_retries_without_counting_them():
    """Run drone-r5: 40 route-home retries in 290 s, all for nothing with
    no planner running. Paused, they are not failures; back, the return
    is asked for again with a fresh route and a fresh count."""
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=FAR))
    sup.route_finished(inputs(t + 1, pose=FAR), "return_home", False, None)
    sup.route_finished(inputs(t + 2, pose=FAR), "return_home", False, None)
    assert "attempt 2" in codes(sup)["return_retry"].message
    actions = sup.tick(inputs(t + 3, pose=FAR, armed=True, ego_down=EGO_GONE))
    assert CancelRoute() in actions and holds(actions) == [Hold(*FAR)]
    assert sup.state == RETURNING and sup.ego_down
    assert sup.route_refusal("return_home") is not None
    failed = sup.route_finished(
        inputs(t + 4, pose=FAR, ego_down=EGO_GONE), "return_home", False, None
    )
    assert failed == []
    for k in range(60):
        actions = sup.tick(
            inputs(t + 4 + 0.25 * k, pose=FAR, armed=True, ego_down=EGO_GONE)
        )
        assert FlyHome() not in actions
    assert "attempt 2" in codes(sup)["return_retry"].message
    actions = sup.tick(inputs(t + 19.5, pose=FAR, armed=True))
    assert FlyHome() in actions
    assert "resuming the return" in codes(sup)["ego_recovered"].message
    retried = sup.route_finished(inputs(t + 21, pose=FAR), "return_home", False, None)
    assert "attempt 1" in codes(sup)["return_retry"].message
    assert FlyHome() in retried


@pytest.mark.parametrize("state", ["flying", "returning"])
def test_ego_still_down_after_the_grace_lands_at_the_nearest_safe_site(state):
    sup = supervisor()
    t = fly(sup)
    if state == "returning":
        sup.operator_return(inputs(t, pose=FAR))
    sup.tick(inputs(t + 1, pose=FAR, armed=True, exploring=True, ego_down=EGO_GONE))
    grace = sup.config.ego_down_land_s
    assert grace == 20.0
    sup.tick(inputs(t + 1 + grace - 0.2, pose=FAR, armed=True, ego_down=EGO_GONE))
    assert not sup.away_site_wanted
    sup.tick(inputs(t + 1 + grace, pose=FAR, armed=True, ego_down=EGO_GONE))
    assert sup.away_site_wanted
    actions = sup.tick(
        inputs(
            t + 1.2 + grace, pose=FAR, armed=True, ego_down=EGO_GONE, away_site=SITE_FAR
        )
    )
    assert sup.state == LANDING
    assert LeaveFleet() in actions and holds(actions) == [Hold(41.0, 0.5, 1.3, 0.0)]
    alert = codes(sup)["landing_away"]
    assert "trajectory planner down" in alert.message.lower()
    assert "41.0 m from home" in alert.message
    assert "ego_down" in codes(sup)
    # Back during the landing: it goes on landing.
    actions = sup.tick(inputs(t + 25, pose=(41.0, 0.5, 1.3, 0.0), armed=True))
    assert sup.state == LANDING and FlyHome() not in actions
    assert StartExploration() not in actions


def test_the_ego_down_grace_is_the_sessions():
    config = DroneConfig(ego_down_land_s=5.0)
    sup = FlightSupervisor(config, DroneBattery(config.battery, 3.0), 0.0)
    t = fly(sup)
    sup.tick(inputs(t + 1, pose=FAR, armed=True, ego_down=EGO_GONE))
    sup.tick(inputs(t + 6, pose=FAR, armed=True, ego_down=EGO_GONE, away_site=SITE_FAR))
    assert sup.state == LANDING


def test_with_no_site_after_the_grace_it_holds_and_the_emergency_stays_the_last_resort():
    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t + 1, pose=FAR, armed=True, ego_down=EGO_GONE))
    none = LandingCheck(False, 40.0, 0.0, None, "no safe observed ground within 3 m")
    actions = sup.tick(
        inputs(t + 22, pose=FAR, armed=True, ego_down=EGO_GONE, away_site=none)
    )
    assert sup.state == FLYING and actions == []
    message = codes(sup)["ego_down"].message
    assert "no safe landing site" in message and "within 3 m" in message
    sup.battery.charge = 0.02
    sup.tick(inputs(t + 22.2, pose=FAR, armed=True, ego_down=EGO_GONE, away_site=none))
    assert sup.state == EMERGENCY_LANDING


def test_a_low_battery_return_while_ego_is_down_waits_for_it():
    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t + 1, pose=FAR, armed=True, exploring=True, ego_down=EGO_GONE))
    here = inputs(t + 2, pose=FAR, armed=True, ego_down=EGO_GONE)
    leave(sup, sup._time_needed(here) + sup.config.battery.return_slack_s - 5.0)
    actions = sup.tick(here)
    assert sup.state == RETURNING and FlyHome() not in actions
    actions = sup.tick(inputs(t + 5, pose=FAR, armed=True))
    assert FlyHome() in actions and StartExploration() not in actions


def test_holding_over_the_pad_needs_no_planner():
    sup = supervisor()
    t = fly(sup)
    here = returned(sup, t)
    sup.route_finished(here, "return_home", True, UNSAFE_HOME)
    assert sup.holding_home
    for k in range(150):
        actions = sup.tick(
            inputs(
                t + 6 + 0.2 * k,
                pose=(0.0, 0, 1.3, 0.2),
                armed=True,
                ego_down=EGO_GONE,
                home_site=UNSAFE_HOME,
            )
        )
        assert CancelRoute() not in actions
    assert sup.holding_home and not sup.away_site_wanted
    sup.tick(
        inputs(
            t + 40,
            pose=(0.0, 0, 1.3, 0.2),
            armed=True,
            ego_down=EGO_GONE,
            home_site=SAFE,
        )
    )
    assert sup.state == LANDING


def test_ego_down_during_take_off_defers_exploring_until_it_is_back():
    sup = supervisor()
    sup._resume_exploration = True
    sup.takeoff(inputs(0.0), True)
    t, actions = 0.0, []
    while sup.state == TAKING_OFF:
        t += 0.2
        actions = sup.tick(
            inputs(t, pose=(0.0, 0.0, GROUND + 1.2, 0.0), armed=True, ego_down=EGO_GONE)
        )
    assert RejoinFleet() in actions and StartExploration() not in actions
    assert StartExploration() in sup.tick(
        inputs(t + 1, pose=(0.0, 0.0, GROUND + 1.2, 0.0), armed=True)
    )


def test_touchdown_clears_the_planner_alerts():
    sup = supervisor()
    t = fly(sup)
    z = 1.3
    sup.tick(inputs(t + 1, pose=(0, 0, z, 0), armed=True, ego_down=EGO_GONE))
    sup.land(inputs(t + 2, pose=(0, 0, z, 0)), SAFE, qualified=True)
    now = t + 2
    for _ in range(300):
        now += 0.2
        actions = sup.tick(
            inputs(now, pose=(0, 0, z, 0), armed=True, ego_down=EGO_GONE)
        )
        assert "ego_down" in codes(sup) or sup.state == LANDED
        z = max(GROUND, holds(actions)[0].z) if holds(actions) else z
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    assert "ego_down" not in codes(sup) and not sup.ego_down


def test_the_recovery_notice_clears_after_a_while():
    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t + 1, pose=FAR, armed=True, ego_down=EGO_GONE))
    sup.tick(inputs(t + 3, pose=FAR, armed=True))
    assert "ego_recovered" in codes(sup)
    sup.tick(inputs(t + 40, pose=FAR, armed=True))
    assert "ego_recovered" not in codes(sup)


def test_short_recoveries_do_not_reset_the_landing_grace():
    """Review r1 #2: EGO back for a few seconds between outages is no fresh
    start: the grace counts from the first outage until EGO has stayed
    back EGO_STABLE_S."""
    from adapters.flight_supervisor import EGO_STABLE_S

    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t + 1, pose=FAR, armed=True, exploring=True, ego_down=EGO_GONE))
    sup.tick(inputs(t + 11, pose=FAR, armed=True))  # back
    assert not sup.ego_down
    sup.tick(inputs(t + 16, pose=FAR, armed=True, ego_down=EGO_GONE))  # down again
    sup.tick(
        inputs(t + 20.8, pose=FAR, armed=True, ego_down=EGO_GONE, away_site=SITE_FAR)
    )
    assert sup.state == FLYING
    sup.tick(
        inputs(t + 21.0, pose=FAR, armed=True, ego_down=EGO_GONE, away_site=SITE_FAR)
    )
    assert sup.state == LANDING
    # Back for long enough, a later outage gets the whole grace.
    other = supervisor()
    t = fly(other)
    other.tick(inputs(t + 1, pose=FAR, armed=True, ego_down=EGO_GONE))
    other.tick(inputs(t + 11, pose=FAR, armed=True))
    later = t + 11 + EGO_STABLE_S + 1
    other.tick(inputs(later, pose=FAR, armed=True))
    other.tick(inputs(later + 1, pose=FAR, armed=True, ego_down=EGO_GONE))
    other.tick(
        inputs(later + 15, pose=FAR, armed=True, ego_down=EGO_GONE, away_site=SITE_FAR)
    )
    assert other.state == FLYING


def test_holding_over_an_unsafe_pad_lands_nearby_once_the_grace_is_over():
    """Review r1 #3: the outage deadline applies over the pad too; a home
    site still wins at once, and the critical level keeps its priority."""
    sup = supervisor()
    t = fly(sup)
    here = returned(sup, t)
    sup.route_finished(here, "return_home", True, UNSAFE_HOME)
    assert sup.holding_home
    nearby = LandingCheck(True, 1.5, 0.0, 0.0)
    pad = (0.0, 0, 1.3, 0.2)

    def tick(now, **fields):
        return sup.tick(
            inputs(
                now,
                pose=pad,
                armed=True,
                ego_down=EGO_GONE,
                home_site=UNSAFE_HOME,
                away_site=nearby,
                **fields,
            )
        )

    tick(t + 6)
    tick(t + 25.8)
    assert sup.holding_home and sup.state == RETURNING
    actions = tick(t + 26.0)
    assert sup.state == LANDING and not sup.holding_home
    assert holds(actions) == [Hold(1.5, 0.0, 1.3, 0.2)]
    assert "trajectory planner down" in codes(sup)["landing_away"].message.lower()


def test_a_generation_moved_between_two_ticks_drops_the_route_and_resumes_afresh():
    """Review r3 #2: an outage and its recovery may both pass between two
    flight ticks (ticks skipped while a worker held the goal lock). The
    generation moved: the route goes and the objective resumes from a fresh
    plan, as for any outage."""
    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t + 1, pose=FAR, armed=True, exploring=True, ego_generation=3))
    actions = sup.tick(
        inputs(t + 4, pose=FAR, armed=True, exploring=True, ego_generation=6)
    )
    assert actions[:2] == [CancelRoute(), StopExploration()]
    assert actions[-1] == StartExploration()
    assert "ego_recovered" in codes(sup) and "ego_down" not in codes(sup)
    assert sup.tick(inputs(t + 4.2, pose=FAR, armed=True, ego_generation=6)) == []
    sup.operator_return(inputs(t + 5, pose=FAR))
    sup.tick(inputs(t + 5.2, pose=FAR, armed=True, ego_generation=6))
    actions = sup.tick(inputs(t + 5.4, pose=FAR, armed=True, ego_generation=7))
    assert CancelRoute() in actions and actions[-1] == FlyHome()


def test_the_generation_seen_on_the_pad_is_no_change_in_flight():
    sup = supervisor()
    sup.tick(inputs(0.0, ego_generation=1))
    sup.tick(inputs(0.2, ego_generation=4))  # landed: just noted
    sup.takeoff(inputs(0.4, ego_generation=4), True)
    t = 0.4
    while sup.state == TAKING_OFF:
        t += 0.2
        sup.tick(
            inputs(t, pose=(0.0, 0.0, GROUND + 1.2, 0.0), armed=True, ego_generation=4)
        )
    assert "ego_recovered" not in codes(sup)


def no_plan_supervisor():
    """Keep the original 60 s replay as coverage of a configured threshold."""
    config = DroneConfig(no_plan_return_s=60)
    return FlightSupervisor(config, DroneBattery(config.battery, 3.0))


def no_plan_inputs(now, **fields):
    fields.setdefault("exploring", True)
    fields.setdefault("no_plan", True)
    return inputs(now, pose=(8.45, 1.70, 1.67, 0), armed=True, **fields)


def test_no_plan_drone_r6_wait_return_refused_then_qualified_landing():
    sup = no_plan_supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(114))
    assert not sup.tick(no_plan_inputs(173.9))
    actions = sup.tick(no_plan_inputs(174))
    assert sup.state == RETURNING and FlyHome() in actions
    assert {"no_plan", "blocked_return"} <= {a.code for a in sup.alerts()}
    assert sup.route_finished(no_plan_inputs(175), "return_home", False, None) == [
        FlyHome()
    ]
    sup.route_finished(no_plan_inputs(178), "return_home", False, None)
    assert sup.away_site_wanted
    sup.tick(no_plan_inputs(204.9, away_site=SAFE))
    assert sup.state == RETURNING
    actions = sup.tick(no_plan_inputs(205, away_site=SAFE))
    assert sup.state == LANDING and CancelRoute() in actions
    assert "no plan" in next(
        a.message.lower() for a in sup.alerts() if a.code == "landing_away"
    )
    assert not sup._recharge_authorized


@pytest.mark.parametrize("wait", [20, 30, 58.2])
def test_no_plan_brief_replanning_wait_does_not_return(wait):
    sup = no_plan_supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(10 + wait))
    sup.tick(no_plan_inputs(11 + wait, no_plan=False, path_active=True))
    sup.tick(no_plan_inputs(100))
    assert sup.state == FLYING
    assert "no_plan" not in {a.code for a in sup.alerts()}


def test_no_plan_ego_down_precedence_and_grace():
    sup = no_plan_supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    actions = sup.tick(no_plan_inputs(70, ego_down="node gone"))
    assert FlyHome() not in actions and sup.state == FLYING
    assert "no_plan" not in {a.code for a in sup.alerts()}
    sup.tick(no_plan_inputs(90, ego_down="node gone", away_site=SAFE))
    assert sup.state == LANDING
    assert "ego_down" in {a.code for a in sup.alerts()}


def test_no_plan_return_without_site_keeps_retrying_until_emergency():
    sup = no_plan_supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(70))
    sup.route_finished(no_plan_inputs(71), "return_home", False, None)
    sup.route_finished(no_plan_inputs(72), "return_home", False, None)
    unsafe = LandingCheck(False, 8, 1, None, "ground unobserved")
    actions = sup.tick(no_plan_inputs(102, away_site=unsafe))
    assert sup.state == RETURNING and FlyHome() in actions
    assert "no_landing_site" in {a.code for a in sup.alerts()}
    sup.battery.charge = 0.01
    sup.tick(no_plan_inputs(103, away_site=unsafe))
    assert sup.state == EMERGENCY_LANDING


def test_no_plan_return_path_and_operator_stop_clear_deadlines():
    sup = no_plan_supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(70))
    sup.route_finished(no_plan_inputs(71), "return_home", False, None)
    sup.tick(no_plan_inputs(90, path_active=True, no_plan=False))
    sup.tick(no_plan_inputs(105, away_site=SAFE, path_active=True, no_plan=False))
    assert sup.state == RETURNING
    sup.stop(no_plan_inputs(106))
    sup.tick(no_plan_inputs(107, exploring=False, no_plan=False))
    sup.tick(no_plan_inputs(200))
    assert sup.state == FLYING


def test_no_plan_clock_survives_blocked_hold_and_restart_but_not_operator_takeover():
    sup = no_plan_supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(40, exploring=False, exploration_held=True))
    actions = sup.tick(no_plan_inputs(70))
    assert sup.state == RETURNING and FlyHome() in actions
    sup.stop(no_plan_inputs(71))
    sup.tick(no_plan_inputs(80))
    sup.tick(no_plan_inputs(139, operator_epoch=1))
    sup.tick(no_plan_inputs(141, operator_epoch=1))
    assert sup.state == FLYING


def test_no_plan_custom_deadlines_and_ego_recovery_start_fresh():
    config = DroneConfig(no_plan_return_s=75, no_plan_land_s=40)
    sup = FlightSupervisor(config, DroneBattery(config.battery, 3.0))
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(70, ego_down="restart"))
    sup.tick(no_plan_inputs(75))  # EGO back within the grace
    sup.tick(no_plan_inputs(149))
    assert sup.state == FLYING
    sup.tick(no_plan_inputs(150))
    assert sup.state == RETURNING
    sup.route_finished(no_plan_inputs(151), "return_home", False, None)
    sup.tick(no_plan_inputs(190, away_site=SAFE))
    assert sup.state == RETURNING
    sup.tick(no_plan_inputs(191, away_site=SAFE))
    assert sup.state == LANDING


@pytest.mark.parametrize("state", [RETURNING, LANDING])
def test_no_plan_does_not_take_over_existing_return_or_landing(state):
    sup = no_plan_supervisor()
    fly(sup)
    if state == RETURNING:
        sup.operator_return(no_plan_inputs(10))
    else:
        sup.land(no_plan_inputs(10), SAFE)
    sup.tick(no_plan_inputs(11))
    sup.tick(no_plan_inputs(80))
    assert "no_plan" not in {a.code for a in sup.alerts()}


@pytest.mark.parametrize("between_ticks", [False, True])
def test_no_plan_return_preserves_escalation_after_ego_recovery(between_ticks):
    sup = supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10, ego_generation=1))
    sup.tick(no_plan_inputs(100, ego_generation=1))
    assert sup.state == RETURNING
    sup.route_finished(no_plan_inputs(101), "return_home", False, None)
    if not between_ticks:
        sup.tick(no_plan_inputs(102, ego_down="restart", ego_generation=2))
    actions = sup.tick(no_plan_inputs(107, ego_generation=2))
    assert FlyHome() in actions
    sup.route_finished(no_plan_inputs(108), "return_home", False, None)
    sup.tick(no_plan_inputs(137.9, away_site=SAFE, ego_generation=2))
    assert sup.state == RETURNING
    sup.tick(no_plan_inputs(138, away_site=SAFE, ego_generation=2))
    assert sup.state == LANDING
    assert "no plan" in codes(sup)["landing_away"].message.lower()


def test_no_plan_away_site_search_waits_for_refusal():
    sup = supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(100))
    assert sup.state == RETURNING
    assert not sup.away_site_wanted
    sup.route_finished(no_plan_inputs(101), "return_home", False, None)
    assert sup.away_site_wanted
    sup.tick(no_plan_inputs(102, no_plan=False, path_active=True))
    assert not sup.away_site_wanted


@pytest.mark.parametrize("clear", [False, True])
def test_no_route_and_no_site_vertical_landing_or_critical_hold(clear):
    sup = supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(100))
    sup.route_finished(no_plan_inputs(101), "return_home", False, None)
    here = LandingCheck(
        clear,
        8.45,
        1.70,
        0.0 if clear else None,
        None if clear else "landing_check: unobserved_fraction=1.000",
    )
    actions = sup.tick(no_plan_inputs(131, here_site=here))
    assert sup.battery.remaining_flight_s() > sup.config.battery.reserve_s
    if clear:
        assert sup.state == LANDING and CancelRoute() in actions
        assert sup._landing_site == (8.45, 1.70, 0.0)
        assert not sup._recharge_authorized
        assert (
            codes(sup)["landing_away"].message
            == "no route and no site: vertical descent"
        )
        assert "emergency_landing" not in codes(sup)
    else:
        assert sup.state == RETURNING and holds(actions)
        alert = codes(sup)["no_landing_site"]
        assert alert.level == "critical" and "operator" in alert.message.lower()
        assert "unobserved_fraction=1.000" in alert.message


def test_no_route_vertical_fallback_does_not_override_ego_down():
    sup = supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(100))
    sup.route_finished(no_plan_inputs(101), "return_home", False, None)
    here = LandingCheck(True, 8.45, 1.70, 0.0)
    sup.tick(no_plan_inputs(131, ego_down="node gone", here_site=here))
    sup.tick(no_plan_inputs(151, ego_down="node gone", here_site=here))
    assert sup.state == RETURNING
    assert "landing_away" not in codes(sup)
    assert codes(sup)["ego_down"].level == "critical"


def test_no_route_vertical_descent_touches_down_without_recharging_or_using_reserve():
    sup = supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10))
    sup.tick(no_plan_inputs(100))
    sup.route_finished(no_plan_inputs(101), "return_home", False, None)
    here = LandingCheck(True, 8.45, 1.70, 0.0)
    sup.tick(no_plan_inputs(131, here_site=here))
    assert sup.state == LANDING
    z = 1.67
    for k in range(1, 100):
        actions = sup.tick(
            inputs(131 + k * 0.2, pose=(8.45, 1.70, z, 0), armed=True, here_site=here)
        )
        for hold in holds(actions):
            assert (hold.x, hold.y) == (8.45, 1.70)
            z = max(GROUND, hold.z)
        if Arm(False) in actions:
            break
    assert sup.state == LANDED
    assert "no_recharge" in codes(sup)
    assert sup.battery.remaining_flight_s() > sup.config.battery.reserve_s


def test_no_plan_waits_for_exclusion_replan_grace_but_never_indefinitely():
    sup = no_plan_supervisor()
    fly(sup)
    sup.tick(no_plan_inputs(10, scouting_replan_until=83))
    sup.tick(no_plan_inputs(70, scouting_replan_until=83))
    assert sup.state == FLYING
    sup.tick(no_plan_inputs(82.9, scouting_replan_until=83))
    assert sup.state == FLYING
    # Repeated failures cannot extend the watchdog more than one 15 s grace.
    sup.tick(no_plan_inputs(85, scouting_replan_until=1000))
    assert sup.state == RETURNING
