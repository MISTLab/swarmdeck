"""The simulated battery and the return budget."""

import pytest

from adapters.drone_battery import (
    LAND_NOW,
    NO_ACTION,
    RETURN,
    DroneBattery,
    battery_verdict,
    drain_multiplier,
    time_needed_home,
)
from adapters.drone_config import BatteryConfig

CONFIG = BatteryConfig()


def test_twenty_minutes_of_hover_empty_the_battery():
    battery = DroneBattery(CONFIG, cruise_mps=3.0)
    for _ in range(1200):
        battery.step(1.0, armed=True, speed_mps=0.0, climb_mps=0.0)
    assert battery.charge == pytest.approx(0.0, abs=1e-9)


def test_speed_and_climb_drain_faster_and_descent_does_not_refund():
    assert drain_multiplier(CONFIG, 3.0, 0.0, 3.0) == pytest.approx(1.15)
    assert drain_multiplier(CONFIG, 0.0, 1.0, 3.0) == pytest.approx(1.5)
    assert drain_multiplier(CONFIG, 0.0, -1.0, 3.0) == pytest.approx(1.0)


def test_no_drain_when_disarmed():
    battery = DroneBattery(CONFIG, cruise_mps=3.0, charge=0.5)
    battery.step(600.0, armed=False, speed_mps=0.0, climb_mps=0.0)
    assert battery.charge == 0.5


def test_remaining_time_is_at_cruise():
    battery = DroneBattery(CONFIG, cruise_mps=3.0, charge=0.5)
    assert battery.remaining_flight_s() == pytest.approx(600.0 / 1.15)


def test_recharge_refills_after_recharge_s():
    battery = DroneBattery(CONFIG, cruise_mps=3.0, charge=0.2)
    battery.start_recharge(100.0)
    assert battery.recharge_remaining_s(250.0) == pytest.approx(150.0)
    assert battery.update_recharge(399.0) is False and battery.charge == 0.2
    assert battery.update_recharge(400.0) is True and battery.charge == 1.0
    assert battery.recharge_remaining_s(400.0) is None


def test_zero_recharge_is_an_instant_swap():
    battery = DroneBattery(BatteryConfig(recharge_s=0.0), cruise_mps=3.0, charge=0.2)
    battery.start_recharge(100.0)
    assert battery.charge == 1.0 and battery.recharge_remaining_s(100.0) is None


def test_the_route_home_is_padded_by_the_route_factor():
    needed = time_needed_home(CONFIG, 300.0, 100.0, 3.0, landing_s=5.0)
    assert needed == pytest.approx(300.0 * 1.3 / 3.0 + 5.0 + 120.0)


def test_unknown_route_uses_the_straight_line_fallback():
    needed = time_needed_home(CONFIG, None, 100.0, 3.0, landing_s=5.0)
    assert needed == pytest.approx(100.0 * 1.5 / 3.0 + 5.0 + 120.0)
    assert needed > CONFIG.reserve_s + 5.0


def test_verdicts():
    assert battery_verdict(CONFIG, 900.0, 300.0).action == NO_ACTION
    assert not battery_verdict(CONFIG, 900.0, 300.0).warning
    assert battery_verdict(CONFIG, 400.0, 300.0).warning
    assert battery_verdict(CONFIG, 300.0, 300.0).action == RETURN
    assert battery_verdict(CONFIG, 55.0, 30.0).action == LAND_NOW
    verdict = battery_verdict(CONFIG, 500.0, 320.0)
    assert verdict.margin_s == pytest.approx(180.0)


def test_the_return_is_due_within_the_slack_above_the_time_needed():
    """diag-drone6 §5.2: a return at 0 s margin leaves no room for a hiccup."""
    assert CONFIG.return_slack_s == 25.0
    assert battery_verdict(CONFIG, 325.0, 300.0).action == RETURN
    assert battery_verdict(CONFIG, 325.5, 300.0).action == NO_ACTION
    no_slack = BatteryConfig(return_slack_s=0.0)
    assert battery_verdict(no_slack, 300.0, 300.0).action == RETURN
    assert battery_verdict(no_slack, 300.5, 300.0).action == NO_ACTION
    # The margin stays the time left over the time needed.
    assert battery_verdict(CONFIG, 320.0, 300.0).margin_s == pytest.approx(20.0)


def test_a_margin_of_exactly_the_warning_margin_warns():
    verdict = battery_verdict(CONFIG, 500.0, 320.0)
    assert verdict.margin_s == CONFIG.warn_margin_s
    assert verdict.warning and verdict.action == NO_ACTION
    assert not battery_verdict(CONFIG, 500.5, 320.0).warning


def test_exactly_the_critical_level_lands_now():
    assert battery_verdict(CONFIG, CONFIG.critical_s, 30.0).action == LAND_NOW
    assert battery_verdict(CONFIG, CONFIG.critical_s + 0.5, 30.0).action == NO_ACTION


def test_landing_now_beats_returning():
    verdict = battery_verdict(CONFIG, 55.0, 300.0)
    assert verdict.action == LAND_NOW and verdict.warning


from adapters.drone_battery import flight_reach_m


def test_reach_is_what_is_left_after_landing_and_the_reserve():
    # (600 - 10 - 120) s at 3 m/s, over the 1.3 route factor.
    assert flight_reach_m(CONFIG, 600.0, 3.0, 10.0) == pytest.approx(470 * 3 / 1.3)
    assert flight_reach_m(CONFIG, 100.0, 3.0, 10.0) == 0.0
