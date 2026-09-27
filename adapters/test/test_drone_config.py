"""The drone's mission configuration."""

from types import SimpleNamespace as NS

import pytest

from adapters.drone_config import BatteryConfig, DroneConfig

FLIGHT = NS(cruise_mps=3.0, max_mps=5.0, height_band_m=(0.8, 2.5), takeoff_height_m=1.2)


def test_defaults_are_the_design_values():
    battery = BatteryConfig()
    assert battery.flight_time_s == 20 * 60
    assert battery.recharge_s == 300.0
    assert battery.takeoff_min == 0.40
    assert battery.auto_relaunch is False
    assert battery.reserve_s == 120.0
    assert battery.critical_s == 60.0
    assert (battery.route_factor, battery.straight_factor) == (1.3, 1.5)


def test_session_config_overrides_battery_and_flight():
    fleet = {
        "drone": {
            "takeoff_height_m": 1.5,
            "battery": {"auto_relaunch": True, "recharge_s": 0},
        }
    }
    config = DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)
    assert config.takeoff_height_m == 1.5
    assert config.cruise_mps == 3.0
    assert config.battery.auto_relaunch is True
    assert config.battery.recharge_s == 0.0
    assert DroneConfig.from_session({}, FLIGHT, 0.354, 0.125).battery == BatteryConfig()


@pytest.mark.parametrize(
    "fleet",
    [
        {"drone": {"battery": {"recharge_minutes": 5}}},
        {"drone": {"cruise": 4.0}},
        {"drone": {"takeoff_height_m": 3.0}},
        {"drone": {"battery": {"takeoff_min": 1.5}}},
    ],
)
def test_mistakes_in_the_session_config_are_refused(fleet):
    with pytest.raises(ValueError):
        DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)


def test_explore_here_region_and_teleop_limits_have_defaults_and_can_be_set():
    config = DroneConfig.from_session({}, FLIGHT, 0.354, 0.125)
    assert (
        config.explore_half_extent_m,
        config.explore_below_m,
        config.explore_above_m,
    ) == (5.0, 10.0, 2.0)
    assert (config.teleop_mps, config.teleop_yaw_rate_rps) == (1.0, 1.0)
    fleet = {
        "drone": {"explore_half_extent_m": 8, "explore_below_m": 0, "teleop_mps": 0.5}
    }
    config = DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)
    assert (config.explore_half_extent_m, config.explore_below_m) == (8.0, 0.0)
    assert config.teleop_mps == 0.5


@pytest.mark.parametrize(
    "fleet",
    [
        {"drone": {"explore_half_extent_m": 0}},
        {"drone": {"explore_below_m": -1}},
        {"drone": {"explore_below_m": 0, "explore_above_m": 0}},
        {"drone": {"teleop_mps": 0}},
    ],
)
def test_an_empty_explore_region_or_no_teleop_speed_is_refused(fleet):
    with pytest.raises(ValueError):
        DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)


def test_landing_time_is_the_descent_plus_settling():
    config = DroneConfig(descent_mps=0.4)
    assert config.landing_s(1.2) == pytest.approx(1.2 / 0.4 + 2.0)
