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
    assert battery.return_slack_s == 25.0


def test_the_return_slack_is_read_from_the_session_and_never_negative():
    fleet = {"drone": {"battery": {"return_slack_s": 40}}}
    config = DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)
    assert config.battery.return_slack_s == 40.0
    with pytest.raises(ValueError, match="return_slack_s"):
        BatteryConfig(return_slack_s=-1.0)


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


def test_landing_time_is_the_descent_as_flown_plus_settling():
    """diag-drone3 §3: the drone followed the 0.4 m/s descent setpoint at
    0.28 m/s (1.26 to 0.115 m in 4.1 s), and touchdown took 3.1 s to
    confirm; the model had 0.4 m/s and 2 s."""
    config = DroneConfig(descent_mps=0.4)
    assert config.landing_s(1.2) == pytest.approx(1.2 / 0.28 + 3.0)


def test_the_return_overhead_covers_run_drone_3mps_landing():
    """diag-drone3 §3: 12.6 s from the return's trigger to touchdown, for
    2.05 s of route (4.73 m x 1.3 at 3 m/s) budgeted with 7.0 s in all;
    the landing used 3.5 s of the reserve. The terms: the return's start
    (claim, MGG plan, EGO), braking from cruise and settling over the site
    before descending, the move to a site up to home_tolerance_m off the
    pad, the descent as flown and the touchdown settle."""
    config = DroneConfig()
    overhead = config.return_overhead_s(1.18)
    assert overhead == pytest.approx(1.0 + 2.0 + 1.0 / 0.8 + 1.18 / 0.28 + 3.0)
    assert 4.73 * 1.3 / 3.0 + overhead >= 12.6


@pytest.mark.parametrize(
    "battery",
    [
        {"critical_s": 120.0},
        {"critical_s": 300.0},
        {"reserve_s": 60.0},
        {"reserve_s": 0.0, "critical_s": 0.0},
    ],
)
def test_the_critical_level_must_lie_below_the_reserve(battery):
    """Otherwise the drone would land in place with charge enough to get home."""
    with pytest.raises(ValueError, match="critical_s"):
        BatteryConfig(**battery)
    with pytest.raises(ValueError, match="critical_s"):
        DroneConfig.from_session({"drone": {"battery": battery}}, FLIGHT, 0.354, 0.125)


@pytest.mark.parametrize(
    "fleet",
    [
        {"drone": {"takeoff_height_m": "high"}},
        {"drone": {"climb_mps": "fast"}},
        {"drone": {"battery": {"recharge_s": "5 min"}}},
        {"drone": {"takeoff_height_m": True}},
        {"drone": {"teleop_mps": False}},
        {"drone": {"battery": {"reserve_s": True}}},
        {"drone": {"takeoff_height_m": float("nan")}},
        {"drone": {"explore_below_m": float("inf")}},
        {"drone": {"battery": {"flight_time_s": float("inf")}}},
        {"drone": {"battery": {"critical_s": float("nan")}}},
        {"drone": {"battery": {"auto_relaunch": "yes"}}},
        {"drone": {"battery": {"auto_relaunch": 1}}},
        {"drone": {"height_band_m": [0.8, 1.5, 2.5]}},
        {"drone": {"height_band_m": [0.8]}},
        {"drone": {"height_band_m": 2.5}},
        {"drone": {"height_band_m": [2.5, 0.8]}},
        {"drone": {"height_band_m": [1.2, 1.2]}},
        {"drone": {"height_band_m": [0.0, 2.5]}},
        {"drone": {"height_band_m": ["low", 2.5]}},
        {"drone": {"climb_mps": 0}},
        {"drone": {"climb_mps": -0.5}},
        {"drone": {"descent_mps": 0}},
        {"drone": {"descent_mps": -0.4}},
        {"drone": {"battery": {"recharge_s": -1}}},
        {"drone": {"battery": {"route_factor": 0.9}}},
        {"drone": {"battery": {"straight_factor": 0.5}}},
    ],
)
def test_invalid_session_values_are_refused(fleet):
    with pytest.raises(ValueError):
        DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)


@pytest.mark.parametrize("band", [(1.0, 1.5), (0.9, 1.4)])
def test_height_band_leaves_room_for_scouting_margins(band):
    with pytest.raises(ValueError, match="insufficient band margin"):
        DroneConfig.from_session(
            {"drone": {"height_band_m": [band[0], band[1] - 0.1]}},
            FLIGHT,
            0.354,
            0.125,
        )
    config = DroneConfig.from_session(
        {"drone": {"height_band_m": band}}, FLIGHT, 0.354, 0.125
    )
    assert config.height_band_m == band


@pytest.mark.parametrize("takeoff", [0.8, 0.9])
def test_take_off_climbs_past_the_band_margin(takeoff):
    """ego-ceiling r2 Minor 2: a take-off at the band's lower edge could start
    the first scouting route out of EGO's band (OCCUPIED_START) and retreat
    down its climb. It must clear the scouting margin."""
    with pytest.raises(ValueError, match="takeoff_height_m"):
        DroneConfig.from_session(
            {"drone": {"takeoff_height_m": takeoff}}, FLIGHT, 0.354, 0.125
        )
    config = DroneConfig.from_session(
        {"drone": {"takeoff_height_m": 0.95}}, FLIGHT, 0.354, 0.125
    )
    assert config.takeoff_height_m == 0.95


def test_ego_commands_default_to_ordered_and_can_be_legacy():
    """How the adapter talks to EGO (adapters/ego_link.py): the EGO pin
    carries lane ego-exec's ordered commands; legacy on request."""
    assert DroneConfig().ego_commands == "ordered"
    assert DroneConfig.from_session({}, FLIGHT, 0.354, 0.125).ego_commands == (
        "ordered"
    )
    fleet = {"drone": {"ego_commands": "legacy"}}
    assert DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125).ego_commands == (
        "legacy"
    )
    for wrong in ("fast", 1, None):
        with pytest.raises(ValueError, match="ego_commands"):
            DroneConfig.from_session(
                {"drone": {"ego_commands": wrong}}, FLIGHT, 0.354, 0.125
            )


def test_the_planner_defaults_to_ego_and_can_be_mgg():
    assert DroneConfig.from_session({}, FLIGHT, 0.354, 0.125).planner == "ego"
    fleet = {"drone": {"planner": "mgg"}}
    assert DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125).planner == "mgg"
    for wrong in ("omni", 1):
        with pytest.raises(ValueError, match="planner"):
            DroneConfig.from_session(
                {"drone": {"planner": wrong}}, FLIGHT, 0.354, 0.125
            )


def test_a_take_off_height_too_low_for_a_home_landing_is_refused():
    """Review r2 I2, r3 I2: a return arrives home at take-off height, or up
    to EGO's arrival tolerance under it (EgoRoute holds where it arrived),
    and a home site it has to fly to needs its ground LANDING_SITE_BELOW_M
    under the drone's underside. So the take-off height is at least their
    sum, plus 0.1 m: 0.9 m."""
    from adapters.drone_config import (
        EGO_ARRIVAL_M,
        LANDING_SITE_BELOW_M,
        MIN_TAKEOFF_HEIGHT_M,
    )

    assert MIN_TAKEOFF_HEIGHT_M == pytest.approx(
        LANDING_SITE_BELOW_M + EGO_ARRIVAL_M + 0.1
    )
    assert MIN_TAKEOFF_HEIGHT_M == pytest.approx(0.9)
    for low in (0.25, 0.3, 0.85):
        with pytest.raises(ValueError, match="takeoff_height_m"):
            DroneConfig(height_band_m=(0.1, 2.5), takeoff_height_m=low)
    DroneConfig(height_band_m=(0.1, 2.5), takeoff_height_m=MIN_TAKEOFF_HEIGHT_M)


def test_ego_routes_arrive_within_the_configured_tolerance():
    from adapters.drone_config import EGO_ARRIVAL_M
    from adapters.ego_route import EgoRoute

    assert EgoRoute(((1.0, 0.0, 1.0),), "odom", 0.0).arrival_m == EGO_ARRIVAL_M


def test_the_subt_drone_scenario_takes_off_high_enough():
    import yaml
    from pathlib import Path

    config = yaml.safe_load(
        (Path(__file__).parents[2] / "configs/5robot_subt_drone.yaml").read_text()
    )
    drone = DroneConfig.from_session(config["fleet"], FLIGHT, 0.354, 0.125)
    assert drone.takeoff_height_m == 1.2


def test_pad_switch_is_boolean_and_takeoff_config_still_parses():
    for value in (True, False):
        cfg = DroneConfig.from_session(
            {"drone": {"pad_exclusion_enabled": value}}, FLIGHT, 0.354, 0.125
        )
        assert cfg.pad_exclusion_enabled is value
    with pytest.raises(ValueError, match="pad_exclusion_enabled"):
        DroneConfig.from_session(
            {"drone": {"pad_exclusion_enabled": "false"}}, FLIGHT, 0.354, 0.125
        )


def test_the_ego_down_landing_grace_defaults_to_20_s_and_can_be_set():
    """Lane ego-health: EGO-Planner down this long, the drone lands."""
    assert DroneConfig().ego_down_land_s == 20.0
    fleet = {"drone": {"ego_down_land_s": 35}}
    assert DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125).ego_down_land_s == 35.0


@pytest.mark.parametrize("value", [0, -5, "soon", float("nan")])
def test_a_meaningless_ego_down_landing_grace_is_refused(value):
    with pytest.raises(ValueError, match="ego_down_land_s"):
        DroneConfig.from_session(
            {"drone": {"ego_down_land_s": value}}, FLIGHT, 0.354, 0.125
        )


def test_no_plan_deadlines_are_configurable_and_positive_finite():
    config = DroneConfig.from_session(
        {"drone": {"no_plan_return_s": 75, "no_plan_land_s": 40}}, FLIGHT, 0.354, 0.125
    )
    assert (config.no_plan_return_s, config.no_plan_land_s) == (75, 40)
    for name in ("no_plan_return_s", "no_plan_land_s"):
        for value in (0, -1, float("inf"), float("nan")):
            with pytest.raises(ValueError, match=name):
                DroneConfig(**{name: value})


def test_blocked_retry_policy_is_configurable():
    config = DroneConfig.from_session(
        {"drone": {"blocked_hold_s": 10, "blocked_retries": 1000}}, FLIGHT, 0.354, 0.125
    )
    assert (config.blocked_hold_s, config.blocked_retries) == (10, 1000)
    assert (DroneConfig().blocked_hold_s, DroneConfig().blocked_retries) == (45.0, 3)
    for bad in (
        {"blocked_hold_s": 0},
        {"blocked_retries": -1},
        {"blocked_retries": 1.5},
    ):
        with pytest.raises(ValueError, match="blocked"):
            DroneConfig(**bad)
