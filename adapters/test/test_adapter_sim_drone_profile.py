"""The simulation adapter's per-platform limits for the drone."""

import math


def test_drone_paths_may_climb_and_descend_freely(sim_module):
    limits = sim_module.planning_limits("drone")
    assert limits["max_inclination_rad"] == math.pi / 2.0
    ground = sim_module.planning_limits("scout_mini")
    assert ground["max_inclination_rad"] == math.radians(30.0)
    assert ground["planar_tolerance_m"] == 0.15


def test_the_tilt_guard_is_off_for_the_drone(sim_module):
    # A drone tilts to accelerate; its attitude is not a sign of climbing a wall.
    thresholds = sim_module.sim_tilt_thresholds({})
    assert thresholds["drone"] == {"tilt_limit_deg": 0.0, "tilt_terminal_deg": 0.0}
    assert thresholds["scout_mini"]["tilt_limit_deg"] == 25.0


def test_a_fleet_wide_tilt_limit_leaves_the_drone_guard_off(sim_module):
    fleet = {"tilt_limit_deg": 25, "tilt_terminal_deg": 40}
    thresholds = sim_module.sim_tilt_thresholds(fleet)
    assert thresholds["drone"] == {"tilt_limit_deg": 0.0, "tilt_terminal_deg": 0.0}
    assert thresholds["bunker"] == {"tilt_limit_deg": 25.0, "tilt_terminal_deg": 40.0}
    named = sim_module.sim_tilt_thresholds(
        {"tilt_limit_deg": {"drone": 40}, "tilt_terminal_deg": {"drone": 50}}
    )
    assert named["drone"] == {"tilt_limit_deg": 40.0, "tilt_terminal_deg": 50.0}
