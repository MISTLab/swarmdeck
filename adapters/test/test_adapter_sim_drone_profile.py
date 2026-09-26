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
