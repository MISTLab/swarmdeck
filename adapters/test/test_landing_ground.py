"""Is the ground under the drone observed and flat enough to land on?"""

import math

import numpy as np
import pytest

from adapters.landing_ground import (
    GroundPatchMap,
    landing_check,
    nearest_safe_site,
    space_above_clear,
)


def floor(x0, x1, y0, y1, z, step=0.05):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def test_observed_flat_ground_is_safe():
    ground = GroundPatchMap()
    ground.add_points(floor(-2, 2, -2, 2, 0.0), sensor=(0.0, 0.0, 1.5))
    check = landing_check(ground, 0.0, 0.0, 0.354)
    assert check.safe and abs(check.ground_z - 0.0) < 0.01


def test_unobserved_ground_is_refused():
    ground = GroundPatchMap()
    ground.add_points(floor(1.0, 3.0, -2, 2, 0.0), sensor=(0.0, 0.0, 1.5))
    check = landing_check(ground, 0.0, 0.0, 0.354)
    assert not check.safe and "not observed" in check.reason


def test_a_step_under_the_footprint_is_not_flat():
    ground = GroundPatchMap()
    points = np.vstack([floor(-2, 0.0, -2, 2, 0.0), floor(0.0, 2, -2, 2, 0.3)])
    ground.add_points(points, sensor=(0.0, 0.0, 1.5))
    check = landing_check(ground, 0.0, 0.0, 0.354)
    assert not check.safe and "not flat" in check.reason


def test_the_nearest_safe_spot_is_found_within_a_few_metres():
    ground = GroundPatchMap()
    points = np.vstack([floor(-3, 0.5, -3, 3, 0.0), floor(0.5, 3, -3, 3, 0.4)])
    ground.add_points(points, sensor=(0.6, 0.0, 1.5))
    site = nearest_safe_site(ground, 0.6, 0.0, 0.354)
    # The first ring (0.4 m) already clears the step on one side or the other.
    assert site.safe
    assert math.hypot(site.x - 0.6, site.y) == pytest.approx(0.4)
    none = nearest_safe_site(GroundPatchMap(), 0.0, 0.0, 0.354)
    assert not none.safe and "within 3" in none.reason


def test_points_above_the_sensor_band_are_not_ground():
    ground = GroundPatchMap()
    ground.add_points(floor(-2, 2, -2, 2, 1.4), sensor=(0.0, 0.0, 1.5))
    assert ground.top(0.0, 0.0) is None


def test_far_cells_are_forgotten():
    ground = GroundPatchMap(radius_m=5.0)
    ground.add_points(floor(-1, 1, -1, 1, 0.0), sensor=(0.0, 0.0, 1.5))
    ground.add_points(floor(19, 21, -1, 1, 0.0), sensor=(20.0, 0.0, 1.5))
    assert ground.top(0.0, 0.0) is None and ground.top(20.0, 0.0) is not None


def test_space_above_is_clear_without_a_low_ceiling():
    walls = floor(-3, 3, 2.9, 3.0, 0.5)
    assert space_above_clear(walls, 0.0, 0.0, 0.0, 1.2)
    ceiling = floor(-2, 2, -2, 2, 1.0)
    assert not space_above_clear(ceiling, 0.0, 0.0, 0.0, 1.2)


def test_a_lower_return_does_not_erase_a_remembered_obstacle():
    """Task 13 review I2: a later scan seeing lower ground in a cell is not
    evidence that what stood there has gone."""
    centres = (-0.3, -0.1, 0.1, 0.3)
    grid = np.array(
        [(x, y, 0.3 if (x, y) == (0.1, 0.1) else 0.0) for x in centres for y in centres]
    )
    ground = GroundPatchMap()
    ground.add_points(grid, sensor=(0.0, 0.0, 1.5))
    assert "not flat" in landing_check(ground, 0.0, 0.0, 0.354).reason
    ground.add_points(np.array([(0.11, 0.11, 0.0)]), sensor=(0.0, 0.0, 1.5))
    assert ground.top(0.1, 0.1) == pytest.approx(0.3)
    check = landing_check(ground, 0.0, 0.0, 0.354)
    assert not check.safe and "not flat" in check.reason


def test_a_higher_return_raises_the_remembered_top():
    ground = GroundPatchMap()
    ground.add_points(np.array([(0.1, 0.1, 0.0)]), sensor=(0.0, 0.0, 1.5))
    ground.add_points(np.array([(0.1, 0.1, 0.2)]), sensor=(0.0, 0.0, 1.5))
    assert ground.top(0.1, 0.1) == pytest.approx(0.2)


def test_the_nearest_observed_top_is_found_within_a_radius():
    import numpy as np

    from adapters.landing_ground import GroundPatchMap

    ground = GroundPatchMap()
    ground.add_points(np.array([[1.05, 0.05, -4.0], [3.05, 0.05, -2.0]]), (0, 0, 1.0))
    assert ground.nearest_top(0.0, 0.0, 2.0) == -4.0
    assert ground.nearest_top(2.5, 0.0, 2.0) == -2.0
    assert ground.nearest_top(10.0, 0.0, 2.0) is None
