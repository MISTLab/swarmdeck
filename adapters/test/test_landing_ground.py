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


@pytest.mark.parametrize(
    "height, sensor_height, radius",
    [(1.2, 0.045, 1.755), (1.6, 0.3, 1.9)],
)
def test_takeoff_clearance_radius_from_climb_geometry(height, sensor_height, radius):
    from adapters.landing_ground import takeoff_clearance_radius

    assert takeoff_clearance_radius(height, sensor_height) == pytest.approx(radius)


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


# Ray clearing (operator ruling after diag-drone3 §2.2): a stored top can be
# lowered when fresh rays pass through where it was.


def pad_scan(x_far=-5.0):
    """The floor all around the pad, seen from 3 m away at 1.2 m."""
    return floor(x_far, 2.5, -2.5, 2.5, 0.0, step=0.1)


PAD_SENSOR = (3.0, 0.0, 1.2)


def robot_on_pad(top=0.5):
    """A robot's top over half the pad: 0.8 x 0.6 m at `top` above the
    floor, as the Spot parked 0.6 m from the pad centre in run drone-3mps."""
    return floor(0.0, 0.8, -0.3, 0.3, top, step=0.05)


def test_a_robot_that_parks_on_the_pad_and_leaves_frees_the_pad():
    from adapters.landing_ground import RAY_MISSES_TO_LOWER

    ground = GroundPatchMap()
    ground.add_points(pad_scan(), PAD_SENSOR)
    assert landing_check(ground, 0.0, 0.0, 0.354).safe
    ground.add_points(np.vstack([pad_scan(), robot_on_pad()]), PAD_SENSOR)
    assert not landing_check(ground, 0.0, 0.0, 0.354).safe
    # It has left: rays now pass where its top was and reach the floor.
    for _ in range(RAY_MISSES_TO_LOWER - 1):
        ground.add_points(pad_scan(), PAD_SENSOR)
        assert not landing_check(ground, 0.0, 0.0, 0.354).safe
    ground.add_points(pad_scan(), PAD_SENSOR)
    check = landing_check(ground, 0.0, 0.0, 0.354)
    assert check.safe and abs(check.ground_z) < 0.01


def test_a_lowered_top_waits_for_a_fresh_return():
    """Rays show the robot's top has gone, but the floor under it was not
    seen in those scans: unobserved, never assumed."""
    from adapters.landing_ground import RAY_MISSES_TO_LOWER

    ground = GroundPatchMap()
    ground.add_points(np.vstack([pad_scan(), robot_on_pad()]), PAD_SENSOR)
    beyond = floor(-5.0, -1.0, -2.5, 2.5, 0.0, step=0.1)  # nothing near the pad
    for _ in range(RAY_MISSES_TO_LOWER):
        ground.add_points(beyond, PAD_SENSOR)
    assert ground.top(0.3, 0.0) is None
    assert not landing_check(ground, 0.0, 0.0, 0.354).safe


def test_the_floor_itself_is_never_lowered_by_grazing_rays():
    ground = GroundPatchMap()
    ground.add_points(pad_scan(), PAD_SENSOR)
    tops = dict(ground._tops)
    far = floor(-15.0, -5.0, -2.5, 2.5, 0.0, step=0.1)
    for _ in range(10):
        ground.add_points(far, PAD_SENSOR)
    assert all(ground._tops.get(key) == top for key, top in tops.items())


def test_a_robot_still_there_keeps_the_pad_unsafe():
    ground = GroundPatchMap()
    for _ in range(10):
        ground.add_points(np.vstack([pad_scan(), robot_on_pad()]), PAD_SENSOR)
    assert not landing_check(ground, 0.0, 0.0, 0.354).safe


def test_tops_out_of_the_lidars_view_are_kept():
    ground = GroundPatchMap()
    ground.add_points(np.vstack([pad_scan(), robot_on_pad()]), PAD_SENSOR)
    for _ in range(10):
        ground.add_points(floor(4.0, 9.0, -2.5, 2.5, 0.0, step=0.1), PAD_SENSOR)
    assert ground.top(0.3, 0.0) == pytest.approx(0.5)


# Fix round 1, I1: the review's sparse-ring overhang, for the ground map.


def test_a_ray_under_an_unchanged_overhang_never_lowers_its_top():
    ground = GroundPatchMap()
    # Seen from above: an overhang top at 1.395 over the column at 4.05.
    ground.add_points(np.array([(4.05, 0.05, 1.395)]), (0.05, 0.05, 2.2))
    assert ground.top(4.05, 0.05) == pytest.approx(1.395)
    # Lower: a ring 0.185 m under it, and a fresh floor return in its column.
    for _ in range(10):
        ground.add_points(
            np.array([(8.05, 0.05, 1.21), (4.05, 0.05, 0.0)]), (0.05, 0.05, 1.21)
        )
    assert ground.top(4.05, 0.05) == pytest.approx(1.395)


def test_returns_beyond_the_retention_radius_are_never_kept():
    """Review r1 M4: with the sensor in the same cell, the second scan's
    distant return skipped the pruning and stayed."""
    ground = GroundPatchMap(radius_m=1.0)
    far = np.array([(5.0, 0.0, 0.0), (0.4, 0.0, 0.0)])
    for _ in range(2):
        ground.add_points(far, (0.0, 0.0, 1.2))
        assert ground.top(5.0, 0.0) is None
        assert ground.top(0.4, 0.0) == pytest.approx(0.0)


def test_an_airborne_column_check_counts_returns_just_over_the_body():
    """Review r0 #2: the take-off check ignores 0.3 m over the ground it is
    given; airborne, the swept column starts at the body's top (above_z)."""
    import numpy as np

    from adapters.landing_ground import space_above_clear

    ceiling = np.array([[0.2, 0.0, 1.46]])
    # Underside 1.175 m: a ceiling 0.285 m over it is excluded as ground...
    assert space_above_clear(ceiling, 0.0, 0.0, 1.175, 0.75, radius_m=1.0)
    # ...but not above the body's top at 1.425 m.
    assert not space_above_clear(
        ceiling, 0.0, 0.0, 1.175, 0.75, radius_m=1.0, above_z=1.425
    )
    # Returns at or below the body's top (beside the drone) are not overhead.
    beside = np.array([[0.2, 0.0, 1.425], [0.2, 0.0, 1.2]])
    assert space_above_clear(beside, 0.0, 0.0, 1.175, 0.75, radius_m=1.0, above_z=1.425)
