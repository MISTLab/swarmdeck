"""EGO goals kept clear of the walls the drone's lidar has seen (Task 15
fix round 3: a goal 0.7 m from the SubT hangar wall ended in a contact)."""

import math

import numpy as np
import pytest

from adapters.drone_clearance import ObstacleCells, with_clearance


def wall(y, x0=-10.0, x1=10.0, z0=0.0, z1=4.0, step=0.1):
    xs, zs = np.meshgrid(np.arange(x0, x1, step), np.arange(z0, z1, step))
    return np.column_stack([xs.ravel(), np.full(xs.size, y), zs.ravel()])


def floor(z=0.0, span=10.0, step=0.1):
    xs, ys = np.meshgrid(np.arange(-span, span, step), np.arange(-span, span, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def seen(*clouds, sensor=(0.0, 0.0, 1.3)):
    cells = ObstacleCells()
    for cloud in clouds:
        cells.add_points(cloud, sensor)
    return cells


def clearance(cells, point, slab=0.5):
    near = cells.near(*point, radius_m=5.0, slab_m=slab)
    return float(np.min(np.hypot(near[:, 0] - point[0], near[:, 1] - point[1])))


def test_a_goal_near_a_wall_is_pulled_to_the_clearance():
    cells = seen(wall(-5.5), floor())
    (moved,) = with_clearance(((-0.8, -4.8, 1.37),), cells, clearance_m=1.0)
    assert clearance(cells, moved) >= 1.0 - 1e-3
    assert moved[0] == pytest.approx(-0.8, abs=0.05) and moved[2] == 1.37
    # The floor 1.37 m below is not a wall.
    (free,) = with_clearance(((0.0, 0.0, 1.37),), cells, clearance_m=1.0)
    assert free == (0.0, 0.0, 1.37)


def test_a_narrow_passage_keeps_the_goal_between_its_walls():
    cells = seen(wall(-0.8), wall(0.8))
    (moved,) = with_clearance(((2.0, 0.5, 1.3),), cells, clearance_m=1.0)
    assert abs(moved[1]) < 0.15
    assert moved[0] == pytest.approx(2.0, abs=0.1)


def test_a_goal_moves_at_most_max_shift():
    cells = seen(wall(0.0))
    (moved,) = with_clearance(((0.0, 0.05, 1.3),), cells, 1.0, max_shift_m=0.6)
    assert math.hypot(moved[0], moved[1] - 0.05) == pytest.approx(0.6, abs=1e-6)


def test_walls_far_from_the_drone_are_forgotten():
    cells = seen(wall(-5.5))
    cells.add_points(np.zeros((0, 3)), (100.0, 0.0, 1.3))
    assert len(cells.near(0.0, -4.8, 1.3, radius_m=2.0, slab_m=0.5)) == 0


def test_an_empty_map_moves_nothing():
    points = ((1.0, 2.0, 3.0), (4.0, 5.0, 6.0))
    assert with_clearance(points, ObstacleCells(), 1.0) == points
