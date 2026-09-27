"""EGO goals kept clear of the walls the drone's lidar has seen (Task 15
fix round 3: a goal 0.7 m from the SubT hangar wall ended in a contact;
fix round 4: a bounded, deterministic search instead of a force iteration)."""

import math
import time

import numpy as np
import pytest

from adapters.drone_clearance import ObstacleCells, place_clear, with_clearance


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
    if not len(near):
        return math.inf
    return float(np.min(np.hypot(near[:, 0] - point[0], near[:, 1] - point[1])))


def test_a_goal_near_a_wall_moves_to_the_nearest_clear_position():
    cells = seen(wall(-5.5), floor())
    placed = place_clear((-0.8, -4.8, 1.37), cells)
    assert placed.resolved and placed.moved
    assert placed.clearance_m >= 1.0
    assert clearance(cells, placed.point) >= 1.0
    # The nearest one: straight away from the wall, on the 0.1 m grid.
    assert placed.point == pytest.approx((-0.8, -4.5, 1.37))
    # The floor 1.37 m below is not a wall.
    free = place_clear((0.0, 0.0, 1.37), cells)
    assert free.point == (0.0, 0.0, 1.37) and free.resolved and not free.moved


def test_opposing_cells_resolve_at_a_clear_place_or_the_best_one():
    """Review r3's reproduction: the force iteration settled in a two-cycle
    at +/-0.167 with 0.333 m of clearance, worse than the goal's 0.4 m."""
    cells = seen(np.array([[0.1, -0.5, 1.3], [0.1, 0.5, 1.3]]))
    placed = place_clear((0.1, 0.1, 1.3), cells)
    # Two cells only: sideways, between them, is 1 m clear of both.
    assert placed.resolved and placed.clearance_m >= 1.0
    assert placed.point[1] == pytest.approx(0.0, abs=1e-9)
    assert math.dist(placed.point, (0.1, 0.1, 1.3)) <= 1.0
    # Two walls 1 m apart: nowhere is 1 m clear; the best is the midpoint.
    walls = seen(wall(-0.5), wall(0.5))
    best = place_clear((2.0, 0.1, 1.3), walls)
    assert not best.resolved and best.moved
    assert best.point == pytest.approx((2.0, 0.0, 1.3), abs=1e-9)
    assert best.clearance_m == pytest.approx(0.5, abs=0.02)  # cell centres


def test_a_goal_on_a_cell_is_moved_off_it():
    cells = seen(np.array([[0.1, 0.1, 1.3]]))
    placed = place_clear((0.1, 0.1, 1.3), cells)
    assert placed.resolved and placed.clearance_m >= 1.0
    assert math.dist(placed.point, (0.1, 0.1, 1.3)) == pytest.approx(1.0)


def test_when_nothing_is_clear_the_goal_keeps_its_place_unless_better_exists():
    # Walls 1.4 m apart: nothing within 1 m of shift is 1 m from both.
    cells = seen(wall(-0.7), wall(0.7))
    centred = place_clear((2.0, 0.0, 1.3), cells)
    assert not centred.resolved and not centred.moved
    assert centred.point == (2.0, 0.0, 1.3)
    off = place_clear((2.0, 0.4, 1.3), cells)
    assert not off.resolved and off.moved
    assert off.point[1] == pytest.approx(0.0, abs=1e-9)
    assert off.clearance_m == pytest.approx(0.7, abs=0.02)


def test_a_goal_moves_at_most_max_shift():
    cells = seen(wall(0.0))
    placed = place_clear((0.0, 0.05, 1.3), cells, max_shift_m=0.6)
    assert not placed.resolved
    assert math.dist(placed.point, (0.0, 0.05, 1.3)) <= 0.6 + 1e-9


def test_vertical_steps_stay_within_the_given_heights():
    # A shelf at z 1.3 near the goal; clear space 0.5 m higher.
    shelf = floor(1.3, span=2.0)
    cells = seen(shelf)
    placed = place_clear((0.0, 0.0, 1.3), cells, z_limits=lambda x, y: (0.9, 2.1))
    assert placed.resolved and placed.point[2] == pytest.approx(2.05)
    capped = place_clear((0.0, 0.0, 1.3), cells, z_limits=lambda x, y: (0.9, 1.5))
    assert not capped.resolved and 0.9 <= capped.point[2] <= 1.5


def test_the_search_is_bounded():
    """A dense cluttered volume: the search stays cheap."""
    rng = np.random.default_rng(1)
    cells = seen(rng.uniform((-3, -3, 0), (3, 3, 3), (60000, 3)))
    start = time.perf_counter()
    placements = with_clearance(
        tuple((x * 0.5, 0.0, 1.3) for x in range(10)),
        cells,
        z_limits=lambda x, y: (0.9, 2.6),
    )
    elapsed = time.perf_counter() - start
    assert len(placements) == 10
    assert elapsed < 1.0


def test_walls_far_from_the_drone_are_forgotten():
    cells = seen(wall(-5.5))
    cells.add_points(np.zeros((0, 3)), (100.0, 0.0, 1.3))
    assert len(cells.near(0.0, -4.8, 1.3, radius_m=2.0, slab_m=0.5)) == 0
    tall = seen(wall(-5.5, z0=0.0, z1=4.0))
    tall.add_points(np.zeros((0, 3)), (0.0, 0.0, 30.0))  # 30 m up a shaft
    assert len(tall.near(0.0, -4.8, 1.3, radius_m=2.0, slab_m=0.5)) == 0


def test_an_empty_map_moves_nothing():
    points = ((1.0, 2.0, 3.0), (4.0, 5.0, 6.0))
    placements = with_clearance(points, ObstacleCells())
    assert tuple(p.point for p in placements) == points
    assert all(p.resolved and not p.moved for p in placements)


def test_fixed_waypoints_are_reported_but_never_moved():
    cells = seen(wall(-5.5))
    placements = with_clearance(((0.0, -3.0, 1.3), (0.0, -4.8, 1.3)), cells, fixed={1})
    assert placements[1].point == (0.0, -4.8, 1.3) and not placements[1].moved
    assert not placements[1].resolved
    assert placements[0].resolved


def test_a_goal_is_never_moved_through_a_wall():
    # Walls (cell centres) at y -0.9 and 0.1; beyond the second one there is
    # more room, but only through it.
    cells = seen(wall(-0.9), wall(0.0))
    placed = place_clear((2.0, -0.3, 1.3), cells)
    assert not placed.resolved
    assert -0.9 < placed.point[1] < 0.1
    assert placed.point[1] == pytest.approx(-0.4, abs=1e-9)
