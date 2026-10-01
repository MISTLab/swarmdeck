"""EGO goals kept clear of the walls the drone's lidar has seen: a backstop
that never moves a goal off the planned route (Task 15 fix round 5)."""

import math
import time

import numpy as np
import pytest

from adapters.drone_clearance import ObstacleCells, clear_route, clearance_at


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


@pytest.mark.parametrize("height,dz", [(1.7, 0.4), (0.9, -0.4)])
def test_clearance_details_use_same_nearest_xy_cell_and_signed_height(height, dz):
    from adapters.drone_clearance import clearance_details_at

    point = (0.1, 0.1, 1.3)
    # A closer XY return outside the slab must not replace the measured cell.
    cells = seen([(0.11, 0.11, 2.11), (0.31, 0.11, height + 0.01)])
    xy, observed_dz = clearance_details_at(point, cells)
    assert xy == pytest.approx(clearance_at(point, cells))
    assert xy == pytest.approx(0.2)
    assert observed_dz == pytest.approx(dz)
    assert clearance_details_at((10.0, 10.0, 1.3), cells) == (math.inf, None)


def test_a_final_goal_near_a_wall_is_pulled_back_along_the_route():
    """The Step 9 case: MGG's route ended 0.7 m from the hangar wall."""
    cells = seen(wall(-5.5), floor())
    route = [(1.0, 2.0, 1.3), (-0.8, -3.0, 1.37), (-0.8, -4.8, 1.37)]
    result = clear_route(route[1:], cells, route=route)
    assert result.final.resolved and result.final.moved
    assert result.final.clearance_m >= 1.0
    x, y, z = result.final.point
    # On the route's last leg (x -0.8), 0.1 m steps back from its end.
    assert x == pytest.approx(-0.8) and z == pytest.approx(1.37)
    assert y == pytest.approx(-4.5, abs=1e-9)  # wall cell centres at -5.5
    assert clearance_at(result.final.point, cells) >= 1.0
    assert result.waypoints == ((-0.8, -3.0, 1.37), result.final.point)


def test_a_clear_route_is_left_alone():
    cells = seen(wall(-5.5), floor())
    route = [(0.0, 0.0, 1.3), (2.0, 0.0, 1.3), (4.0, 0.0, 1.3)]
    result = clear_route(route[1:], cells, route=route)
    assert result.waypoints == tuple(route[1:])
    assert result.final.resolved and not result.final.moved
    assert (result.dropped, result.cut) == (0, 0)


def test_the_reviewers_near_wall_corridor_is_never_crossed():
    """Review r4 R1: walls (cell centres) at y -0.5 and 0.1, the goal 0.12 m
    from the nearer one. Beyond that wall there is more room, but the goal
    only ever moves back along the route, inside the corridor."""
    cells = seen(wall(-0.5), wall(0.1))
    route = [(-3.0, -0.2, 1.3), (0.1, -0.2, 1.3), (0.1, -0.02, 1.3)]
    result = clear_route(route[1:], cells, route=route)
    for x, y, _z in result.waypoints:
        assert -0.5 < y < 0.1
    # Nowhere in a 0.6 m corridor is 1 m clear: unresolved, not moved.
    assert not result.final.resolved and not result.final.moved
    assert result.final.point == (0.1, -0.02, 1.3)


def test_an_intermediate_goal_near_a_wall_is_dropped():
    cells = seen(wall(-5.5))
    route = [(0.0, 0.0, 1.3), (2.0, -4.8, 1.3), (4.0, 0.0, 1.3)]
    result = clear_route(route[1:], cells, route=route)
    assert result.waypoints == ((4.0, 0.0, 1.3),)
    assert result.dropped == 1 and result.final.resolved


def test_goals_beyond_a_pulled_back_end_are_cut():
    cells = seen(wall(-5.5))
    route = [(0.0, 0.0, 1.3), (0.0, -3.0, 1.3), (0.0, -4.0, 1.3), (0.0, -4.9, 1.3)]
    result = clear_route(route[1:], cells, route=route)
    # The end comes back to y -4.5, the first point 1 m clear stepping back
    # from the end; the goal at y -4.0 comes before it and stays.
    assert result.final.point == pytest.approx((0.0, -4.5, 1.3))
    assert result.waypoints[:-1] == ((0.0, -3.0, 1.3), (0.0, -4.0, 1.3))
    tight = seen(wall(-4.6))
    result = clear_route(route[1:], tight, route=route)
    # Now the first clear point is y -3.5: the goal at -4.0 lies beyond it
    # (and is too close as well): cut, not flown.
    assert result.final.point == pytest.approx((0.0, -3.5, 1.3))
    assert result.waypoints == ((0.0, -3.0, 1.3), result.final.point)
    assert result.cut == 1


def test_with_no_clear_point_on_the_route_the_goal_stays_unresolved():
    cells = seen(wall(-0.6), wall(0.6))  # a 1.2 m corridor along x
    route = [(0.0, 0.0, 1.3), (3.0, 0.0, 1.3), (6.0, 0.0, 1.3)]
    result = clear_route(route[1:], cells, route=route)
    assert not result.final.resolved and not result.final.moved
    assert result.final.point == (6.0, 0.0, 1.3)
    assert result.final.clearance_m == pytest.approx(0.51, abs=0.01)  # cell centres
    # The intermediate goal is just as close: dropped, EGO plans to the end.
    assert result.waypoints == ((6.0, 0.0, 1.3),) and result.dropped == 1


def test_resolved_means_exactly_a_clearance_of_the_metre_asked_for():
    cells = seen(wall(-5.5))
    for y in np.arange(-5.0, -3.0, 0.05):
        route = [(0.0, 0.0, 1.3), (0.0, float(y), 1.3)]
        result = clear_route(route[1:], cells, route=route)
        assert result.final.resolved == (result.final.clearance_m >= 1.0 - 1e-9)
        assert result.final.resolved  # the route starts 5.4 m from the wall
        assert clearance_at(result.final.point, cells) >= 1.0 - 1e-9


def test_an_operator_endpoint_is_measured_never_moved():
    cells = seen(wall(-5.5))
    route = [(0.0, 0.0, 1.3), (0.0, -3.0, 1.3), (0.0, -4.8, 1.3)]
    result = clear_route(route[1:], cells, route=route, keep_endpoint=True)
    assert result.final.point == (0.0, -4.8, 1.3)
    assert not result.final.moved and not result.final.resolved
    assert result.final.clearance_m == pytest.approx(0.71, abs=0.01)  # cell centres


def test_without_a_route_the_goals_are_the_route():
    cells = seen(wall(-5.5))
    result = clear_route([(0.0, -3.0, 1.3), (0.0, -4.9, 1.3)], cells)
    assert result.final.point == pytest.approx((0.0, -4.5, 1.3))


def test_floors_and_ceilings_do_not_count_as_walls():
    cells = seen(floor(0.0), floor(2.6))
    route = [(0.0, 0.0, 1.3), (3.0, 0.0, 1.3)]
    result = clear_route(route[1:], cells, route=route)
    assert result.final.resolved and not result.final.moved


def test_the_cost_is_bounded():
    """A long route through dense clutter: cells are gathered once around
    the route; points are checked in chunks."""
    rng = np.random.default_rng(1)
    cells = seen(rng.uniform((-10, -10, 0), (10, 10, 3), (60000, 3)))
    route = [(x * 0.2 - 9.0, 0.0, 1.3) for x in range(91)]
    goals = route[20::20]
    start = time.perf_counter()
    result = clear_route(goals, cells, route=route)
    elapsed = time.perf_counter() - start
    assert len(result.waypoints) >= 1
    assert elapsed < 0.5


def test_walls_far_from_the_drone_are_forgotten():
    cells = seen(wall(-5.5))
    cells.add_points(np.zeros((0, 3)), (100.0, 0.0, 1.3))
    assert len(cells.near(0.0, -4.8, 1.3, radius_m=2.0, slab_m=0.5)) == 0
    tall = seen(wall(-5.5, z0=0.0, z1=4.0))
    tall.add_points(np.zeros((0, 3)), (0.0, 0.0, 30.0))  # 30 m up a shaft
    assert len(tall.near(0.0, -4.8, 1.3, radius_m=2.0, slab_m=0.5)) == 0


def test_an_empty_map_moves_nothing():
    route = [(0.0, 0.0, 1.3), (4.0, 5.0, 6.0)]
    result = clear_route(route[1:], ObstacleCells(), route=route)
    assert result.waypoints == ((4.0, 5.0, 6.0),)
    assert result.final.resolved and math.isinf(result.final.clearance_m)


def lift_to(z):
    return lambda point: (point[0], point[1], z)


def test_a_pulled_back_point_is_clamped_then_measured():
    cells = seen(wall(-5.5))
    route = [(0.0, 0.0, 1.3), (0.0, -3.0, 1.3), (0.0, -4.9, 1.3)]
    result = clear_route(route[1:], cells, route=route, clamp=lift_to(1.6))
    assert result.final.resolved and result.final.moved
    assert result.final.point == pytest.approx((0.0, -4.5, 1.6))


def test_a_clamp_of_more_than_half_a_metre_leaves_the_goal_unresolved():
    cells = seen(wall(-5.5))
    route = [(0.0, 0.0, 1.3), (0.0, -3.0, 1.3), (0.0, -4.9, 1.3)]
    result = clear_route(route[1:], cells, route=route, clamp=lift_to(1.9))
    assert not result.final.resolved and not result.final.moved
    assert result.final.point == (0.0, -4.9, 1.3)
    assert result.cut == 0 and result.waypoints[:-1] == ((0.0, -3.0, 1.3),)


def test_a_clamped_point_near_a_wall_leaves_the_goal_unresolved():
    # A wall that ends at z 1.0: clear on the route at 1.3 m, not clamped
    # down to 0.9 m.
    cells = seen(wall(-5.5, z0=0.0, z1=1.0))
    route = [(0.0, 0.0, 1.9), (0.0, -3.0, 1.9), (0.0, -4.9, 1.3)]
    result = clear_route(route[1:], cells, route=route, clamp=lift_to(0.9))
    assert not result.final.resolved and not result.final.moved


def test_a_clamp_onto_a_cell_is_measured_against_every_cell():
    """Review r6 R6-1: the cell at z 1.9 above the pulled-back point was
    outside the cells gathered for the route (z 1.3 +/- 0.5); the clamp to
    z 1.6 put the point 0.3 m under it, and it was reported 1 m clear."""
    cells = seen(np.array([[0.1, -5.5, 1.3], [0.1, -4.5, 1.9]]))
    route = [(0.1, 0.0, 1.3), (0.1, -3.0, 1.3), (0.1, -4.9, 1.3)]
    result = clear_route(route[1:], cells, route=route, clamp=lift_to(1.6))
    assert clearance_at((0.1, -4.5, 1.6), cells) == pytest.approx(0.0)
    assert not result.final.resolved
    assert result.final.point == (0.1, -4.9, 1.3)
    assert result.final.clearance_m == pytest.approx(
        clearance_at(result.final.point, cells)
    )


@pytest.mark.parametrize("lift", [None, 1.4, 1.6, 1.9])
@pytest.mark.parametrize("end_y", [-4.9, -4.6, -3.0])
def test_the_reported_clearance_is_the_full_cell_sets(lift, end_y):
    cells = seen(wall(-5.5), np.array([[0.1, -4.5, 1.9], [0.3, -4.1, 1.0]]))
    route = [(0.1, 0.0, 1.3), (0.1, -2.0, 1.3), (0.1, end_y, 1.3)]
    clamp = None if lift is None else lift_to(lift)
    result = clear_route(route[1:], cells, route=route, clamp=clamp)
    measured = clearance_at(result.final.point, cells)
    assert result.final.clearance_m == pytest.approx(measured)
    assert result.final.resolved == (measured >= 1.0 - 1e-9)


# The far side of a seen wall (diag-drone3 §1.1): MGG's route 2 ended 1.5 m
# beyond the hangar's side wall. Its goal was more than a metre from the
# wall, so the clearance above let it through.


def test_a_route_into_a_seen_wall_is_found_where_it_meets_it():
    from adapters.drone_clearance import first_wall_crossing

    cells = seen(wall(-2.5))
    route = [(4.76, 0.0, 1.3), (3.96, -4.0, 1.55)]
    crossing = first_wall_crossing(route, cells)
    length = math.dist(*route)
    # It meets the wall's cells (0.2 m) a little before the wall's plane.
    assert length * (2.5 - 0.2) / 4.0 <= crossing <= length * 2.5 / 4.0


def test_routes_beside_or_around_walls_cross_nothing():
    from adapters.drone_clearance import first_wall_crossing

    cells = seen(wall(-2.5), wall(2.5, x0=0.0, x1=4.0))
    assert first_wall_crossing([(0.0, -2.0, 1.3), (8.0, -2.0, 1.3)], cells) is None
    # Around the end of the second wall, not through it.
    around = [(2.0, 0.0, 1.3), (4.5, 1.5, 1.3), (4.5, 3.5, 1.3), (2.0, 4.0, 1.3)]
    assert first_wall_crossing(around, cells) is None
    # Floors and ceilings are not walls.
    assert (
        first_wall_crossing([(0.0, 0.0, 1.3), (8.0, 0.0, 1.3)], seen(floor())) is None
    )


def test_a_route_is_cut_a_clearance_before_the_wall():
    from adapters.drone_clearance import cut_route

    goals = ((4.0, 0.0, 1.3), (8.0, 0.0, 1.3), (12.0, 0.0, 1.3))
    route = [(0.0, 0.0, 1.3), (12.0, 0.0, 1.3)]
    kept, path = cut_route(goals, route, 9.0)
    assert kept == ((4.0, 0.0, 1.3), (8.0, 0.0, 1.3), (9.0, 0.0, 1.3))
    assert path == ((0.0, 0.0, 1.3), (9.0, 0.0, 1.3))
    kept, path = cut_route(goals, route, 3.0)
    assert kept == ((3.0, 0.0, 1.3),)


def test_a_ledge_under_or_a_ceiling_over_the_route_is_no_wall():
    from adapters.drone_clearance import first_wall_crossing

    ledge = floor(z=2.0)
    route = [(0.0, 0.0, 1.3), (5.0, 0.0, 2.2)]
    assert first_wall_crossing(route, seen(ledge)) is None
    ceiling = floor(z=1.6)
    assert (
        first_wall_crossing([(0.0, 0.0, 1.3), (8.0, 0.0, 1.3)], seen(ceiling)) is None
    )


# Ray clearing (operator ruling after diag-drone3 §2.2): a lidar ray through
# a remembered cell is a miss for it; RAY_MISSES_TO_CLEAR misses remove it, a
# hit resets them. Robots that park and leave no longer stay walls.


def box(cx, cy, half=0.3, z0=0.0, z1=0.9, step=0.05):
    xs, ys, zs = np.meshgrid(
        np.arange(cx - half, cx + half, step),
        np.arange(cy - half, cy + half, step),
        np.arange(z0, z1, step),
    )
    return np.column_stack([xs.ravel(), ys.ravel(), zs.ravel()])


def floor_beyond(x0, x1, y0=-1.0, y1=1.0, step=0.1):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])


def box_cells(cells, cx, cy, half=0.3, z0=0.4):
    c = cells._centres
    inside = (np.abs(c[:, 0] - cx) < half) & (np.abs(c[:, 1] - cy) < half)
    return int(np.count_nonzero(inside & (c[:, 2] > z0)))


SENSOR = (0.0, 0.0, 1.3)


def test_a_robot_that_leaves_is_cleared_by_the_rays_through_it():
    from adapters.drone_clearance import RAY_MISSES_TO_CLEAR

    cells = ObstacleCells()
    cells.add_points(box(5.0, 0.0), SENSOR)
    assert box_cells(cells, 5.0, 0.0) > 0
    # It has gone: the rays now reach the floor beyond where it stood.
    for scan in range(1, RAY_MISSES_TO_CLEAR):
        cells.add_points(floor_beyond(5.5, 16.0), SENSOR)
        assert box_cells(cells, 5.0, 0.0) > 0, scan
    cells.add_points(floor_beyond(5.5, 16.0), SENSOR)
    assert box_cells(cells, 5.0, 0.0) == 0


def test_a_new_hit_resets_the_misses():
    from adapters.drone_clearance import RAY_MISSES_TO_CLEAR

    cells = ObstacleCells()
    cells.add_points(box(5.0, 0.0), SENSOR)
    for _ in range(RAY_MISSES_TO_CLEAR - 1):
        cells.add_points(floor_beyond(5.5, 16.0), SENSOR)
    cells.add_points(box(5.0, 0.0), SENSOR)  # back again
    for _ in range(RAY_MISSES_TO_CLEAR - 1):
        cells.add_points(floor_beyond(5.5, 16.0), SENSOR)
    assert box_cells(cells, 5.0, 0.0) > 0


def test_a_wall_is_never_cleared_by_rays_grazing_it():
    """A rough wall (hits spread over two rows of cells) along the drone's
    line of sight: rays to its far part run through its near cells at a
    grazing angle. Each scan keeps a different sixteenth of the hits, so
    some cells go unhit in a scan that grazes them."""
    rng = np.random.default_rng(0)
    face = wall(2.0, x0=0.0, x1=15.0, z0=0.0, z1=3.0, step=0.05)
    face[:, 1] += rng.uniform(-0.06, 0.06, len(face))
    cells = ObstacleCells()
    cells.add_points(face, SENSOR)

    def wall_cells():
        return int(np.count_nonzero(np.abs(cells._centres[:, 1] - 2.0) < 0.25))

    before = wall_cells()
    for scan in range(10):
        seen_now = np.vstack([face, floor_beyond(1.0, 15.0, -1.0, 1.9)])
        cells.add_points(seen_now[scan % 16 :: 16], SENSOR)
    assert wall_cells() == before


def test_hits_out_of_the_lidars_view_are_kept():
    """Never cleared by the absence of returns: no ray passes there."""
    cells = ObstacleCells()
    cells.add_points(box(5.0, 0.0), SENSOR)
    before = box_cells(cells, 5.0, 0.0)
    for _ in range(10):
        cells.add_points(floor_beyond(-12.0, -2.0), SENSOR)
    assert box_cells(cells, 5.0, 0.0) == before


def test_ray_clearing_cost_is_bounded():
    """Report: a 32 x 1024 scan, a quarter of it kept (the bridge's
    points[::4]), in a SubT-sized remembered map."""
    from adapters.drone_clearance import MAX_CLEARING_RAYS

    rng = np.random.default_rng(1)
    cells = ObstacleCells()
    cells.add_points(rng.uniform((-15, -15, 0), (15, 15, 4), (40000, 3)), SENSOR)
    scan = rng.uniform((-15, -15, 0), (15, 15, 4), (8192, 3))
    start = time.perf_counter()
    for _ in range(5):
        cells.add_points(scan, SENSOR)
    per_scan = (time.perf_counter() - start) / 5
    assert MAX_CLEARING_RAYS <= 2048
    assert per_scan < 0.1, per_scan


def test_a_site_whose_take_off_space_holds_a_seen_wall_is_not_clear():
    """diag-drone3 §2.3: the off-pad site was 0.88 m from the back wall,
    inside the 1.755 m take-off radius; a relaunch would have been refused."""
    from adapters.drone_clearance import takeoff_space_clear

    back_wall = np.column_stack(
        [
            np.full(400, -2.0),
            np.repeat(np.arange(-2, 2, 0.2), 20),
            np.tile(np.arange(0, 4, 0.2), 20),
        ]
    )
    cells = seen(back_wall, floor(z=0.0), sensor=(0.0, 0.0, 1.3))
    assert takeoff_space_clear(cells, 0.0, 0.0, 0.0, 1.2, 1.755)
    assert not takeoff_space_clear(cells, -1.12, 0.0, 0.0, 1.2, 1.755)
    # The floor and the cells just above it are not in the take-off space.
    assert takeoff_space_clear(seen(floor(z=0.0), floor(z=0.25)), 0, 0, 0.0, 1.2, 1.755)


# Fix round 1, I1: a ray through a remembered cell is a miss only if it
# passes where the remembered hit was (within MISS_WIDTH_M), not merely
# through its voxel. The review's sparse-ring overhang geometry.

OVERHANG = (4.05, 0.05, 1.395)
LOW_SENSOR = (0.05, 0.05, 1.21)


def test_a_ray_under_an_unchanged_overhang_never_clears_it():
    cells = ObstacleCells()
    cells.add_points(np.array([OVERHANG]), (0.05, 0.05, 2.0))
    key = cells._keys.copy()
    # A horizontal ring passes 0.185 m under it, through its [1.2, 1.4)
    # voxel, and the next ring up misses it: three identical scans.
    for _ in range(10):
        cells.add_points(np.array([(8.05, 0.05, 1.21)]), LOW_SENSOR)
    assert np.isin(key, cells._keys).all()


def test_a_ray_through_where_the_hit_was_still_clears_it():
    from adapters.drone_clearance import RAY_MISSES_TO_CLEAR

    cells = ObstacleCells()
    cells.add_points(np.array([(4.05, 0.05, 1.21)]), (0.05, 0.05, 2.0))
    for _ in range(RAY_MISSES_TO_CLEAR):
        cells.add_points(np.array([(8.05, 0.05, 1.21)]), LOW_SENSOR)
    assert not len(cells._keys[np.abs(cells._centres[:, 0] - 4.1) < 0.2])


def test_the_miss_width_is_the_lidars_noise():
    from adapters.ray_clearing import LIDAR_RANGE_NOISE_M, MISS_WIDTH_M

    assert LIDAR_RANGE_NOISE_M == 0.03
    assert 2.0 * LIDAR_RANGE_NOISE_M <= MISS_WIDTH_M <= 2.5 * LIDAR_RANGE_NOISE_M


def test_a_low_obstacle_beside_a_site_blocks_its_take_off_space():
    """Review r0 I3: a 0.35 m obstacle 1.2 m beside a site lies in the live
    take-off check's band (over ground + 0.3 m) though its top is in the
    [0.2, 0.4) row. The remembered hit's height decides, as live."""
    from adapters.drone_clearance import takeoff_space_clear

    xs, ys = np.meshgrid(np.arange(1.1, 1.3, 0.05), np.arange(-0.1, 0.1, 0.05))
    box_top = np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, 0.35)])
    cells = seen(floor(z=0.0), box_top, sensor=(0.0, 0.0, 1.3))
    assert not takeoff_space_clear(cells, 0.0, 0.0, 0.0, 1.2, 1.755)
    # Hits below the band (a 0.25 m kerb) are the live check's too: clear.
    kerb = seen(floor(z=0.0), box_top - (0.0, 0.0, 0.1), sensor=(0.0, 0.0, 1.3))
    assert takeoff_space_clear(kerb, 0.0, 0.0, 0.0, 1.2, 1.755)


@pytest.mark.parametrize(
    "order", [[0.35, 0.25], [0.25, 0.35]], ids=["high first", "low first"]
)
def test_a_low_obstacle_blocks_the_take_off_space_in_any_point_order(order):
    """Review r1 M1: a face's hits share a cell; the cell's latest hit alone
    (0.25, below the band) hid the 0.35 m return in it."""
    from adapters.drone_clearance import takeoff_space_clear

    face = np.array([(1.2, 0.05, z) for z in order])
    cells = seen(floor(z=0.0), face, sensor=(0.0, 0.0, 1.3))
    assert not takeoff_space_clear(cells, 0.0, 0.0, 0.0, 1.2, 1.755)
    # Later lower hits in the cell, and no ray past it: still blocked.
    cells.add_points(np.array([(1.2, 0.05, 0.25)]), (0.0, 0.0, 1.3))
    assert not takeoff_space_clear(cells, 0.0, 0.0, 0.0, 1.2, 1.755)


def test_a_scan_landing_mid_evaluation_never_mixes_two_maps():
    """Review r2 M1: hits and spans were published and read separately; a
    scan changing the cell count between the two reads made the clearance
    raise (broadcast) or mix rows. Readers take one immutable snapshot."""
    from adapters.drone_clearance import takeoff_space_clear

    xs, ys = np.meshgrid(np.arange(1.1, 1.3, 0.05), np.arange(-0.1, 0.1, 0.05))
    low_box = np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, 0.35)])
    cells = seen(floor(z=0.0), low_box, sensor=(0.0, 0.0, 1.3))
    taken = cells.snapshot

    def snapshot_then_scan():
        snap = taken()
        # The ROS thread's next scan lands right after the read: more cells.
        cells.add_points(wall(3.0, x0=-4.0, x1=4.0), (0.0, 0.0, 1.3))
        return snap

    cells.snapshot = snapshot_then_scan
    before = len(cells._keys)
    assert not takeoff_space_clear(cells, 0.0, 0.0, 0.0, 1.2, 1.755)
    assert len(cells._keys) > before  # the scan did land mid-evaluation
    snap = cells.snapshot()
    assert len(snap.hits) == len(snap.spans) == len(snap.keys)
    with pytest.raises(ValueError):
        snap.hits[0, 0] = 1.0  # immutable


@pytest.mark.parametrize(
    "point, end, clear",
    [
        ((0.43, 0, 1.67), (-1, 0), True),  # r6: margin, not body
        ((0.43, 0, 1.67), (1, 0), False),  # toward the wall
        ((0.43, 0, 1.67), (0, 1), False),  # no strictly outward departure
        ((0.30, 0, 1.67), (-1, 0), False),  # planning footprint not exempt
        ((-0.8, 0, 1.67), (-1, 0), False),  # obstacle newly swept
        ((0.43, 0, 1.67), (-0.01, 0), False),  # endpoint still in margin
    ],
)
def test_level_approach_only_exempts_outward_departure_from_start_margin(
    point, end, clear
):
    from adapters.drone_clearance import level_approach_clear

    assert (
        level_approach_clear(
            [point],
            (0, 0, 1.67),
            end,
            0.554,
            0.325,
            0.2,
            footprint_radius_m=0.354,
        )
        is clear
    )
