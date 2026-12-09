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
    """A goal the drone passes keeps the footprint budget (0.2 m to cell
    centres), not the metre a dwell point keeps (lane drone-door)."""
    cells = seen(wall(-5.5))
    route = [(0.0, 0.0, 1.3), (2.0, -5.35, 1.3), (4.0, 0.0, 1.3)]
    result = clear_route(route[1:], cells, route=route)
    assert result.waypoints == ((4.0, 0.0, 1.3),)
    assert result.dropped == 1 and result.final.resolved
    passed = [(0.0, 0.0, 1.3), (2.0, -4.8, 1.3), (4.0, 0.0, 1.3)]
    result = clear_route(passed[1:], cells, route=passed)
    assert result.waypoints == tuple(passed[1:]) and result.dropped == 0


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
    # The intermediate goal is as close, but only passed: kept (lane
    # drone-door; it used to be dropped below the dwell metre).
    assert result.waypoints == ((3.0, 0.0, 1.3), (6.0, 0.0, 1.3))
    assert result.dropped == 0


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


def test_returns_on_another_robots_body_are_not_remembered():
    from adapters.drone_clearance import PEER_BODY_RADIUS_M, without_peer_bodies

    body = box(5.0, 0.0)
    ground = floor(span=8.0)
    post = np.array([[5.0, 0.0, z] for z in np.arange(0.0, 3.0, 0.1)])  # by it
    cloud = np.vstack([ground, body, post])
    kept = without_peer_bodies(cloud, [(5.0, 0.0)])
    near = np.hypot(kept[:, 0] - 5.0, kept[:, 1]) <= PEER_BODY_RADIUS_M
    # Nothing of the robot, nor the floor it stands on; what stands over a
    # robot's height there, and everything farther off, is kept.
    assert kept[near, 2].min() > 1.0
    assert len(kept[near]) == int((post[:, 2] > 1.0).sum())
    far = np.hypot(cloud[:, 0] - 5.0, cloud[:, 1]) > PEER_BODY_RADIUS_M
    assert len(kept[~near]) == int(far.sum())
    # No robot reported: every return is kept.
    assert len(without_peer_bodies(cloud, [])) == len(cloud)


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
        # The footprint itself may now be left (the departure rule, lane
        # drone-door); it never could before.
        ((0.30, 0, 1.67), (-1, 0), True),
        ((-0.8, 0, 1.67), (-1, 0), False),  # obstacle newly swept
        ((0.43, 0, 1.67), (-0.01, 0), False),  # endpoint still in margin
    ],
)
def test_level_approach_only_exempts_outward_departure_from_start_margin(
    point, end, clear
):
    from adapters.drone_clearance import level_approach_clear

    assert level_approach_clear([point], (0, 0, 1.67), end, 0.554, 0.325, 0.2) is clear


# One clearance budget (lane drone-door, after run drone-r7): the footprint
# radius already holds the safety margin. A point the drone passes keeps the
# budget rounded down to the 0.2 m cells (WALL_TOUCH_M, to cell centres); a
# point it dwells at keeps the metre. A route that starts inside the budget
# may leave it while its clearance strictly increases.


def door_wall(
    y=2.0, left=-0.45, width=0.9, height=2.0, top=3.0, x0=-5.0, x1=5.0, step=0.05
):
    """A wall's face at `y` with a door `width` wide from `left` and
    `height` tall, as the lidar sees it from y < `y`: the face, the jambs
    (0.2 m deep) and the lintel's underside."""
    right = left + width
    xs, zs = np.meshgrid(np.arange(x0, x1, step), np.arange(0.0, top, step))
    xs, zs = xs.ravel(), zs.ravel()
    face = ~((xs > left) & (xs < right) & (zs < height))
    ys, depth_z = np.meshgrid(np.arange(y, y + 0.2, step), np.arange(0.0, height, step))
    ys, depth_z = ys.ravel(), depth_z.ravel()
    jambs = [np.column_stack([np.full(ys.size, x), ys, depth_z]) for x in (left, right)]
    lx, ly = np.meshgrid(np.arange(left, right, step), np.arange(y, y + 0.2, step))
    lintel = np.column_stack([lx.ravel(), ly.ravel(), np.full(lx.size, height)])
    return np.vstack(
        [np.column_stack([xs[face], np.full(face.sum(), y), zs[face]]), *jambs, lintel]
    )


@pytest.mark.parametrize("left", [-0.45, -0.35, -0.5])
def test_a_route_through_a_door_the_body_fits_passes_unchanged(left):
    """A 0.9 m door (0.71 m body): not cut, its EGO goal in the doorway kept,
    at either alignment of the door on the 0.2 m cells."""
    from adapters.drone_clearance import first_wall_crossing

    cells = seen(door_wall(left=left), sensor=(0.0, 0.0, 1.3))
    x = left + 0.45
    route = [(x, -2.0, 1.3), (x, 2.1, 1.3), (x, 6.0, 1.3)]
    if left == -0.35:  # only three free cells: system policy B refuses
        assert first_wall_crossing(route, cells) is not None
        return
    assert first_wall_crossing(route, cells) is None
    result = clear_route(route[1:], cells, route=route)
    assert result.waypoints == tuple(route[1:])
    assert (result.dropped, result.cut) == (0, 0)
    assert result.final.resolved and not result.final.moved


def test_a_route_that_clips_the_jamb_still_meets_the_wall():
    from adapters.drone_clearance import first_wall_crossing

    cells = seen(door_wall(), sensor=(0.0, 0.0, 1.3))
    for x in (0.4, -0.4, 0.5):
        route = [(x, -2.0, 1.3), (x, 6.0, 1.3)]
        crossing = first_wall_crossing(route, cells)
        assert crossing is not None and 3.6 < crossing < 4.1


def test_a_door_narrower_than_the_body_is_a_wall():
    from adapters.drone_clearance import first_wall_crossing

    cells = seen(door_wall(left=-0.15, width=0.3), sensor=(0.0, 0.0, 1.3))
    assert first_wall_crossing([(0.0, -2.0, 1.3), (0.0, 6.0, 1.3)], cells) is not None


def pillar(x0=0.0, x1=1.0, y0=1.05, y1=1.55, z1=3.0, step=0.05):
    """A box's four sides, as the lidar sees them."""
    out = []
    zs = np.arange(0.0, z1, step)
    for x in np.arange(x0, x1 + 1e-9, step):
        out += [(x, y, z) for y in (y0, y1) for z in zs]
    for y in np.arange(y0, y1 + 1e-9, step):
        out += [(x, y, z) for x in (x0, x1) for z in zs]
    return np.asarray(out)


@pytest.mark.parametrize(
    "end, leaves",
    [
        ((0.5, -3.0, 1.3), True),  # straight away from the face
        ((-2.5, -2.0, 1.3), True),  # away and aside
        ((4.0, 0.95, 1.3), False),  # along the face
        ((0.5, 1.2, 1.3), False),  # into it
        ((0.5, 0.95, 2.8), False),  # up beside it: the clearance does not grow
    ],
)
def test_a_route_starting_beside_a_pillar_may_only_leave_it(end, leaves):
    """The departure rule: 0.1 m from a pillar, inside the budget, a route
    is accepted while its clearance strictly increases until it is out of
    the budget; along or into the wall it stays refused (0.0 along it)."""
    from adapters.drone_clearance import first_wall_crossing

    from adapters.drone_clearance import wall_clearance_at

    cells = seen(pillar(), sensor=(0.5, 0.0, 1.3))
    route = [(0.5, 0.95, 1.3), end]
    assert wall_clearance_at(route[0], cells) == pytest.approx(0.15)
    crossing = first_wall_crossing(route, cells)
    if leaves:
        assert crossing is None
    else:
        assert crossing == 0.0


def test_after_leaving_the_budget_the_ordinary_crossing_rule_applies():
    from adapters.drone_clearance import first_wall_crossing

    cells = seen(pillar(), wall(-2.5), sensor=(0.5, 0.0, 1.3))
    route = [(0.5, 0.95, 1.3), (0.5, -4.0, 1.3)]
    crossing = first_wall_crossing(route, cells)
    assert crossing is not None and 3.0 < crossing < 3.5


def test_the_pass_and_dwell_clearances_derive_from_the_one_budget():
    from adapters import drone_clearance
    from adapters.drone_config import (
        DWELL_CLEARANCE_M,
        FOOTPRINT_RADIUS_M,
        DroneConfig,
        adapter_pass_clearance_m,
        ego_obstacles_inflation_m,
        mgg_aerial_box_side_m,
    )

    assert FOOTPRINT_RADIUS_M == DroneConfig().footprint_radius_m == 0.354
    assert drone_clearance.WALL_TOUCH_M == adapter_pass_clearance_m(FOOTPRINT_RADIUS_M)
    assert adapter_pass_clearance_m(FOOTPRINT_RADIUS_M) == pytest.approx(0.2)
    assert ego_obstacles_inflation_m(FOOTPRINT_RADIUS_M) == pytest.approx(0.3)
    assert mgg_aerial_box_side_m(math.hypot(0.5, 0.5) / 2, 0.2) == pytest.approx(
        math.hypot(0.5, 0.5)  # the square circumscribing the rotor circle
    )
    assert DWELL_CLEARANCE_M == 1.0
    # Rounded down, never up: EGO's 0.1 m grid would make 0.354 four cells
    # (0.4 m), and a 0.9 m door has 0.8 m of free cells.
    assert ego_obstacles_inflation_m(0.399) == pytest.approx(0.3)
    assert adapter_pass_clearance_m(0.399) == pytest.approx(0.2)


@pytest.mark.parametrize("face_m", [0.26, 0.30, 0.32, 0.35])
def test_mgg_aerial_body_refuses_a_wall_inside_the_rotor_circle(face_m):
    """fleet6-integ6-r1 (0.26 m), fleet6-integ8-r1 and db-b1r (0.35 m): the
    inscribed 0.6 m box let a certified centre have a wall voxel's face 0.30 m
    off. A wall voxel whose face is inside the rotor circle along an axis is
    one MGG's closed box touches (bodyClear's voxel reach: floor((p +
    side / 2) / res))."""
    from adapters.drone_config import FOOTPRINT_RADIUS_M, mgg_aerial_box_side_m

    res = 0.2
    side = mgg_aerial_box_side_m(FOOTPRINT_RADIUS_M, res)
    wall_key = 50  # the wall voxel; its near face at x = 10.0
    centre = wall_key * res - face_m
    assert face_m < FOOTPRINT_RADIUS_M
    assert math.floor((centre + side / 2) / res + 1e-9) >= wall_key, side


@pytest.mark.parametrize(
    "point, end, clear",
    [
        ((0.30, 0, 1.67), (-1, 0), True),  # drone-r7: inside the budget, leaving
        ((0.30, 0, 1.67), (1, 0), False),  # toward the wall
        ((0.30, 0, 1.67), (0, 1), False),  # along it
        ((-0.8, 0, 1.67), (-1, 0), False),  # an obstacle newly swept
        ((0.30, 0, 1.67), (-0.01, 0), False),  # still inside the budget at its end
        ((0.0, 0, 1.67), (-1, 0), False),  # no outward direction from on it
    ],
)
def test_a_landing_approach_may_leave_the_footprint_budget(point, end, clear):
    from adapters.drone_clearance import level_approach_clear

    assert level_approach_clear([point], (0, 0, 1.67), end, 0.354, 0.325, 0.2) is clear


def r7_gate_crop():
    import gzip
    import json
    from pathlib import Path

    path = Path(__file__).parent / "data" / "r7_gate_crop.json.gz"
    with gzip.open(path, "rt") as stream:
        return json.load(stream)


def test_drone_r7_correctly_decoded_hover_can_leave_the_real_pillar():
    from adapters.drone_clearance import first_wall_crossing

    fixture = r7_gate_crop()
    cells = ObstacleCells()
    for capture in fixture["keyframes"]:
        cells.add_points(capture["points"], capture["sensor"])
    hover = np.array(fixture["hover"])
    points = np.vstack([k["points"] for k in fixture["keyframes"]])
    near = points[np.abs(points[:, 2] - hover[2]) < 0.5]
    assert np.linalg.norm(near[:, :2] - hover[:2], axis=1).min() > 0.24
    assert fixture["source"]["encoding"] == "SDRGB1 planar XYZ then RGBA"

    def end(dx, dy):
        c, s = math.cos(0.3805), math.sin(0.3805)
        return hover + (c * dx + s * dy, -s * dx + c * dy, 0)

    assert first_wall_crossing([hover, end(0, -1)], cells) is None
    assert first_wall_crossing([hover, end(0, 1)], cells) is not None
    assert first_wall_crossing([hover, end(1, 0)], cells) is not None


def test_r7_pose_with_live_like_noise_cell():
    # REAL: sim 80.4 trajectory pose and correctly decoded archived keyframes.
    # SYNTHETIC: one vertical noise column at x=8.7,y=.9; its nearest
    # cell is inside .2 m. The historical live adapter cells were not archived.
    from adapters.drone_clearance import first_wall_crossing, wall_clearance_at
    from adapters.ray_clearing import cast_rays

    fixture = r7_gate_crop()
    cells = ObstacleCells()
    for capture in fixture["keyframes"]:
        cells.add_points(capture["points"], capture["sensor"])
    start = np.array(next(t[1:] for t in fixture["trajectory"] if t[0] == 80.4))
    assert wall_clearance_at(start, cells) == pytest.approx(0.25891, abs=1e-5)
    cells.add_points(
        [[8.7, 0.9, 1.7], [8.7, 0.9, 1.9]], start, rays=cast_rays([], start)
    )
    assert wall_clearance_at(start, cells) == pytest.approx(0.1896169, abs=1e-5)
    outward = start + np.array([-0.5, -0.8, 0])
    assert first_wall_crossing([start, outward], cells) is None
    assert first_wall_crossing([start, start + [0.3, 0, 0]], cells) == 0.0


@pytest.mark.parametrize("run_m,passes", [(0.6, False), (0.8, True)])
def test_opposing_wall_free_run_backstop(run_m, passes):
    from adapters.drone_clearance import first_wall_crossing

    cells = ObstacleCells()
    # Occupied cube faces at y=0 and y=run_m; samples are cell centres.
    hits = [
        [x, y, z]
        for x in np.arange(-0.9, 1, 0.2)
        for y in (-0.1, run_m + 0.1)
        for z in (1.1, 1.3, 1.5)
    ]
    cells.add_points(hits, [-2, run_m / 2, 1.1])
    route = [(-2, run_m / 2, 1.1), (2, run_m / 2, 1.1)]
    assert (first_wall_crossing(route, cells) is None) is passes


def test_obstacle_diagnostic_counts_age_scan_and_bounded_snapshot(monkeypatch):
    from adapters import drone_clearance as module
    from adapters.ray_clearing import cast_rays

    now = [10.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    cells = ObstacleCells()
    points = [[x, 0.1, 1.1] for x in np.arange(0.1, 5, 0.2)]
    for _ in range(2):
        cells.add_points(
            points, (0, 0, 1), cast_rays([], (0, 0, 1)), scan_id="r/odom:3:1"
        )
    now[0] += 0.4
    rows = cells.diagnostics((0, 0, 1.1), radius_m=2, limit=3)
    assert len(rows) == 3
    assert rows[0]["centre"] == pytest.approx([0.1, 0.1, 1.1])
    assert rows[0]["hit_count"] == 2
    assert rows[0]["miss_count"] == 0
    assert rows[0]["age_s"] == pytest.approx(0.4)
    assert rows[0]["scan"] == "r/odom:3:1"
    assert all(r["distance_m"] < 2 for r in rows)


def narrow_r7_columns():
    """Correctly decoded r7 pillar plus a labelled synthetic opposing column."""
    from adapters.ray_clearing import cast_rays

    fixture = r7_gate_crop()
    start = np.array(fixture["hover"])
    cells = ObstacleCells()
    for capture in fixture["keyframes"]:
        cells.add_points(capture["points"], capture["sensor"])
    # Synthetic returns .4m on the open side, quantized by the live grid.
    noise = [[start[0], start[1] - 0.4, z] for z in (1.7, 1.9, 2.1)]
    cells.add_points(noise, start, rays=cast_rays([], start))
    return start, cells


@pytest.mark.parametrize("delta", [(-3, 0, 0), (-3, 0.05, 0)])
def test_initial_narrow_run_can_leave_without_shrinking_clearance(delta):
    from adapters.drone_clearance import first_wall_crossing, first_narrow_run_crossing

    start, cells = narrow_r7_columns()
    route = [start, start + delta]
    assert first_narrow_run_crossing(route, cells) is None
    assert first_wall_crossing(route, cells) is None


def test_initial_narrow_run_does_not_exempt_decreasing_or_later_runs():
    from adapters.drone_clearance import first_narrow_run_crossing

    start, cells = narrow_r7_columns()
    assert first_narrow_run_crossing([start, start + [0, 0.2, 0]], cells) == 0
    assert first_narrow_run_crossing([start, start + [0.02, 0, 0]], cells) == 0
    route = [start, start + [-1, 0, 0], start + [-1, -1, 0], start + [0, -1, 0], start]
    crossing = first_narrow_run_crossing(route, cells)
    assert crossing is not None and crossing > 3


def test_rotated_map_door_agrees_with_mgg_four_voxel_opening():
    from adapters.drone_clearance import first_wall_crossing, first_narrow_run_crossing

    # MGG map door: four free .2m voxels, tested at .38 rad navigation frame.
    yaw = 0.38
    rotation = np.array(
        [
            [math.cos(yaw), -math.sin(yaw), 0],
            [math.sin(yaw), math.cos(yaw), 0],
            [0, 0, 1],
        ]
    )
    hits = door_wall(left=-0.45) @ rotation.T
    route = np.array([(0, -2, 1.3), (0, 2.1, 1.3), (0, 6, 1.3)]) @ rotation.T
    cells = seen(hits, sensor=route[0])
    assert first_narrow_run_crossing(route, cells) is None
    assert first_wall_crossing(route, cells) is None
    result = clear_route(route[1:], cells, route=route)
    assert np.allclose(result.waypoints, route[1:])
    assert result.cut == result.dropped == 0


def test_long_return_home_narrow_backstop_cost_is_bounded():
    from adapters.drone_clearance import first_narrow_run_crossing

    rng = np.random.default_rng(31)
    cells = ObstacleCells(radius_m=100)
    # Dense observed walls outside a clear 1.8m aisle; 100m return-home route.
    hits = rng.uniform((-50, 1, 0.1), (50, 10, 3), (60000, 3))
    cells.add_points(np.vstack([hits, hits * [1, -1, 1]]), (0, 0, 1.3))
    route = [(-50, 0, 1.3), (50, 0, 1.3)]
    t0 = time.perf_counter()
    assert first_narrow_run_crossing(route, cells) is None
    elapsed = time.perf_counter() - t0
    print(f"100m RETURN_HOME / {len(cells.snapshot().centres)} cells: {elapsed:.4f}s")
    assert elapsed < 0.5


def test_narrow_index_combines_both_rows_at_cell_boundary():
    from adapters.drone_clearance import _narrow_runs

    cells = seen(
        [
            [x, y, z]
            for x, y in [(-0.3, -0.1), (0.1, -0.1), (-0.1, 0.1), (0.3, 0.1)]
            for z in (1.1, 1.3)
        ]
    )
    # Each row separately resembles a .2m gap; together their nearest
    # opposing faces touch, a solid wall (not a positive free run).
    assert not _narrow_runs(
        np.array([[0, 0, 1.1]]), cells.snapshot().centres, cells.cell_m
    )[0]


def multirow_narrow_run(rows):
    """Two voxel-cube faces with a .6m free run, not archived r7 geometry."""
    return seen(
        [
            [x, 0.1 + 0.2 * row, z]
            for x in (-0.3, 0.5)
            for row in range(rows)
            for z in (1.3, 1.5)
        ]
    )


@pytest.mark.parametrize("rows", [2, 3])
@pytest.mark.parametrize("start_y", [0.2, 0.3])
@pytest.mark.parametrize("direction", [-1, 1])
def test_multirow_narrow_exit_uses_cube_faces(rows, start_y, direction):
    from adapters.drone_clearance import first_narrow_run_crossing, first_wall_crossing

    cells = multirow_narrow_run(rows)
    start = (0.1, start_y, 1.3)
    route = [start, (0.1, start_y + direction * 3, 1.3)]
    assert first_narrow_run_crossing(route, cells) is None
    assert first_wall_crossing(route, cells) is None


@pytest.mark.parametrize("rows", [2, 3])
def test_multirow_narrow_exit_still_refuses_shrinking_clearance(rows):
    from adapters.drone_clearance import first_narrow_run_crossing

    cells = multirow_narrow_run(rows)
    assert first_narrow_run_crossing([(0.1, 0.2, 1.3), (0.3, 3, 1.3)], cells) == 0


def test_wall_escape_hops_straight_out_of_the_budget_and_only_into_clear_air():
    from adapters.drone_clearance import wall_clearance_at, wall_escape

    cells = seen(wall(1.0))
    start = (0.0, 0.95, 1.3)  # the wall's cells are centred at y = 1.1
    assert wall_clearance_at(start, cells) <= 0.2
    end = wall_escape(start, cells, touch_m=0.2, hop_m=0.6)
    assert end == pytest.approx((0.0, 0.35, 1.3), abs=0.05)
    assert wall_clearance_at(end, cells) > 0.2
    assert wall_escape((0.0, 0.0, 1.3), cells, touch_m=0.2, hop_m=0.6) is None
    # Into a corridor 0.8 m wide: the hop would end at the other wall.
    narrow = seen(wall(1.0), wall(0.3))
    assert wall_escape(start, narrow, touch_m=0.2, hop_m=0.6) is None
