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
