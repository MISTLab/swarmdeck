import math
from types import SimpleNamespace
import pytest
from adapters.ego_route import ego_waypoints


def route(*points):
    return SimpleNamespace(poses=[SimpleNamespace(x=x, y=y, z=z) for x, y, z in points])


@pytest.mark.parametrize(
    "points",
    [
        [(0, 0, 1), (2, 0, 1), (2, 2, 1)],
        [(0, 0, 1), (4, 0, 1), (4, 0.5, 1)],
        [(0, 0, 1), (2, 0, 1), (1, 0, 1)],
        [(0, 0, 1), (0, 0, 2), (2, 0, 2)],
    ],
)
def test_short_and_near_final_turns_survive_handoff(points):
    goals = ego_waypoints(route(*points))
    assert points[1] in goals
    assert goals[-1] == points[-1]


def test_collinear_subdivision_does_not_change_spacing():
    dense = route(*[(x / 10, 0, 1) for x in range(106)])
    assert ego_waypoints(dense) == ego_waypoints(route((0, 0, 1), (10.5, 0, 1)))


def test_turns_preserve_vertical_bounds_and_exact_final():
    points = [(0, 0, 10), (1, 0, 2), (1, 2, 2), (1, 2, -5)]
    goals = ego_waypoints(route(*points))
    assert points[1] in goals and points[2] in goals
    assert goals[-1] == points[-1]
    for a, b in zip([points[0], *goals], goals):
        assert abs(b[2] - a[2]) <= 3 + 1e-9
