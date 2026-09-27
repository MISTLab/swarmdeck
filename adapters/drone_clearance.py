"""EGO goals kept clear of the walls the drone's lidar has seen.

MGG's aerial viewpoints need only the drone's box (0.5 m) plus a 0.1 m
margin from what MGG maps, so a scouting route can end 0.7 m from a wall.
EGO then plans with 0.25 m of inflation plus 0.5 m of clearance while
flying to a goal that close, and the drone (0.354 m in radius, flying on a
1 s setpoint lead) touched the SubT hangar wall that way (Task 15 Step 9).
MGG is to add an aerial viewpoint clearance (drone Task 17); this stays as
the backstop.

The bridge keeps the lidar's hits as 0.2 m cells within `radius_m` of the
drone horizontally and `height_m` vertically (`ObstacleCells`). A goal's
clearance is its horizontal distance to the nearest cell centre within
`slab_m` of its height: floors and ceilings outside the slab do not count;
the height band sees to those.

`place_clear` is a bounded, deterministic search: candidates on a `step_m`
grid within `max_shift_m` of the goal, at the goal's height and, where
`z_limits` allows, at vertical steps of `z_step_m` up to `max_shift_m`,
each reachable from the goal in a straight line through no seen cell. The
nearest candidate with clearance >= `clearance_m` wins (ties broken by a
fixed order). If none has it, the result is unresolved: the goal stays
where it is if nothing clearer exists, else it moves to the clearest
candidate (nearest among equals). The caller reports unresolved goals.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

_OFFSET = 1 << 20
_BITS = 21
_MASK = (1 << _BITS) - 1


class ObstacleCells:
    def __init__(
        self, cell_m: float = 0.2, radius_m: float = 20.0, height_m: float = 10.0
    ) -> None:
        self.cell_m = cell_m
        self.radius_m = radius_m
        self.height_m = height_m
        self._keys = np.zeros(0, dtype=np.int64)
        self._centres = np.zeros((0, 3))

    def _encode(self, cells: np.ndarray) -> np.ndarray:
        shifted = (cells + _OFFSET).astype(np.int64)
        return (shifted[:, 0] << (2 * _BITS)) | (shifted[:, 1] << _BITS) | shifted[:, 2]

    def _decode(self, keys: np.ndarray) -> np.ndarray:
        cells = np.column_stack(
            [(keys >> (2 * _BITS)) & _MASK, (keys >> _BITS) & _MASK, keys & _MASK]
        )
        return (cells - _OFFSET + 0.5) * self.cell_m

    def add_points(self, points, sensor) -> None:
        """Remember `points` (lidar hits, odometry frame); forget cells more
        than radius_m from `sensor` horizontally or height_m vertically."""
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.all(np.isfinite(points), axis=1)]
        keys = self._keys
        if points.size:
            cells = np.floor(points / self.cell_m).astype(np.int64)
            keys = np.union1d(keys, self._encode(cells))
        centres = self._decode(keys)
        sx, sy, sz = (float(v) for v in sensor)
        keep = (np.hypot(centres[:, 0] - sx, centres[:, 1] - sy) <= self.radius_m) & (
            np.abs(centres[:, 2] - sz) <= self.height_m
        )
        self._keys, self._centres = keys[keep], centres[keep]

    def near(self, x: float, y: float, z: float, radius_m: float, slab_m: float):
        """Cell centres within `radius_m` horizontally and `slab_m`
        vertically of (x, y, z)."""
        centres = self._centres
        if not len(centres):
            return centres
        close = (np.abs(centres[:, 2] - z) <= slab_m) & (
            np.hypot(centres[:, 0] - x, centres[:, 1] - y) <= radius_m
        )
        return centres[close]


@dataclass(frozen=True)
class Placement:
    point: tuple[float, float, float]
    clearance_m: float  # math.inf with nothing seen within reach
    resolved: bool  # clearance_m >= the clearance asked for
    moved: bool


_TOLERANCE_M = 1e-9
# A move passing a cell centre closer than this crosses the cell (0.2 m
# cells: a straight line through a wall passes within 0.1 * sqrt(2)).
PASSAGE_M = 0.15
# Straight-line checks per goal, at most: bounds the search's cost.
MAX_REACH_CHECKS = 200
# Clearances within the same SAME_M bin count as equal.
SAME_M = 0.02


def _offsets(max_shift_m: float, step_m: float) -> np.ndarray:
    """Horizontal grid offsets within max_shift_m, nearest first, in a fixed
    order among equals."""
    n = int(math.floor(max_shift_m / step_m + _TOLERANCE_M))
    ks = np.arange(-n, n + 1)
    gx, gy = np.meshgrid(ks, ks, indexing="ij")
    grid = np.column_stack([gx.ravel(), gy.ravel()]).astype(float) * step_m
    grid = grid[np.hypot(grid[:, 0], grid[:, 1]) <= max_shift_m + _TOLERANCE_M]
    distance = np.hypot(grid[:, 0], grid[:, 1])
    order = np.lexsort((grid[:, 1], grid[:, 0], distance))
    return grid[order]


def _clearances(xy: np.ndarray, near: np.ndarray, reach: float) -> np.ndarray:
    """For each row of `xy`, the horizontal distance to the nearest of `near`
    (capped at `reach`; inf when none)."""
    if not len(near):
        return np.full(len(xy), math.inf)
    out = np.full(len(xy), math.inf)
    for start in range(0, len(xy), 256):
        chunk = xy[start : start + 256]
        d = np.hypot(
            chunk[:, None, 0] - near[None, :, 0], chunk[:, None, 1] - near[None, :, 1]
        )
        out[start : start + 256] = d.min(axis=1)
    return np.where(out > reach, math.inf, out)


def clearance_at(point, cells: "ObstacleCells", slab_m: float = 0.5, reach=5.0):
    x, y, z = (float(v) for v in point)
    near = cells.near(x, y, z, reach, slab_m)
    return float(_clearances(np.array([[x, y]]), near[:, :2], reach)[0])


def _reachable(start, end, cells: np.ndarray) -> bool:
    """The straight move from `start` to `end` passes no seen cell: every
    cell centre is at least PASSAGE_M from it, except those that close to
    `start` itself (a goal on or against a cell may leave it)."""
    if not len(cells):
        return True
    a, b = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    ab = b - a
    length2 = float(ab @ ab)
    rel = cells - a
    t = np.clip(rel @ ab / length2, 0.0, 1.0) if length2 > 0.0 else np.zeros(len(cells))
    gap = np.linalg.norm(rel - t[:, None] * ab, axis=1)
    near_start = np.linalg.norm(rel, axis=1) < PASSAGE_M
    return bool(np.all((gap >= PASSAGE_M) | near_start))


def place_clear(
    point,
    cells: "ObstacleCells",
    clearance_m: float = 1.0,
    *,
    slab_m: float = 0.5,
    max_shift_m: float = 1.0,
    step_m: float = 0.1,
    z_limits=None,
    z_step_m: float = 0.25,
) -> Placement:
    x0, y0, z0 = (float(v) for v in point)
    reach = max_shift_m + clearance_m
    around = cells.near(x0, y0, z0, reach, slab_m + max_shift_m)

    def slab(z):
        return (
            around[np.abs(around[:, 2] - z) <= slab_m][:, :2] if len(around) else around
        )

    own = float(_clearances(np.array([[x0, y0]]), slab(z0), reach)[0])
    if own >= clearance_m - _TOLERANCE_M:
        return Placement((x0, y0, z0), own, True, False)
    heights = [z0]
    limits = z_limits(x0, y0) if z_limits is not None else None
    if limits is not None:
        low, high = limits
        k = 1
        while k * z_step_m <= max_shift_m + _TOLERANCE_M:
            for z in (z0 + k * z_step_m, z0 - k * z_step_m):
                if low - _TOLERANCE_M <= z <= high + _TOLERANCE_M:
                    heights.append(z)
            k += 1
    grid = _offsets(max_shift_m, step_m)
    points, values, distances = [], [], []
    for z in heights:
        dz = z - z0
        shift = np.sqrt(grid[:, 0] ** 2 + grid[:, 1] ** 2 + dz * dz)
        keep = shift <= max_shift_m + _TOLERANCE_M
        if not keep.any():
            continue
        xy = grid[keep] + (x0, y0)
        points.append(np.column_stack([xy, np.full(len(xy), z)]))
        values.append(_clearances(xy, slab(z), reach))
        distances.append(shift[keep])
    points = np.concatenate(points)
    values = np.concatenate(values)
    distances = np.concatenate(distances)
    index = np.arange(len(points))
    start = (x0, y0, z0)
    # Nearest clear candidate the drone can move to in a straight line.
    clear = index[values >= clearance_m - _TOLERANCE_M]
    for i in clear[np.lexsort((clear, distances[clear]))][:MAX_REACH_CHECKS]:
        if _reachable(start, points[i], around):
            return Placement(
                tuple(float(v) for v in points[i]), float(values[i]), True, True
            )
    # None: the clearest reachable candidate, if clearer than the goal.
    # Clearances are to cell centres, so they are compared in SAME_M bins:
    # a move for a few millimetres more is no improvement.
    bins = np.floor(values / SAME_M + _TOLERANCE_M)
    own_bin = (
        math.floor(own / SAME_M + _TOLERANCE_M) if math.isfinite(own) else math.inf
    )
    better = index[bins > own_bin]
    order = better[np.lexsort((better, distances[better], -bins[better]))]
    for i in order[:MAX_REACH_CHECKS]:
        if _reachable(start, points[i], around):
            return Placement(
                tuple(float(v) for v in points[i]), float(values[i]), False, True
            )
    return Placement(start, own, False, False)


def with_clearance(
    waypoints,
    cells: "ObstacleCells",
    clearance_m: float = 1.0,
    *,
    fixed=frozenset(),
    z_limits=None,
    **search,
) -> tuple[Placement, ...]:
    """A Placement for each of `waypoints`; indices in `fixed` are only
    measured, never moved."""
    out = []
    for index, point in enumerate(waypoints):
        if index in fixed:
            value = clearance_at(point, cells, search.get("slab_m", 0.5))
            out.append(
                Placement(
                    tuple(float(v) for v in point),
                    value,
                    value >= clearance_m - _TOLERANCE_M,
                    False,
                )
            )
        else:
            out.append(
                place_clear(point, cells, clearance_m, z_limits=z_limits, **search)
            )
    return tuple(out)
