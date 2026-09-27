"""EGO goals kept clear of the walls the drone's lidar has seen.

MGG's aerial viewpoints need only the drone's box (0.5 m) plus a 0.1 m
margin from what MGG maps, so a scouting route can end 0.7 m from a wall.
EGO then plans with 0.25 m of inflation plus 0.5 m of clearance while
flying to a goal that close, and the drone (0.354 m in radius, flying on a
1 s setpoint lead) touched the SubT hangar wall that way (Task 15 Step 9).

The bridge keeps the lidar's hits as 0.2 m cells within `radius_m` of the
drone (`ObstacleCells`), and `with_clearance` moves each EGO goal
horizontally away from the cells in a slab around its height until none is
within `clearance_m`, by at most `max_shift_m`. Between walls closer than
twice the clearance the goal settles between them. Floors and ceilings,
outside the slab, do not move it; the height band sees to those.
"""

from __future__ import annotations

import math

import numpy as np

_OFFSET = 1 << 20
_BITS = 21
_MASK = (1 << _BITS) - 1


class ObstacleCells:
    def __init__(self, cell_m: float = 0.2, radius_m: float = 20.0) -> None:
        self.cell_m = cell_m
        self.radius_m = radius_m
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
        than radius_m from `sensor` horizontally."""
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.all(np.isfinite(points), axis=1)]
        keys = self._keys
        if points.size:
            cells = np.floor(points / self.cell_m).astype(np.int64)
            keys = np.union1d(keys, self._encode(cells))
        centres = self._decode(keys)
        sx, sy = float(sensor[0]), float(sensor[1])
        keep = np.hypot(centres[:, 0] - sx, centres[:, 1] - sy) <= self.radius_m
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


def with_clearance(
    waypoints,
    cells: ObstacleCells,
    clearance_m: float = 1.0,
    slab_m: float = 0.5,
    max_shift_m: float = 1.0,
    iterations: int = 16,
):
    """`waypoints` moved horizontally at least `clearance_m` from `cells`
    where that takes at most `max_shift_m`; heights unchanged."""
    out = []
    for point in waypoints:
        x0, y0, z = (float(v) for v in point)
        x, y = x0, y0
        for _ in range(iterations):
            near = cells.near(x, y, z, clearance_m, slab_m)
            if not len(near):
                break
            dx, dy = x - near[:, 0], y - near[:, 1]
            distance = np.maximum(np.hypot(dx, dy), 1e-3)
            weight = (clearance_m - distance) / distance
            push_x, push_y = float(np.sum(dx * weight)), float(np.sum(dy * weight))
            norm = math.hypot(push_x, push_y)
            if norm < 1e-9:
                break
            # Half steps: between walls closer than twice the clearance the
            # pushes from both sides balance instead of bouncing.
            step = 0.5 * (clearance_m - float(distance.min()))
            x, y = x + push_x / norm * step, y + push_y / norm * step
            shift = math.hypot(x - x0, y - y0)
            if shift > max_shift_m:
                scale = max_shift_m / shift
                x, y = x0 + (x - x0) * scale, y0 + (y - y0) * scale
                break
        out.append((x, y, z) if (x, y) != (x0, y0) else tuple(point))
    return tuple(out)
