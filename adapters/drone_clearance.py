"""EGO goals kept clear of the walls the drone's lidar has seen: a backstop.

MGG's aerial viewpoints needed only the drone's box (0.5 m) plus a 0.1 m
margin, so a scouting route could end 0.7 m from a wall, and the drone
(0.354 m in radius, flying on a 1 s setpoint lead) touched the SubT hangar
wall that way (Task 15 Step 9). MGG adds an aerial viewpoint clearance of
at least 1 m (drone Task 17) and EGO keeps its own inflation; this layer
only catches what they miss, and never moves a goal off the planned route.

The bridge keeps the lidar's hits as 0.2 m cells within `radius_m` of the
drone horizontally and `height_m` vertically (`ObstacleCells`). A point's
clearance is its horizontal distance to the nearest cell centre within
`slab_m` of its height: floors and ceilings outside the slab do not count;
the height band sees to those.

`clear_route`, on the EGO goals of one route:
- an intermediate goal closer than `clearance_m` is dropped: EGO plans
  between the goals that remain;
- the final goal, if closer, is pulled back along the route (the planned
  path, MGG's, from the drone to the goal), toward the previous goal, in
  `step_m` steps, to the first point with clearance >= `clearance_m`. That
  path was planned obstacle-free, so the goal never crosses a wall; goals
  beyond the new end are dropped. A scouting goal's pulled-back point is
  then held to the height band (`clamp`); if that moves it more than
  MAX_CLAMP_M off the route, or short of the clearance, it is not trusted.
  With no such point on the route, the goal stays and is unresolved;
- an operator's endpoint (`keep_endpoint`) is never moved, only measured.
`resolved` means exactly: clearance >= clearance_m.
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
    # To the nearest cell centre; math.inf with none within the clearance.
    clearance_m: float
    resolved: bool  # exactly: clearance_m >= the clearance asked for
    moved: bool


@dataclass(frozen=True)
class RouteClearance:
    waypoints: tuple  # the EGO goals to fly
    final: Placement  # the route's last goal
    dropped: int  # intermediate goals closer than the clearance
    cut: int  # goals beyond a pulled-back final goal


_TOLERANCE_M = 1e-9
# A pulled-back point the height band moves further than this vertically is
# off the planned route: not trusted (clear_route).
MAX_CLAMP_M = 0.5


def _clearances(points: np.ndarray, cells: np.ndarray, slab_m: float) -> np.ndarray:
    """Per point, the horizontal distance to the nearest cell within slab_m
    of its height (inf when none). Chunked: memory stays bounded."""
    out = np.full(len(points), math.inf)
    if not len(cells) or not len(points):
        return out
    for start in range(0, len(points), 128):
        chunk = points[start : start + 128]
        d = np.hypot(
            chunk[:, None, 0] - cells[None, :, 0], chunk[:, None, 1] - cells[None, :, 1]
        )
        d[np.abs(chunk[:, None, 2] - cells[None, :, 2]) > slab_m] = math.inf
        out[start : start + 128] = d.min(axis=1)
    return out


def clearance_at(point, cells: "ObstacleCells", slab_m: float = 0.5, reach=5.0):
    x, y, z = (float(v) for v in point)
    near = cells.near(x, y, z, reach, slab_m)
    value = float(_clearances(np.array([[x, y, z]]), near, slab_m)[0])
    return value if value <= reach else math.inf


def _arc_positions(points: np.ndarray, polyline: np.ndarray, arcs: np.ndarray):
    """The arc length along `polyline` of the closest point to each point."""
    a, b = polyline[:-1], polyline[1:]
    ab = b - a
    length2 = np.maximum(np.einsum("ij,ij->i", ab, ab), _TOLERANCE_M)
    out = np.empty(len(points))
    for k, p in enumerate(points):
        t = np.clip(np.einsum("ij,ij->i", p - a, ab) / length2, 0.0, 1.0)
        gap = np.linalg.norm(a + t[:, None] * ab - p, axis=1)
        j = int(np.argmin(gap))
        out[k] = arcs[j] + t[j] * math.sqrt(length2[j])
    return out


def clear_route(
    waypoints,
    cells: "ObstacleCells",
    clearance_m: float = 1.0,
    *,
    route=None,
    keep_endpoint: bool = False,
    clamp=None,
    step_m: float = 0.1,
    slab_m: float = 0.5,
) -> RouteClearance:
    """`waypoints` (EGO goals) clear of `cells`, as described above. `route`
    is the planned path the goals lie on, from the drone to the last goal
    (MGG's path, as planned); without it, the goals themselves. `clamp`
    (a point -> point function, the scouting height band) is applied to a
    pulled-back point; one it moves more than MAX_CLAMP_M vertically off
    the route, or leaves short of the clearance, is not trusted: the goal
    stays, unresolved."""
    goals = np.asarray([tuple(float(v) for v in p) for p in waypoints], dtype=float)
    if not len(goals):
        raise ValueError("a route needs at least one goal")
    polyline = (
        np.asarray([tuple(float(v) for v in p) for p in route], dtype=float)
        if route is not None and len(route) >= 2
        else goals
    )
    lengths = np.linalg.norm(np.diff(polyline, axis=0), axis=1)
    arcs = np.concatenate([[0.0], np.cumsum(lengths)])  # arc length at vertices
    # The cells that can matter to any point of the route, once.
    reach = clearance_m + _TOLERANCE_M
    everything = np.vstack([polyline, goals])
    # Vertically, also what a clamp can reach (MAX_CLAMP_M).
    low = everything.min(axis=0) - (reach, reach, slab_m + MAX_CLAMP_M)
    high = everything.max(axis=0) + (reach, reach, slab_m + MAX_CLAMP_M)
    centres = cells._centres
    near = (
        centres[np.all((centres >= low) & (centres <= high), axis=1)]
        if len(centres)
        else centres
    )

    def clear(values):
        return values >= clearance_m - _TOLERANCE_M

    at_goals = _clearances(goals, near, slab_m)
    final_point = tuple(float(v) for v in goals[-1])
    final_value = float(at_goals[-1])
    end_arc = math.inf
    if keep_endpoint or clear(at_goals[-1]) or len(polyline) < 2:
        final = Placement(final_point, final_value, bool(clear(at_goals[-1])), False)
    else:
        # Back along the route from its end, in step_m steps and at every
        # vertex, to the first point clear enough.
        total = float(arcs[-1])
        samples = np.concatenate(
            [total - step_m * np.arange(1, int(total / step_m) + 1), arcs[:-1]]
        )
        samples = np.unique(
            samples[(samples >= 0.0) & (samples < total - _TOLERANCE_M)]
        )[::-1]
        segment = np.clip(
            np.searchsorted(arcs, samples, side="right") - 1, 0, len(lengths) - 1
        )
        fraction = (samples - arcs[segment]) / np.maximum(
            lengths[segment], _TOLERANCE_M
        )
        points = polyline[segment] + np.clip(fraction, 0.0, 1.0)[:, None] * (
            polyline[segment + 1] - polyline[segment]
        )
        values = _clearances(points, near, slab_m)
        found = np.nonzero(clear(values))[0]
        final = Placement(final_point, final_value, False, False)
        if len(found):
            i = int(found[0])
            point = tuple(float(v) for v in points[i])
            value = float(values[i])
            if clamp is not None:
                clamped = tuple(float(v) for v in clamp(point))
                if abs(clamped[2] - point[2]) > MAX_CLAMP_M + _TOLERANCE_M:
                    point = None  # the band would take it off the route
                else:
                    # Measured again where it now is, against every cell.
                    point = clamped
                    value = clearance_at(point, cells, slab_m)
            if point is not None and clear(value):
                end_arc = float(samples[i])
                final = Placement(point, value, True, True)
    positions = (
        _arc_positions(goals[:-1], polyline, arcs)
        if len(goals) > 1 and math.isfinite(end_arc)
        else np.zeros(len(goals) - 1)
    )
    kept, dropped, cut = [], 0, 0
    for index in range(len(goals) - 1):
        if math.isfinite(end_arc) and positions[index] >= end_arc - _TOLERANCE_M:
            cut += 1
        elif not clear(at_goals[index]):
            dropped += 1
        else:
            kept.append(tuple(float(v) for v in goals[index]))
    # The clearance reported is the one clearance_at gives, on every cell
    # (the route's gathered cells stop at the clearance asked for).
    measured = clearance_at(final.point, cells, slab_m)
    final = Placement(final.point, measured, bool(clear(measured)), final.moved)
    return RouteClearance(tuple(kept) + (final.point,), final, dropped, cut)
