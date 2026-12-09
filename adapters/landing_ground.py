"""Where the drone may land, from its own lidar (drone scout §4.2).

The ground-robot rule applies: never onto unobserved ground. The drone's
lidar sweeps +/-45 degrees and cannot see straight down, so the ground under
it is remembered from earlier scans: for each 0.2 m cell, the highest return
below the drone (what it would land on), kept within `radius_m` of it. A spot
is safe when every cell under the footprint was observed and their tops agree
to within `flat_tol_m`.

A cell keeps the highest return it has seen while it is remembered: a later,
lower return alone is not evidence that what stood there has gone. Rays are
(operator ruling after diag-drone3 §2.2, where a Spot parked beside the pad
left it unsafe for the rest of the flight): a top is lowered once fresh
rays have passed where its surface was (RAY_MISSES_TO_LOWER below), to the
fresh return there, and the cell is unobserved until one exists.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from adapters.ray_clearing import (
    MISS_WIDTH_M,
    RAY_MISSES_TO_CLEAR,
    RAY_STEP_M,
    cast_rays,
)

# Ray clearing (adapters/ray_clearing.py). A column's stored top is lowered
# only after RAY_MISSES_TO_LOWER scans in which a ray passed within
# ray_clearing.MISS_WIDTH_M of the return that set it, before the ray's own
# hit (where that surface would have stopped it), and nothing at that height
# was seen in or next to the column. A return within SURFACE_SEEN_M of the
# top shows the surface is still there. Rays passing beside, above or under
# the top's return (a floor grazed, an overhang passed under) say nothing
# about it.
RAY_MISSES_TO_LOWER = RAY_MISSES_TO_CLEAR
SURFACE_SEEN_M = 0.1


@dataclass(frozen=True)
class LandingCheck:
    safe: bool
    x: float
    y: float
    ground_z: float | None
    reason: str | None = None


def _column_keys(columns: np.ndarray) -> np.ndarray:
    return (columns[:, 0].astype(np.int64) << 32) + (
        columns[:, 1].astype(np.int64) + (1 << 31)
    )


class GroundPatchMap:
    def __init__(
        self, cell_m: float = 0.2, radius_m: float = 15.0, below_m: float = 0.3
    ) -> None:
        self.cell_m = cell_m
        self.radius_m = radius_m
        self.below_m = below_m
        self._tops: dict[tuple[int, int], float] = {}
        # The return that set each top: where a ray has to pass to count as
        # a miss (ray_clearing.MISS_WIDTH_M).
        self._top_points: dict[tuple[int, int], tuple[float, float, float]] = {}
        # Scans since the column's surface was last seen with a ray through
        # where it was (ray clearing, adapters/ray_clearing.py).
        self._misses: dict[tuple[int, int], int] = {}
        self._pruned_at: tuple[int, int] | None = None

    def _cell(self, x: float, y: float) -> tuple[int, int]:
        return int(math.floor(x / self.cell_m)), int(math.floor(y / self.cell_m))

    def add_points(self, points, sensor, rays=None) -> None:
        """Remember the returns below the sensor; `rays` (cast_rays of the
        same points and sensor) is cast here when not given."""
        sx, sy, sz = (float(v) for v in sensor)
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.all(np.isfinite(points), axis=1)]
        below = points[points[:, 2] < sz - self.below_m]
        fresh: dict[tuple[int, int], tuple[float, float, float]] = {}
        if below.size:
            cells = np.floor(below[:, :2] / self.cell_m).astype(np.int64)
            # Only what is within the retention radius, as the pruning keeps
            # it, even when the drone has not moved a cell (review r1 M4).
            ox, oy = self._cell(sx, sy)
            within = ((cells[:, 0] - ox) ** 2 + (cells[:, 1] - oy) ** 2) <= (
                self.radius_m / self.cell_m
            ) ** 2
            below, cells = below[within], cells[within]
        if below.size:
            keys = _column_keys(cells)
            order = np.lexsort((below[:, 2], keys))
            last = np.concatenate([keys[order][1:] != keys[order][:-1], [True]])
            highest = order[last]
            fresh = dict(
                zip(
                    map(tuple, cells[highest].tolist()),
                    map(tuple, below[highest].tolist()),
                )
            )
        missed = (
            self._missed_columns(points, sensor, fresh, rays) if points.size else set()
        )
        for key in missed | (fresh.keys() & self._tops.keys()):
            top = self._tops[key]
            seen = fresh.get(key)
            if seen is not None and seen[2] >= top - SURFACE_SEEN_M:
                self._misses.pop(key, None)
            elif key in missed:
                count = self._misses.get(key, 0) + 1
                if count >= RAY_MISSES_TO_CLEAR:
                    # Its surface has gone: what the scan sees there now,
                    # or nothing (unobserved) until a fresh return.
                    self._misses.pop(key, None)
                    if seen is None:
                        del self._tops[key]
                        del self._top_points[key]
                    else:
                        self._tops[key] = seen[2]
                        self._top_points[key] = seen
                    continue
                self._misses[key] = count
        for key, point in fresh.items():
            if point[2] >= self._tops.get(key, -math.inf):
                self._tops[key] = point[2]
                self._top_points[key] = point
        ox, oy = self._cell(sx, sy)
        if (ox, oy) == self._pruned_at:
            return
        # Forget what is out of reach, when the drone has moved a cell.
        self._pruned_at = (ox, oy)
        reach = (self.radius_m / self.cell_m) ** 2
        self._tops = {
            key: top
            for key, top in self._tops.items()
            if (key[0] - ox) ** 2 + (key[1] - oy) ** 2 <= reach
        }
        self._top_points = {
            k: v for k, v in self._top_points.items() if k in self._tops
        }
        self._misses = {k: n for k, n in self._misses.items() if k in self._tops}

    def _missed_columns(self, points, sensor, fresh, rays=None) -> set:
        """Columns a ray of this scan passes within MISS_WIDTH_M of the
        return that set their top, where it would have hit that surface,
        and neither they nor a neighbour show a surface at that height in
        this scan."""
        if not self._tops:
            return set()
        rays = cast_rays(points, sensor) if rays is None else rays
        if not len(rays.samples):
            return set()
        stored = np.array(list(self._top_points.keys()), dtype=np.int64)
        top_points = np.array(list(self._top_points.values()))
        tops = top_points[:, 2]
        keys = _column_keys(stored)
        order = np.argsort(keys)
        keys, stored, tops, top_points = (
            keys[order],
            stored[order],
            tops[order],
            top_points[order],
        )
        columns = _column_keys(
            np.floor(rays.samples[:, :2] / self.cell_m).astype(np.int64)
        )
        at = np.minimum(np.searchsorted(keys, columns), len(keys) - 1)
        # Only samples at the height of their column's top can lie on a ray
        # within MISS_WIDTH_M of it (the ray's closest point is at most half
        # a step from a sample): the rest are over or under it.
        reach = MISS_WIDTH_M + RAY_STEP_M / 2.0
        inside = np.nonzero(
            (keys[at] == columns) & (np.abs(rays.samples[:, 2] - tops[at]) <= reach)
        )[0]
        close = rays.passes_near(inside, top_points[at[inside]])
        missed = set()
        for index in np.unique(at[inside][close]).tolist():
            i, j = (int(v) for v in stored[index])
            top = float(tops[index])
            if not any(
                fresh.get((i + di, j + dj), (0.0, 0.0, -math.inf))[2]
                >= top - SURFACE_SEEN_M
                for di in (-1, 0, 1)
                for dj in (-1, 0, 1)
            ):
                missed.add((i, j))
        return missed

    def top(self, x: float, y: float) -> float | None:
        return self._tops.get(self._cell(x, y))

    def disk(self, x: float, y: float, radius: float) -> list[float | None]:
        span = int(math.ceil(radius / self.cell_m)) + 1
        cx, cy = self._cell(x, y)
        out = []
        for i in range(cx - span, cx + span + 1):
            for j in range(cy - span, cy + span + 1):
                centre_x = (i + 0.5) * self.cell_m
                centre_y = (j + 0.5) * self.cell_m
                if math.hypot(centre_x - x, centre_y - y) <= radius:
                    out.append(self._tops.get((i, j)))
        return out


def landing_check(
    ground: GroundPatchMap,
    x: float,
    y: float,
    footprint_radius: float,
    flat_tol_m: float = 0.10,
    min_observed: float = 0.9,
) -> LandingCheck:
    tops = ground.disk(x, y, footprint_radius + ground.cell_m / 2.0)
    seen = [top for top in tops if top is not None]
    if not tops or len(seen) < min_observed * len(tops):
        return LandingCheck(False, x, y, None, "the ground below is not observed")
    if max(seen) - min(seen) > flat_tol_m:
        return LandingCheck(False, x, y, None, "the ground below is not flat")
    return LandingCheck(True, x, y, max(seen))


def nearest_safe_site(
    ground: GroundPatchMap,
    x: float,
    y: float,
    footprint_radius: float,
    search_m: float = 3.0,
    step_m: float = 0.4,
    accept=None,
) -> LandingCheck:
    """The closest safe spot within `search_m`, or why there is none.
    `accept` (a LandingCheck -> reason or None) can refuse a safe spot; the
    first such reason is given when no spot is left."""
    refused = None

    def check(cx, cy):
        nonlocal refused
        site = landing_check(ground, cx, cy, footprint_radius)
        if site.safe and accept is not None:
            reason = accept(site)
            if reason is not None:
                refused = refused or reason
                return None
        return site if site.safe else None

    here = check(x, y)
    if here is not None:
        return here
    radius = step_m
    while radius <= search_m + 1e-9:
        count = max(8, int(2 * math.pi * radius / step_m))
        for k in range(count):
            angle = 2 * math.pi * k / count
            site = check(x + radius * math.cos(angle), y + radius * math.sin(angle))
            if site is not None:
                return site
        radius += step_m
    reason = f"no safe observed ground within {search_m:g} m"
    if refused is not None:
        reason += f" (safe ground refused: {refused})"
    return LandingCheck(False, x, y, None, reason)


def takeoff_clearance_radius(takeoff_height_m: float, lidar_height_m: float) -> float:
    """Horizontal reach of the climb's ceiling check, from a grounded lidar."""
    # At +/-45 degrees, a ceiling first returns at a horizontal distance
    # equal to its height above the sensor. Cover the band's top (take-off
    # height + 0.5 m above ground), plus 0.1 m of radial margin.
    return takeoff_height_m + 0.5 - lidar_height_m + 0.1


def space_above_clear(
    points: np.ndarray,
    x: float,
    y: float,
    z_ground: float,
    height_m: float,
    radius_m: float = 2.0,
    *,
    above_z: float | None = None,
) -> bool:
    """No return within `radius_m` between 0.3 m above the ground and 0.5 m
    above the take-off height. Callers derive the radius with
    `takeoff_clearance_radius` so the +/-45 degree lidar can see a ceiling
    at the band's top without treating farther side walls as overhead.

    Airborne (`above_z`, the body's top): the column swept by a climb, from
    just above the body's top, not from 0.3 m over the ground under it
    (review r0 #2: a ceiling 0.035 m over the body was excluded)."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    near = np.hypot(points[:, 0] - x, points[:, 1] - y) <= radius_m
    bottom = z_ground + 0.3 if above_z is None else float(above_z)
    band = (points[:, 2] > bottom) & (points[:, 2] <= z_ground + height_m + 0.5)
    return not bool(np.any(near & band))
