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

from adapters.ray_clearing import RAY_MISSES_TO_CLEAR, ray_samples

# Ray clearing (adapters/ray_clearing.py). A column's stored top is lowered
# only after RAY_MISSES_TO_LOWER scans in which a ray passed through the
# column between MISS_BELOW_TOP_M and SURFACE_SEEN_M under it, where that
# surface would have stopped it, and nothing at that height was seen in or
# next to the column. A return within SURFACE_SEEN_M of the top shows the
# surface is still there. Rays above a top (grazing a floor) or far under it
# (under a table) say nothing about it.
RAY_MISSES_TO_LOWER = RAY_MISSES_TO_CLEAR
SURFACE_SEEN_M = 0.1
MISS_BELOW_TOP_M = 0.3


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
        # Scans since the column's surface was last seen with a ray through
        # where it was (ray clearing, adapters/ray_clearing.py).
        self._misses: dict[tuple[int, int], int] = {}

    def _cell(self, x: float, y: float) -> tuple[int, int]:
        return int(math.floor(x / self.cell_m)), int(math.floor(y / self.cell_m))

    def add_points(self, points, sensor) -> None:
        sx, sy, sz = (float(v) for v in sensor)
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.all(np.isfinite(points), axis=1)]
        below = points[points[:, 2] < sz - self.below_m]
        fresh: dict[tuple[int, int], float] = {}
        if below.size:
            cells = np.floor(below[:, :2] / self.cell_m).astype(np.int64)
            unique, inverse = np.unique(cells, axis=0, return_inverse=True)
            tops = np.full(len(unique), -np.inf)
            np.maximum.at(tops, inverse.ravel(), below[:, 2])
            fresh = dict(zip(map(tuple, unique.tolist()), tops.tolist()))
        missed = self._missed_columns(points, sensor, fresh) if points.size else set()
        for key, top in list(self._tops.items()):
            seen = fresh.get(key)
            if seen is not None and seen >= top - SURFACE_SEEN_M:
                self._misses.pop(key, None)
            elif key in missed:
                count = self._misses.get(key, 0) + 1
                if count >= RAY_MISSES_TO_CLEAR:
                    # Its surface has gone: what the scan sees there now,
                    # or nothing (unobserved) until a fresh return.
                    self._misses.pop(key, None)
                    if seen is None:
                        del self._tops[key]
                    else:
                        self._tops[key] = seen
                    continue
                self._misses[key] = count
        for key, top in fresh.items():
            self._tops[key] = max(top, self._tops.get(key, top))
        reach = (self.radius_m / self.cell_m) ** 2
        ox, oy = self._cell(sx, sy)
        self._tops = {
            key: top
            for key, top in self._tops.items()
            if (key[0] - ox) ** 2 + (key[1] - oy) ** 2 <= reach
        }
        self._misses = {k: n for k, n in self._misses.items() if k in self._tops}

    def _missed_columns(self, points, sensor, fresh) -> set:
        """Columns a ray of this scan passes through just under their
        stored top (between MISS_BELOW_TOP_M and SURFACE_SEEN_M under it),
        where it would have hit that surface, and neither they nor a
        neighbour show a surface at that height in this scan."""
        if not self._tops:
            return set()
        samples = ray_samples(points, sensor)
        if not len(samples):
            return set()
        stored = np.array(list(self._tops.keys()), dtype=np.int64)
        tops = np.array(list(self._tops.values()))
        keys = _column_keys(stored)
        order = np.argsort(keys)
        keys, stored, tops = keys[order], stored[order], tops[order]
        columns = np.floor(samples[:, :2] / self.cell_m).astype(np.int64)
        at = np.minimum(np.searchsorted(keys, _column_keys(columns)), len(keys) - 1)
        known = keys[at] == _column_keys(columns)
        depth = tops[at] - samples[:, 2]
        through = known & (depth >= SURFACE_SEEN_M) & (depth <= MISS_BELOW_TOP_M)
        missed = set()
        for index in np.unique(at[through]).tolist():
            i, j = (int(v) for v in stored[index])
            top = float(tops[index])
            if not any(
                fresh.get((i + di, j + dj), -math.inf) >= top - SURFACE_SEEN_M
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
) -> bool:
    """No return within `radius_m` between 0.3 m above the ground and 0.5 m
    above the take-off height. Callers derive the radius with
    `takeoff_clearance_radius` so the +/-45 degree lidar can see a ceiling
    at the band's top without treating farther side walls as overhead."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    near = np.hypot(points[:, 0] - x, points[:, 1] - y) <= radius_m
    band = (points[:, 2] > z_ground + 0.3) & (points[:, 2] <= z_ground + height_m + 0.5)
    return not bool(np.any(near & band))
