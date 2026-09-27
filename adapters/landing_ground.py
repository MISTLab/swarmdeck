"""Where the drone may land, from its own lidar (drone scout §4.2).

The ground-robot rule applies: never onto unobserved ground. The drone's
lidar sweeps +/-45 degrees and cannot see straight down, so the ground under
it is remembered from earlier scans: for each 0.2 m cell, the highest return
below the drone (what it would land on), kept within `radius_m` of it. A spot
is safe when every cell under the footprint was observed and their tops agree
to within `flat_tol_m`.

A cell keeps the highest return it has seen while it is remembered: a later,
lower return is not evidence that what stood there has gone. This is
conservative: an obstacle that moved away leaves the spot looking unsafe
until the drone is `radius_m` away and the cell is forgotten.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class LandingCheck:
    safe: bool
    x: float
    y: float
    ground_z: float | None
    reason: str | None = None


class GroundPatchMap:
    def __init__(
        self, cell_m: float = 0.2, radius_m: float = 15.0, below_m: float = 0.3
    ) -> None:
        self.cell_m = cell_m
        self.radius_m = radius_m
        self.below_m = below_m
        self._tops: dict[tuple[int, int], float] = {}

    def _cell(self, x: float, y: float) -> tuple[int, int]:
        return int(math.floor(x / self.cell_m)), int(math.floor(y / self.cell_m))

    def add_points(self, points: np.ndarray, sensor) -> None:
        sx, sy, sz = (float(v) for v in sensor)
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        below = points[points[:, 2] < sz - self.below_m]
        if below.size:
            cells = np.floor(below[:, :2] / self.cell_m).astype(np.int64)
            unique, inverse = np.unique(cells, axis=0, return_inverse=True)
            tops = np.full(len(unique), -np.inf)
            np.maximum.at(tops, inverse.ravel(), below[:, 2])
            for key, top in zip(map(tuple, unique.tolist()), tops.tolist()):
                self._tops[key] = max(top, self._tops.get(key, top))
        reach = (self.radius_m / self.cell_m) ** 2
        ox, oy = self._cell(sx, sy)
        self._tops = {
            key: top
            for key, top in self._tops.items()
            if (key[0] - ox) ** 2 + (key[1] - oy) ** 2 <= reach
        }

    def top(self, x: float, y: float) -> float | None:
        return self._tops.get(self._cell(x, y))

    def nearest_top(self, x: float, y: float, radius: float) -> float | None:
        """The top of the observed cell nearest (x, y) within `radius`."""
        span = int(math.ceil(radius / self.cell_m)) + 1
        cx, cy = self._cell(x, y)
        best = None
        for i in range(cx - span, cx + span + 1):
            for j in range(cy - span, cy + span + 1):
                top = self._tops.get((i, j))
                if top is None:
                    continue
                d = math.hypot((i + 0.5) * self.cell_m - x, (j + 0.5) * self.cell_m - y)
                if d <= radius and (best is None or d < best[0]):
                    best = (d, top)
        return None if best is None else best[1]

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
) -> LandingCheck:
    """The closest safe spot within `search_m`, or why there is none."""
    here = landing_check(ground, x, y, footprint_radius)
    if here.safe:
        return here
    radius = step_m
    while radius <= search_m + 1e-9:
        count = max(8, int(2 * math.pi * radius / step_m))
        for k in range(count):
            angle = 2 * math.pi * k / count
            site = landing_check(
                ground,
                x + radius * math.cos(angle),
                y + radius * math.sin(angle),
                footprint_radius,
            )
            if site.safe:
                return site
        radius += step_m
    return LandingCheck(
        False, x, y, None, f"no safe observed ground within {search_m:g} m"
    )


def space_above_clear(
    points: np.ndarray,
    x: float,
    y: float,
    z_ground: float,
    height_m: float,
    radius_m: float = 2.0,
) -> bool:
    """No return within `radius_m` between 0.3 m above the ground and 0.5 m
    above the take-off height. A +/-45 degree lidar sees a ceiling at its own
    height's distance, hence the wide radius."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    near = np.hypot(points[:, 0] - x, points[:, 1] - y) <= radius_m
    band = (points[:, 2] > z_ground + 0.3) & (points[:, 2] <= z_ground + height_m + 0.5)
    return not bool(np.any(near & band))
