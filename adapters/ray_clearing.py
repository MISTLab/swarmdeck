"""Lidar rays as evidence of free space, for the drone's own maps.

Operator ruling after diag-drone3 §2.2: the drone's remembered obstacle
cells (adapters/drone_clearance.ObstacleCells) and ground tops
(adapters/landing_ground.GroundPatchMap) are cleared by rays, as EGO's and
MGG's maps are. Before, a hit was forever: a Spot that parked 0.6 m from
the pad left the pad unsafe for the rest of the flight.

The rules both maps share:

- A ray is the segment from the sensor to one of the scan's hits. It is
  evidence only along the part observed: it stops `STOP_SHORT_M` before its
  hit (the hit's cell and one more), and nothing beyond `CLEARING_RANGE_M`
  from the sensor counts: there the drone's lidar (drone_45: 17 rings over
  ±45°, 5.6° apart) puts its rings at most 0.59 m apart on a wall facing
  it, so every 0.2 m row of cells of a wall in view is hit or next to a
  row hit (EGO itself raycasts to 8 m).
  Nothing is ever cleared from the absence of returns: a cell no ray passes
  through keeps its hits.
- Rays are subsampled to at most `MAX_CLEARING_RAYS` per scan and sampled
  every `RAY_STEP_M`, which bounds the cost (reported by the tests).
- A ray is a miss for a remembered cell (or ground column) only where it
  passes within MISS_WIDTH_M of that cell's remembered hit (the column's
  top return), where it would have hit that surface: passing through the
  cell's 0.2 m voxel is not enough (fix round 1, I1: a ring under an
  unchanged overhang, through its voxel, used to clear it).
- A cell (or column) that this scan hit, or whose neighbour it hit, takes no
  miss from it: a surface in view is hit next to wherever a ray grazes it.
- `RAY_MISSES_TO_CLEAR` scans with a miss and no hit in between clear it; a
  hit resets the count.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

# Scans. One scan's miss can come from range noise at a surface's edge, a
# ray between two of the lidar's rings clipping a cell, or a partial frame;
# three, with no hit in or next to the cell in any of them, cannot. At the
# lidar's 10 Hz a robot that has left is cleared in 0.3 s of view.
RAY_MISSES_TO_CLEAR = 3
MAX_CLEARING_RAYS = 2048
RAY_STEP_M = 0.1
# The hit's 0.2 m cell and one more.
STOP_SHORT_M = 0.3
CLEARING_RANGE_M = 6.0
# The simulated lidar's range noise (make_argos_session: photorealistic_lidar
# range_noise_std_dev, like a real time-of-flight unit's +/-3 cm).
LIDAR_RANGE_NOISE_M = 0.03
# A remembered hit lies within this of the surface it came from (2.3 sigma
# of that noise, 98 % of hits), so a ray passing within it of the hit would
# have met the surface; one passing farther may have passed beside or under
# it (0.185 m under, in the review's overhang) and says nothing about it.
MISS_WIDTH_M = 0.07


@dataclass(frozen=True)
class Rays:
    """One scan's clearing rays: from `origin` along `directions`, each
    observed for `usable` metres; `samples` every RAY_STEP_M along them,
    `sample_ray` the ray of each sample."""

    origin: np.ndarray
    directions: np.ndarray
    usable: np.ndarray
    samples: np.ndarray
    sample_ray: np.ndarray

    def passes_near(self, sample_indices, points, width_m: float = MISS_WIDTH_M):
        """Whether the ray of each sample passes within `width_m` of the
        matching point, along its observed length."""
        ray = self.sample_ray[sample_indices]
        d = self.directions[ray]
        offset = np.asarray(points, dtype=float) - self.origin
        t = np.clip(np.einsum("ij,ij->i", offset, d), 0.0, self.usable[ray])
        return np.linalg.norm(offset - d * t[:, None], axis=1) <= width_m


def cast_rays(
    points,
    sensor,
    *,
    step_m: float = RAY_STEP_M,
    stop_short_m: float = STOP_SHORT_M,
    max_rays: int = MAX_CLEARING_RAYS,
    range_m: float = CLEARING_RANGE_M,
) -> Rays:
    """Up to `max_rays` of the rays from `sensor` to `points`, each observed
    until `stop_short_m` before its hit and within `range_m` of the sensor,
    sampled every `step_m`."""
    origin = np.asarray(sensor, dtype=float)
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    points = points[np.all(np.isfinite(points), axis=1)]
    empty = Rays(
        origin, np.zeros((0, 3)), np.zeros(0), np.zeros((0, 3)), np.zeros(0, int)
    )
    if not len(points):
        return empty
    stride = max(1, int(np.ceil(len(points) / max_rays)))
    vectors = points[::stride] - origin
    lengths = np.linalg.norm(vectors, axis=1)
    usable = np.minimum(lengths - stop_short_m, range_m)
    counts = np.floor(np.maximum(usable, 0.0) / step_m).astype(np.int64)
    keep = counts > 0
    if not np.any(keep):
        return empty
    directions = vectors[keep] / lengths[keep, None]
    usable, counts = usable[keep], counts[keep]
    ray = np.repeat(np.arange(len(counts)), counts)
    first = np.repeat(np.cumsum(counts) - counts, counts)
    distance = (np.arange(len(ray)) - first + 1) * step_m
    samples = origin + directions[ray] * distance[:, None]
    return Rays(origin, directions, usable, samples, ray)
