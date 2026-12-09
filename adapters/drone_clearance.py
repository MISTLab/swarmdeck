"""EGO goals kept clear of the walls the drone's lidar has seen: a backstop.

MGG's aerial viewpoints needed only the drone's box (0.5 m) plus a 0.1 m
margin, so a scouting route could end 0.7 m from a wall, and the drone
(0.354 m in radius, flying on a 1 s setpoint lead) touched the SubT hangar
wall that way (Task 15 Step 9). MGG adds an aerial viewpoint clearance of
at least 1 m (drone Task 17) and EGO keeps its own inflation; this layer
only catches what they miss, and never moves a goal off the planned route.

The bridge keeps the lidar's hits as 0.2 m cells within `radius_m` of the
drone horizontally and `height_m` vertically (`ObstacleCells`), cleared by
the rays that later pass through them (adapters/ray_clearing.py). A point's
clearance is its horizontal distance to the nearest cell centre within
`slab_m` of its height: floors and ceilings outside the slab do not count;
the height band sees to those.

One clearance budget (lane drone-door, adapters/drone_config.py): a point
the drone passes keeps the footprint radius rounded down to these 0.2 m
cells (WALL_TOUCH_M, 0.2 m to cell centres); a point it dwells at, a
scouting route's last goal, keeps `clearance_m` (DWELL_CLEARANCE_M, 1 m).

`clear_route`, on the EGO goals of one route:
- an intermediate goal closer than `pass_m` is dropped: EGO plans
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

The far side of a wall (diag-drone3 §1.1): a goal can be clear of every
wall seen and still lie behind one. MGG ended run drone-3mps's route 2
1.5 m beyond the hangar's side wall, planning through a wall its own early
map did not hold yet. `first_wall_crossing` finds where the planned path
itself (MGG's, not the chords between EGO goals, which cut corners EGO
plans around) first meets a seen wall: cells within `touch_m` of it both
at its height and above it; `cut_route` ends a route before that.

The departure rule (operator policy after run drone-r7): a route that
starts within `touch_m` of a wall (the drone already there) meets it only
if it does not leave: its wall clearance must strictly increase, sample to
sample, until it is out of `touch_m`; from there the ordinary rule applies.
Along or into the wall it meets it at 0.0. The landing approach's sweep
(`level_approach_clear`) lets a start inside its radius leave the same way.
"""

from __future__ import annotations

from bisect import bisect_left, bisect_right
from dataclasses import dataclass
import math
import time

import numpy as np

from adapters.drone_config import (
    ADAPTER_CELL_M,
    DWELL_CLEARANCE_M,
    FOOTPRINT_RADIUS_M,
    MIN_AERIAL_FREE_RUN_M,
    adapter_pass_clearance_m,
)
from adapters.ray_clearing import (
    MAX_CLEARING_RAYS as MAX_CLEARING_RAYS,
    MISS_WIDTH_M,
    RAY_STEP_M,
    RAY_MISSES_TO_CLEAR,
    cast_rays,
)

_OFFSET = 1 << 20
_BITS = 21
_MASK = (1 << _BITS) - 1
# The cells a hit protects from misses: its own, its 8 neighbours in its row
# and the 9 in the row below. Not the row above: a floor hit would keep a
# robot's lowest remembered hits (0.2-0.4 m, in the take-off band, review r0
# I3) forever. A wall between rings is still protected by the hits above.
_NEIGHBOURS = np.array(
    [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0)],
    dtype=np.int64,
)


def _sorted_unique(values: np.ndarray) -> np.ndarray:
    """np.unique by sorting (numpy's hashed unique is slower on these)."""
    values = np.sort(values)
    if not len(values):
        return values
    return values[np.concatenate([[True], values[1:] != values[:-1]])]


def _member(sorted_values: np.ndarray, queries: np.ndarray) -> np.ndarray:
    """Which `queries` are in `sorted_values` (sorted)."""
    if not len(sorted_values):
        return np.zeros(len(queries), dtype=bool)
    at = np.minimum(np.searchsorted(sorted_values, queries), len(sorted_values) - 1)
    return sorted_values[at] == queries


@dataclass(frozen=True)
class CellSnapshot:
    """ObstacleCells' arrays at one instant, row-aligned and read-only:
    `keys` (sorted), `centres`, `misses`, `hits` (each cell's latest hit),
    `spans` (the lowest and highest hit heights each cell has held since it
    was added: its conservative height evidence, review r1 M1)."""

    keys: np.ndarray
    centres: np.ndarray
    misses: np.ndarray
    hits: np.ndarray
    spans: np.ndarray
    hit_counts: np.ndarray
    observed_at: np.ndarray
    scans: np.ndarray

    @classmethod
    def of(
        cls,
        keys,
        centres,
        misses,
        hits,
        spans,
        hit_counts=None,
        observed_at=None,
        scans=None,
    ) -> "CellSnapshot":
        size = len(keys)
        arrays = [
            np.array(a)
            for a in (
                keys,
                centres,
                misses,
                hits,
                spans,
                np.zeros(size, dtype=np.int64) if hit_counts is None else hit_counts,
                np.full(size, np.nan) if observed_at is None else observed_at,
                np.full(size, None, dtype=object) if scans is None else scans,
            )
        ]
        for array in arrays:
            array.setflags(write=False)
        return cls(*arrays)


# Another robot's body is never remembered (ObstacleCells, GroundPatchMap):
# the lidar's returns on it are dropped before they are stored, so a robot
# that stood by the pad and left is not an obstacle there afterwards. Rays
# cannot be relied on for that: they clear nothing beyond CLEARING_RANGE_M.
# (A Scout Mini stood on the drone's pad while the drone hovered 5.4 m away;
# 18 minutes later the drone reached its pad and held over it to the end of
# the run, "obstacles seen within 1.76 m of the take-off", with no robot
# within 60 m: SubT, five ground robots and the drone, 2026-11-14. Replaying
# that run's ground truth through ObstacleCells leaves 21 cells of the
# Scout Mini, 20 of them 6.3-6.6 m from the drone.) The live scan still
# holds the robot while it is there.
# - PEER_BODY_RADIUS_M round where it last reported itself: the largest
#   platform's half diagonal (Bunker, 0.64 m) and 0.36 m for the report.
#   Less than the footprint and clearance a landing site keeps from that
#   report (drone_bridge._by_a_peer, 1.35 m): no site is ever chosen where
#   returns are being dropped.
# - PEER_BODY_TOP_M above the lowest return there: the tallest platform
#   (Spot, 0.97 m). A wall or a ceiling over a robot is remembered.
PEER_BODY_RADIUS_M = 1.0
PEER_BODY_TOP_M = 1.0


def without_peer_bodies(points, peers) -> np.ndarray:
    """`points` (N x 3) without the returns on other robots' bodies; `peers`
    are (x, y): where each robot last reported itself, in the points'
    frame."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    keep = np.ones(len(points), dtype=bool)
    for x, y in peers:
        near = np.hypot(points[:, 0] - x, points[:, 1] - y) <= PEER_BODY_RADIUS_M
        if np.any(near):
            keep &= ~(near & (points[:, 2] <= points[near, 2].min() + PEER_BODY_TOP_M))
    return points[keep]


class ObstacleCells:
    """The lidar's hits as 0.2 m cells, cleared by the rays that pass
    through them (adapters/ray_clearing.py): a robot that parks and leaves
    is not a wall for the rest of the flight."""

    def __init__(
        self,
        cell_m: float = ADAPTER_CELL_M,
        radius_m: float = 20.0,
        height_m: float = 10.0,
    ) -> None:
        self.cell_m = cell_m
        self.radius_m = radius_m
        self.height_m = height_m
        self._state = CellSnapshot.of(
            np.zeros(0, dtype=np.int64),
            np.zeros((0, 3)),
            np.zeros(0, dtype=np.int64),
            np.zeros((0, 3)),
            np.zeros((0, 2)),
        )

    def snapshot(self) -> "CellSnapshot":
        """The cells as one immutable, consistent snapshot. Scans run on
        the ROS thread; a reader elsewhere (an operator Land on an executor
        worker) must read everything from one snapshot (review r2 M1)."""
        return self._state

    # The current snapshot's arrays, for code reading one of them.
    _keys = property(lambda self: self._state.keys)
    _centres = property(lambda self: self._state.centres)
    _misses = property(lambda self: self._state.misses)
    _hits = property(lambda self: self._state.hits)
    _z_span = property(lambda self: self._state.spans)

    def _encode(self, cells: np.ndarray) -> np.ndarray:
        shifted = (cells + _OFFSET).astype(np.int64)
        return (shifted[:, 0] << (2 * _BITS)) | (shifted[:, 1] << _BITS) | shifted[:, 2]

    def _decode(self, keys: np.ndarray) -> np.ndarray:
        cells = np.column_stack(
            [(keys >> (2 * _BITS)) & _MASK, (keys >> _BITS) & _MASK, keys & _MASK]
        )
        return (cells - _OFFSET + 0.5) * self.cell_m

    def _cells_of(self, points: np.ndarray) -> np.ndarray:
        return np.floor(points / self.cell_m).astype(np.int64)

    def add_points(self, points, sensor, rays=None, *, scan_id=None) -> None:
        """Remember `points` (lidar hits, odometry frame) seen from
        `sensor`; count a miss for every remembered cell whose hit their
        rays pass (`rays`, cast_rays of the same points and sensor, cast
        here when not given), and clear those at RAY_MISSES_TO_CLEAR; forget
        cells more than radius_m from `sensor` horizontally or height_m
        vertically."""
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.all(np.isfinite(points), axis=1)]
        state = self._state
        keys, misses, stored = state.keys, state.misses, state.hits
        spans = state.spans
        if points.size:
            point_keys = self._encode(self._cells_of(points))
            order = np.argsort(point_keys, kind="stable")
            sorted_keys = point_keys[order]
            last = np.concatenate([sorted_keys[1:] != sorted_keys[:-1], [True]])
            hits, hit_points = sorted_keys[last], points[order][last]
            starts = np.nonzero(
                np.concatenate([[True], sorted_keys[1:] != sorted_keys[:-1]])
            )[0]
            heights = points[order][:, 2]
            hit_spans = np.column_stack(
                [
                    np.minimum.reduceat(heights, starts),
                    np.maximum.reduceat(heights, starts),
                ]
            )
            # A cell hit now, or next to one hit now, takes no miss.
            hit_cells = (
                np.column_stack(
                    [
                        (hits >> (2 * _BITS)) & _MASK,
                        (hits >> _BITS) & _MASK,
                        hits & _MASK,
                    ]
                )
                - _OFFSET
            )
            near = self._encode(
                (hit_cells[:, None, :] + _NEIGHBOURS[None]).reshape(-1, 3)
            )
            missed = np.zeros(len(keys), dtype=bool)
            rays = cast_rays(points, sensor) if rays is None else rays
            if len(rays.samples) and len(keys):
                crossed = self._encode(self._cells_of(rays.samples))
                at = np.minimum(np.searchsorted(keys, crossed), len(keys) - 1)
                # A ray's closest point to a hit is at most half a step from
                # one of its samples: only samples that near can count.
                reach = MISS_WIDTH_M + RAY_STEP_M / 2.0
                inside = np.nonzero(keys[at] == crossed)[0]
                inside = inside[
                    np.all(
                        np.abs(rays.samples[inside] - stored[at[inside]]) <= reach,
                        axis=1,
                    )
                ]
                close = rays.passes_near(inside, stored[at[inside]])
                missed[np.unique(at[inside][close])] = True
            missed &= ~_member(np.sort(near), keys)
            misses = misses + missed
            refreshed = _member(hits, keys)
            misses[refreshed] = 0
            index = np.searchsorted(hits, keys[refreshed])
            stored = stored.copy()
            stored[refreshed] = hit_points[index]
            spans = spans.copy()
            spans[refreshed, 0] = np.minimum(spans[refreshed, 0], hit_spans[index, 0])
            spans[refreshed, 1] = np.maximum(spans[refreshed, 1], hit_spans[index, 1])
            cleared = misses >= RAY_MISSES_TO_CLEAR
            keys, misses = keys[~cleared], misses[~cleared]
            stored, spans = stored[~cleared], spans[~cleared]
            new = ~_member(keys, hits)
            keys = np.concatenate([keys, hits[new]])
            misses = np.concatenate([misses, np.zeros(int(new.sum()), dtype=np.int64)])
            stored = np.vstack([stored, hit_points[new]])
            spans = np.vstack([spans, hit_spans[new]])
            order = np.argsort(keys)
            keys, misses = keys[order], misses[order]
            stored, spans = stored[order], spans[order]
        centres = self._decode(keys)
        sx, sy, sz = (float(v) for v in sensor)
        keep = (np.hypot(centres[:, 0] - sx, centres[:, 1] - sy) <= self.radius_m) & (
            np.abs(centres[:, 2] - sz) <= self.height_m
        )
        # Published in one assignment: a reader sees the old or the new
        # snapshot, never a mix.
        keys, centres, misses, stored, spans = (
            a[keep] for a in (keys, centres, misses, stored, spans)
        )
        counts = np.zeros(len(keys), dtype=np.int64)
        observed_at = np.full(len(keys), np.nan)
        scans = np.full(len(keys), None, dtype=object)
        old = _member(state.keys, keys)
        if np.any(old):
            indices = np.searchsorted(state.keys, keys[old])
            counts[old] = state.hit_counts[indices]
            observed_at[old] = state.observed_at[indices]
            scans[old] = state.scans[indices]
        if points.size:
            refreshed = _member(hits, keys)
            counts[refreshed] += 1  # hit-bearing scans, not point density
            observed_at[refreshed] = time.monotonic()
            scans[refreshed] = scan_id
        self._state = CellSnapshot.of(
            keys, centres, misses, stored, spans, counts, observed_at, scans
        )

    def diagnostics(self, point, *, radius_m=2.0, limit=128, wall_only=False):
        """Bounded, capture-attributed evidence from one immutable snapshot."""
        snap = self.snapshot()
        point = np.asarray(point)
        distance = np.linalg.norm(snap.centres[:, :2] - point[:2], axis=1)
        dz = snap.centres[:, 2] - point[2]
        mask = np.linalg.norm(snap.centres - point, axis=1) <= radius_m
        if wall_only:
            mask &= (dz >= -WALL_LEVEL_M) & (dz <= WALL_ABOVE_M)
        candidates = np.nonzero(mask)[0]
        indices = candidates[np.argsort(distance[candidates], kind="stable")[:limit]]
        now = time.monotonic()
        return [
            dict(
                centre=np.round(snap.centres[i], 4).tolist(),
                distance_m=round(float(distance[i]), 6),
                hit_count=int(snap.hit_counts[i]),
                miss_count=int(snap.misses[i]),
                age_s=(
                    round(max(0.0, now - snap.observed_at[i]), 3)
                    if math.isfinite(snap.observed_at[i])
                    else None
                ),
                scan=snap.scans[i],
            )
            for i in indices
        ]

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


def _clearances(
    points: np.ndarray, cells: np.ndarray, slab_m: float, *, half_cell_m: float = 0.0
) -> np.ndarray:
    """XY distance to slab cell centres, or cubes when half_cell_m is given.

    Slab selection still uses centre heights. Chunked: memory stays bounded.
    """
    out = np.full(len(points), math.inf)
    if not len(cells) or not len(points):
        return out
    for start in range(0, len(points), 128):
        chunk = points[start : start + 128]
        dx = np.maximum(np.abs(chunk[:, None, 0] - cells[None, :, 0]) - half_cell_m, 0)
        dy = np.maximum(np.abs(chunk[:, None, 1] - cells[None, :, 1]) - half_cell_m, 0)
        d = np.hypot(dx, dy)
        d[np.abs(chunk[:, None, 2] - cells[None, :, 2]) > slab_m] = math.inf
        out[start : start + 128] = d.min(axis=1)
    return out


def clearance_details_at(point, cells: "ObstacleCells", slab_m: float = 0.5, reach=5.0):
    """Nearest slab cell's (XY distance, signed cell-z minus goal-z).

    The same cell defines clearance and its height evidence, so a low ceiling
    can be distinguished from a wall. No cell in reach returns (inf, None).
    """
    x, y, z = (float(v) for v in point)
    near = cells.near(x, y, z, reach, slab_m)
    if not len(near):
        return math.inf, None
    distances = np.hypot(near[:, 0] - x, near[:, 1] - y)
    index = int(np.argmin(distances))
    return float(distances[index]), float(near[index, 2] - z)


def clearance_at(point, cells: "ObstacleCells", slab_m: float = 0.5, reach=5.0):
    return clearance_details_at(point, cells, slab_m, reach)[0]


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
    clearance_m: float = DWELL_CLEARANCE_M,
    *,
    pass_m: float | None = None,
    route=None,
    keep_endpoint: bool = False,
    clamp=None,
    step_m: float = 0.1,
    slab_m: float = 0.5,
) -> RouteClearance:
    """`waypoints` (EGO goals) clear of `cells`, as described above:
    `clearance_m` for the last goal (where the drone dwells), `pass_m`
    (WALL_TOUCH_M by default) for the goals it passes. `route`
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

    passing_m = WALL_TOUCH_M if pass_m is None else pass_m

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
        elif not at_goals[index] >= passing_m - _TOLERANCE_M:
            dropped += 1
        else:
            kept.append(tuple(float(v) for v in goals[index]))
    # The clearance reported is the one clearance_at gives, on every cell
    # (the route's gathered cells stop at the clearance asked for).
    measured = clearance_at(final.point, cells, slab_m)
    final = Placement(final.point, measured, bool(clear(measured)), final.moved)
    return RouteClearance(tuple(kept) + (final.point,), final, dropped, cut)


# A path within this of a cell centre runs into what the cell holds: the
# footprint budget rounded down to the 0.2 m cells (adapters/drone_config),
# the cells' own size, so one cell missing from a wall's lidar hits (their
# spacing then 0.4 m) still meets the path within it.
WALL_TOUCH_M = adapter_pass_clearance_m(FOOTPRINT_RADIUS_M)
# A departure's wall clearance must grow by more than this per sample.
_DEPARTURE_GROWTH_M = 1e-6
# A wall is there both at the path's height (within WALL_LEVEL_M) and above
# it (up to WALL_ABOVE_M): a ledge or floor under the path has no cell above
# it, a ceiling over it none at its height. Both flown over or under.
WALL_LEVEL_M = 0.15
WALL_ABOVE_M = 0.5


def _resampled(polyline: np.ndarray, step_m: float):
    """Points every `step_m` along `polyline` and their arc lengths."""
    points, arcs, arc = [polyline[0]], [0.0], 0.0
    for a, b in zip(polyline[:-1], polyline[1:]):
        length = float(np.linalg.norm(b - a))
        count = max(1, int(math.ceil(length / step_m)))
        for k in range(1, count + 1):
            points.append(a + (b - a) * (k / count))
            arcs.append(arc + length * k / count)
        arc += length
    return np.asarray(points), np.asarray(arcs)


def _wall_clearances(
    points: np.ndarray, centres: np.ndarray, reach_m: float, *, half_cell_m: float = 0.0
):
    """Per point, how far it is from a wall: the larger of its horizontal
    distances to the nearest cell at its height (within WALL_LEVEL_M) and to
    the nearest above it (up to WALL_ABOVE_M), cells gathered within
    `reach_m` of the points; inf with none. Defaults to centre distances for
    the centre-derived touch threshold; half_cell_m selects cube distances
    only for the narrow-prefix non-shrinking test (no absolute threshold).
    """
    reach_m += half_cell_m
    low = points.min(axis=0) - (reach_m, reach_m, WALL_LEVEL_M)
    high = points.max(axis=0) + (reach_m, reach_m, WALL_ABOVE_M)
    near = centres[np.all((centres >= low) & (centres <= high), axis=1)]
    level = _clearances(points, near, WALL_LEVEL_M, half_cell_m=half_cell_m)
    half = (WALL_ABOVE_M - WALL_LEVEL_M) / 2.0
    lifted = points + (0.0, 0.0, WALL_LEVEL_M + half)
    above = _clearances(lifted, near, half, half_cell_m=half_cell_m)
    return np.maximum(level, above)


def _departs(start, direction, centres, touch_m) -> bool:
    """Whether moving from `start` along `direction` strictly increases,
    from the outset, the horizontal distance to every cell within `touch_m`
    of it in the wall slabs: a point's distance is convex along a line, so
    a positive initial derivative means it increases throughout (MGG's
    aerial root recovery uses the same test on its voxels)."""
    near = centres[
        (centres[:, 2] >= start[2] - WALL_LEVEL_M)
        & (centres[:, 2] <= start[2] + WALL_ABOVE_M)
        & (np.hypot(centres[:, 0] - start[0], centres[:, 1] - start[1]) <= touch_m)
    ]
    away = (start[:2] - near[:, :2]) @ direction[:2]
    return bool(np.all(away > _DEPARTURE_GROWTH_M))


def wall_clearance_at(point, cells: "ObstacleCells", reach_m: float = 2.0) -> float:
    """`point`'s wall clearance (_wall_clearances); inf beyond `reach_m`."""
    centres = cells.snapshot().centres
    if not len(centres):
        return math.inf
    value = _wall_clearances(
        np.asarray([tuple(float(v) for v in point)], dtype=float), centres, reach_m
    )[0]
    return float(value) if value <= reach_m else math.inf


def wall_escape(point, cells: "ObstacleCells", touch_m: float, hop_m: float):
    """A point `hop_m` from `point` straight away from the seen wall cells
    within `touch_m` of it (the departure rule's cells), out of `touch_m`;
    None when there are none, when no one direction leaves them all (a
    corner), or when the hop would end near another wall. A drone wedged
    inside `touch_m` flies this instead of having every route refused."""
    centres = cells.snapshot().centres
    start = np.asarray([float(v) for v in point], dtype=float)
    if not len(centres):
        return None
    near = centres[
        (centres[:, 2] >= start[2] - WALL_LEVEL_M)
        & (centres[:, 2] <= start[2] + WALL_ABOVE_M)
        & (np.hypot(centres[:, 0] - start[0], centres[:, 1] - start[1]) <= touch_m)
    ]
    if not len(near):
        return None
    away = start[:2] - near[:, :2]
    away /= np.maximum(np.linalg.norm(away, axis=1, keepdims=True), _TOLERANCE_M)
    direction = np.array([*away.sum(axis=0), 0.0])
    norm = float(np.linalg.norm(direction))
    if norm < _TOLERANCE_M:
        return None
    direction /= norm
    end = start + hop_m * direction
    if (
        not _departs(start, direction, centres, touch_m)
        or wall_clearance_at(end, cells) <= touch_m
    ):
        return None
    return tuple(float(v) for v in end)


def _narrow_runs(points, centres, cell_m):
    """Supported opposing columns, indexed once per vertical wall slab.

    Row lookups replace a full-map scan at every route sample. Slab keys use
    actual cell-centre heights, preserving the level/above boundary rules.
    """
    columns = np.rint(centres[:, :2] / cell_m - 0.5).astype(int)
    heights = np.unique(centres[:, 2])
    cache = {}
    result = np.zeros(len(points), dtype=bool)
    for i, point in enumerate(points):
        z = point[2]
        key = tuple(
            np.searchsorted(
                heights,
                [z - WALL_LEVEL_M, z + WALL_LEVEL_M, z + WALL_ABOVE_M],
                side="right",
            )
        )
        # The lower level boundary is inclusive.
        key = (int(np.searchsorted(heights, z - WALL_LEVEL_M)), key[1], key[2])
        if key not in cache:
            level = (centres[:, 2] >= z - WALL_LEVEL_M) & (
                centres[:, 2] <= z + WALL_LEVEL_M
            )
            above = (centres[:, 2] > z + WALL_LEVEL_M) & (
                centres[:, 2] <= z + WALL_ABOVE_M
            )
            supported = set(map(tuple, columns[level])) & set(
                map(tuple, columns[above])
            )
            rows = ({}, {})
            for x, y in supported:
                rows[0].setdefault(y, []).append((x + 0.5) * cell_m)
                rows[1].setdefault(x, []).append((y + 0.5) * cell_m)
            for table in rows:
                for values in table.values():
                    values.sort()
            cache[key] = rows
        for axis, table in enumerate(cache[key]):
            other = 1 - axis
            low_row = math.ceil((point[other] - cell_m / 2 - 1e-9) / cell_m - 0.5)
            high_row = math.floor((point[other] + cell_m / 2 + 1e-9) / cell_m - 0.5)
            values = table.get(low_row, ())
            if high_row != low_row:
                # At a row boundary both rows contribute to the nearest
                # opposing faces, just as in the unindexed predicate.
                values = sorted([*values, *table.get(high_row, ())])
            j = bisect_left(values, point[axis])
            k = bisect_right(values, point[axis])
            if j == 0 or k == len(values):
                continue
            free_run = values[k] - values[j - 1] - cell_m
            if 1e-9 < free_run < MIN_AERIAL_FREE_RUN_M - 1e-9:
                result[i] = True
                break
    return result


def _narrow_run_crossing(points, arcs, centres, cell_m):
    narrow = _narrow_runs(points, centres, cell_m)
    first = 0
    if narrow[0]:
        outside = np.flatnonzero(~narrow)
        if not len(outside):
            return 0.0  # no exit from the initial narrow run
        first = int(outside[0])
        # Cube faces have constant clearance along contiguous rows; centre
        # distances oscillate and would strand a start at a row boundary.
        clearance = _wall_clearances(
            points[: first + 1],
            centres,
            MIN_AERIAL_FREE_RUN_M + cell_m,
            half_cell_m=cell_m / 2,
        )
        if np.any(clearance[1:] < clearance[:-1] - 1e-9):
            return 0.0  # cannot borrow the exemption to approach either wall
    later = np.flatnonzero(narrow[first:])
    return float(arcs[first + later[0]]) if len(later) else None


def first_narrow_run_crossing(route, cells, *, step_m=0.1):
    """Refuse entry, but allow a non-shrinking initial narrow prefix to exit.

    After the first outside sample, any narrow run (including re-entry into
    the same run) is refused. Shared by scouting, navigate and return home.
    """
    polyline = np.asarray(route, dtype=float)
    centres = cells.snapshot().centres
    if len(polyline) < 2 or not len(centres):
        return None
    points, arcs = _resampled(polyline, step_m)
    return _narrow_run_crossing(points, arcs, centres, cells.cell_m)


def first_wall_crossing(
    route,
    cells: "ObstacleCells",
    *,
    step_m: float = 0.1,
    touch_m: float = WALL_TOUCH_M,
) -> float | None:
    """The arc length along `route` (a polyline) of its first point within
    `touch_m` horizontally of seen cells both at its height and above it (a
    wall, not a floor or ceiling); None if it meets none. A route starting
    within `touch_m` of a wall is out of it only once its wall clearance has
    strictly increased, sample to sample, to beyond `touch_m` (the departure
    rule); one that does not leave so meets the wall at 0.0."""
    polyline = np.asarray([tuple(float(v) for v in p) for p in route], dtype=float)
    centres = cells.snapshot().centres  # one snapshot (review r2 M1)
    if len(polyline) < 2 or not len(centres):
        return None
    points, arcs = _resampled(polyline, step_m)
    # Clearances up to just past touch_m are needed: a departure is judged
    # by how they grow inside it.
    clearance = _wall_clearances(points, centres, touch_m + step_m)
    touching = clearance <= touch_m
    first = 0
    if touching[0]:
        outside = np.nonzero(~touching)[0]
        if not len(outside):
            return 0.0
        first = int(outside[0])
        if not _departs(points[0], points[1] - points[0], centres, touch_m):
            return 0.0  # along or into the wall it starts beside
        if not np.all(np.diff(clearance[: first + 1]) > _DEPARTURE_GROWTH_M):
            return 0.0  # it meets another on its way out
    narrow = _narrow_run_crossing(points, arcs, centres, cells.cell_m)
    later = np.nonzero(touching[first:])[0]
    crossings = [] if narrow is None else [narrow]
    if len(later):
        crossings.append(arcs[first + later[0]])
    return float(min(crossings)) if crossings else None


def cut_route(waypoints, route, end_arc: float):
    """`waypoints` (EGO goals on `route`) ended at the route's point
    `end_arc` along it: goals at or beyond it dropped, that point the last
    goal. Returns (goals, the route up to that point)."""
    polyline = np.asarray([tuple(float(v) for v in p) for p in route], dtype=float)
    lengths = np.linalg.norm(np.diff(polyline, axis=0), axis=1)
    arcs = np.concatenate([[0.0], np.cumsum(lengths)])
    end_arc = min(max(0.0, float(end_arc)), float(arcs[-1]))
    j = int(
        np.clip(np.searchsorted(arcs, end_arc, side="right") - 1, 0, len(lengths) - 1)
    )
    t = (end_arc - arcs[j]) / max(float(lengths[j]), _TOLERANCE_M)
    end = tuple(float(v) for v in polyline[j] + t * (polyline[j + 1] - polyline[j]))
    goals = np.asarray([tuple(float(v) for v in p) for p in waypoints], dtype=float)
    positions = _arc_positions(goals, polyline, arcs)
    kept = tuple(
        tuple(float(v) for v in goal)
        for goal, position in zip(goals, positions)
        if position < end_arc - _TOLERANCE_M
    )
    path = tuple(tuple(float(v) for v in p) for p in polyline[: j + 1]) + (end,)
    return kept + (end,), path


def takeoff_space_clear(
    cells: "ObstacleCells",
    x: float,
    y: float,
    ground_z: float,
    height_m: float,
    radius_m: float,
) -> bool:
    """No remembered hit in the space a take-off from (x, y) on ground
    `ground_z` must find clear, as the live check does it
    (landing_ground.space_above_clear): within `radius_m` horizontally,
    over 0.3 m above the ground and up to 0.5 m over the take-off height.
    By the heights the cells' hits have spanned, not their centres (review
    r0 I3: a 0.35 m obstacle's cell, [0.2, 0.4), used to be left out; r1
    M1: nor its latest hit alone): a cell counts if any hit it held could
    have been in the band."""
    snap = cells.snapshot()
    hits, spans = snap.hits, snap.spans
    if not len(hits):
        return True
    near = (np.hypot(hits[:, 0] - x, hits[:, 1] - y) <= radius_m) & (
        spans[:, 1] > ground_z + 0.3
    )
    near &= spans[:, 0] <= ground_z + height_m + 0.5
    return not bool(np.any(near))


# A landing approach keeps the drone's underside this far above obstacles,
# and its top this far below them (vertical only: horizontally it keeps the
# footprint budget, adapters/drone_config, with no margin on top).
APPROACH_MARGIN_M = 0.2


def level_approach_clear(
    points,
    start,
    end_xy,
    radius_m,
    below_m,
    above_m,
) -> bool:
    """No point within `radius_m` horizontally of the straight segment from
    `start` (x, y, z) to `end_xy`, between `below_m` under and `above_m`
    over the start's height: the space a level flight there sweeps.

    The departure rule (lane drone-door): a return already within
    `radius_m` of the start is passed if the flight strictly moves away
    from it from the outset (its distance, convex along the segment, then
    increases throughout) and ends outside `radius_m` of it. This checks
    observed points, not inflated voxels or the simulator's physical
    collision cylinder; nothing unobserved is assumed free.
    """
    if points is None:
        return True
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if not len(points):
        return True
    x, y, z = (float(v) for v in start)
    band = (points[:, 2] >= z - below_m) & (points[:, 2] <= z + above_m)
    candidates = points[band, :2]
    if not len(candidates):
        return True
    a = np.array([x, y])
    ab = np.asarray(end_xy, dtype=float) - a
    length2 = float(ab @ ab)
    t = (
        np.clip(((candidates - a) @ ab) / length2, 0.0, 1.0)
        if length2 > 0.0
        else np.zeros(len(candidates))
    )
    distance = np.linalg.norm(candidates - (a + t[:, None] * ab), axis=1)
    blocked = distance <= radius_m
    start_distance = np.linalg.norm(candidates - a, axis=1)
    end_distance = np.linalg.norm(candidates - (a + ab), axis=1)
    leaving = (
        (start_distance <= radius_m)
        & (((candidates - a) @ ab) < 0.0)
        & (end_distance > radius_m)
    )
    return not bool(np.any(blocked & ~leaving))
