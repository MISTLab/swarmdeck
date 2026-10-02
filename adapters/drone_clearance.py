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

from dataclasses import dataclass
import math
import threading

import numpy as np

from adapters.drone_config import (
    ADAPTER_CELL_M,
    DWELL_CLEARANCE_M,
    FOOTPRINT_RADIUS_M,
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
    was added: its conservative height evidence, review r1 M1), `extents`
    (the horizontal box, x and y lowest then highest, of those hits: what a
    carve must hold whole, lane drone-door)."""

    keys: np.ndarray
    centres: np.ndarray
    misses: np.ndarray
    hits: np.ndarray
    spans: np.ndarray
    extents: np.ndarray

    @classmethod
    def of(cls, keys, centres, misses, hits, spans, extents) -> "CellSnapshot":
        arrays = [np.array(a) for a in (keys, centres, misses, hits, spans, extents)]
        for array in arrays:
            array.setflags(write=False)
        return cls(*arrays)


# A cell carved out of the space the drone's body flew through comes back
# once this many separate scans have hit it again (lane drone-door).
READMIT_SCANS = 2
# A carve spans one odometry step at most this long: a longer one is a jump
# (a reset), not a flight.
MAX_CARVE_STEP_M = 1.0


class ObstacleCells:
    """The lidar's hits as 0.2 m cells, cleared by the rays that pass
    through them (adapters/ray_clearing.py): a robot that parks and leaves
    is not a wall for the rest of the flight.

    Traversed space is free (operator ruling after run drone-r7): `carve`
    removes the cells whose stored hit lies in the space the drone's
    physical body swept between two of its own odometry poses, and hides
    their key until READMIT_SCANS separate scans have hit it again, so a
    real obstacle that moves in (a peer, a closing door) still appears. In
    drone-r7 returns smeared into the free gateway during a high-attitude
    pass wrapped the drone's later hover point."""

    def __init__(
        self,
        cell_m: float = ADAPTER_CELL_M,
        radius_m: float = 20.0,
        height_m: float = 10.0,
    ) -> None:
        self.cell_m = cell_m
        self.radius_m = radius_m
        self.height_m = height_m
        # Writers (scans, carves) may run on different threads.
        self._write_lock = threading.Lock()
        # Carved keys (sorted) and the scans that hit each since its carve.
        self._carved = np.zeros(0, dtype=np.int64)
        self._carved_hits = np.zeros(0, dtype=np.int64)
        self.cells_carved = 0
        self.cells_readmitted = 0
        self._state = CellSnapshot.of(
            np.zeros(0, dtype=np.int64),
            np.zeros((0, 3)),
            np.zeros(0, dtype=np.int64),
            np.zeros((0, 3)),
            np.zeros((0, 2)),
            np.zeros((0, 4)),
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

    def carve(self, start, end, radius_m: float, half_height_m: float) -> int:
        """Remove the cells every hit of which lies within `radius_m`
        horizontally of the drone's body flown from `start` to `end` (its
        odometry positions, base_link at the body's centre) and within
        `half_height_m` of the heights it flew at; hide their keys until
        re-observed (READMIT_SCANS). A cell that also held a hit outside the
        body keeps it all: nothing beyond the body is ever carved. Returns
        how many it removed. A step longer than MAX_CARVE_STEP_M carves
        nothing."""
        a = np.asarray([float(v) for v in start], dtype=float)
        b = np.asarray([float(v) for v in end], dtype=float)
        if (
            not (np.all(np.isfinite(a)) and np.all(np.isfinite(b)))
            or float(np.linalg.norm(b - a)) > MAX_CARVE_STEP_M
            or not radius_m > 0.0
        ):
            return 0
        with self._write_lock:
            state = self._state
            hits = state.hits
            if not len(hits):
                return 0
            low = np.minimum(a, b) - (radius_m, radius_m, half_height_m)
            high = np.maximum(a, b) + (radius_m, radius_m, half_height_m)
            box = state.extents
            inside = (
                (box[:, 0] >= low[0])
                & (box[:, 1] >= low[1])
                & (box[:, 2] <= high[0])
                & (box[:, 3] <= high[1])
                & (state.spans[:, 0] >= low[2])
                & (state.spans[:, 1] <= high[2])
            )
            index = np.nonzero(inside)[0]
            if not len(index):
                return 0
            ab = b[:2] - a[:2]
            length2 = float(ab @ ab)
            # The horizontal reach of the swept body is convex: a box whose
            # four corners lie in it lies in it whole.
            whole = np.ones(len(index), dtype=bool)
            for cx, cy in ((0, 1), (0, 3), (2, 1), (2, 3)):
                rel = np.column_stack([box[index, cx], box[index, cy]]) - a[:2]
                t = np.clip(rel @ ab / length2, 0.0, 1.0) if length2 > 0.0 else 0.0
                whole &= np.linalg.norm(rel - np.outer(t, ab), axis=1) <= radius_m
            index = index[whole]
            if not len(index):
                return 0
            keep = np.ones(len(state.keys), dtype=bool)
            keep[index] = False
            carved = state.keys[index]
            self._carved, self._carved_hits = self._merge_carved(carved)
            self._state = CellSnapshot.of(
                state.keys[keep],
                state.centres[keep],
                state.misses[keep],
                state.hits[keep],
                state.spans[keep],
                state.extents[keep],
            )
            self.cells_carved += len(carved)
            return len(carved)

    def _merge_carved(self, keys):
        """The carved keys with `keys` added (or carved again: their count
        of scans since restarts at zero)."""
        old = ~_member(np.sort(keys), self._carved)
        merged = np.concatenate([self._carved[old], keys])
        counts = np.concatenate(
            [self._carved_hits[old], np.zeros(len(keys), dtype=np.int64)]
        )
        order = np.argsort(merged, kind="stable")
        return merged[order], counts[order]

    def add_points(self, points, sensor, rays=None) -> None:
        """Remember `points` (lidar hits, odometry frame) seen from
        `sensor`; count a miss for every remembered cell whose hit their
        rays pass (`rays`, cast_rays of the same points and sensor, cast
        here when not given), and clear those at RAY_MISSES_TO_CLEAR; forget
        cells more than radius_m from `sensor` horizontally or height_m
        vertically. Hits in a carved cell count towards its re-admission
        and are kept only once it is re-admitted."""
        with self._write_lock:
            self._add_points(points, sensor, rays)

    def _add_points(self, points, sensor, rays) -> None:
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.all(np.isfinite(points), axis=1)]
        state = self._state
        keys, misses, stored = state.keys, state.misses, state.hits
        spans, extents = state.spans, state.extents
        if points.size:
            point_keys = self._encode(self._cells_of(points))
            order = np.argsort(point_keys, kind="stable")
            sorted_keys = point_keys[order]
            last = np.concatenate([sorted_keys[1:] != sorted_keys[:-1], [True]])
            hits, hit_points = sorted_keys[last], points[order][last]
            starts = np.nonzero(
                np.concatenate([[True], sorted_keys[1:] != sorted_keys[:-1]])
            )[0]
            ordered = points[order]
            heights = ordered[:, 2]
            hit_spans = np.column_stack(
                [
                    np.minimum.reduceat(heights, starts),
                    np.maximum.reduceat(heights, starts),
                ]
            )
            hit_extents = np.column_stack(
                [
                    np.minimum.reduceat(ordered[:, 0], starts),
                    np.minimum.reduceat(ordered[:, 1], starts),
                    np.maximum.reduceat(ordered[:, 0], starts),
                    np.maximum.reduceat(ordered[:, 1], starts),
                ]
            )
            if len(self._carved):
                hidden = self._readmit(hits)
                hits, hit_points = hits[~hidden], hit_points[~hidden]
                hit_spans = hit_spans[~hidden]
                hit_extents = hit_extents[~hidden]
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
            extents = extents.copy()
            extents[refreshed, :2] = np.minimum(
                extents[refreshed, :2], hit_extents[index, :2]
            )
            extents[refreshed, 2:] = np.maximum(
                extents[refreshed, 2:], hit_extents[index, 2:]
            )
            cleared = misses >= RAY_MISSES_TO_CLEAR
            keys, misses = keys[~cleared], misses[~cleared]
            stored, spans = stored[~cleared], spans[~cleared]
            extents = extents[~cleared]
            new = ~_member(keys, hits)
            keys = np.concatenate([keys, hits[new]])
            misses = np.concatenate([misses, np.zeros(int(new.sum()), dtype=np.int64)])
            stored = np.vstack([stored, hit_points[new]])
            spans = np.vstack([spans, hit_spans[new]])
            extents = np.vstack([extents, hit_extents[new]])
            order = np.argsort(keys)
            keys, misses = keys[order], misses[order]
            stored, spans, extents = stored[order], spans[order], extents[order]
        centres = self._decode(keys)
        sx, sy, sz = (float(v) for v in sensor)
        keep = (np.hypot(centres[:, 0] - sx, centres[:, 1] - sy) <= self.radius_m) & (
            np.abs(centres[:, 2] - sz) <= self.height_m
        )
        if len(self._carved):
            carved = self._decode(self._carved)
            near = (np.hypot(carved[:, 0] - sx, carved[:, 1] - sy) <= self.radius_m) & (
                np.abs(carved[:, 2] - sz) <= self.height_m
            )
            self._carved = self._carved[near]
            self._carved_hits = self._carved_hits[near]
        # Published in one assignment: a reader sees the old or the new
        # snapshot, never a mix.
        self._state = CellSnapshot.of(
            keys[keep],
            centres[keep],
            misses[keep],
            stored[keep],
            spans[keep],
            extents[keep],
        )

    def _readmit(self, hits: np.ndarray) -> np.ndarray:
        """Count this scan's hit keys (sorted, unique) against the carved
        ones; re-admit those now hit READMIT_SCANS times. Returns which of
        `hits` stay hidden."""
        at = np.minimum(np.searchsorted(self._carved, hits), len(self._carved) - 1)
        carved = self._carved[at] == hits
        counts = self._carved_hits.copy()
        counts[at[carved]] += 1
        back = counts >= READMIT_SCANS
        self.cells_readmitted += int(np.count_nonzero(back))
        hidden = carved & ~back[at]
        self._carved, self._carved_hits = self._carved[~back], counts[~back]
        return hidden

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


def _wall_clearances(points: np.ndarray, centres: np.ndarray, reach_m: float):
    """Per point, how far it is from a wall: the larger of its horizontal
    distances to the nearest cell at its height (within WALL_LEVEL_M) and to
    the nearest above it (up to WALL_ABOVE_M), cells gathered within
    `reach_m` of the points; inf with none. A point is within `touch_m` of a
    wall exactly when this is."""
    low = points.min(axis=0) - (reach_m, reach_m, WALL_LEVEL_M)
    high = points.max(axis=0) + (reach_m, reach_m, WALL_ABOVE_M)
    near = centres[np.all((centres >= low) & (centres <= high), axis=1)]
    level = _clearances(points, near, WALL_LEVEL_M)
    half = (WALL_ABOVE_M - WALL_LEVEL_M) / 2.0
    lifted = points + (0.0, 0.0, WALL_LEVEL_M + half)
    above = _clearances(lifted, near, half)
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
    later = np.nonzero(touching[first:])[0]
    return float(arcs[first + later[0]]) if len(later) else None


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
