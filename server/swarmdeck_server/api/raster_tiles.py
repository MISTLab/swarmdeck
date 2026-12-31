"""Additive, tiled 2D raster aggregates (design 2.7).

A contribution is what one submap adds to a raster: per 64 x 64-cell tile,
the count of points in each (cell, 1 cm height bin) and the count of ray
sweeps over each cell. Contributions add and subtract exactly, so a moved or
replaced submap is corrected by subtracting what it added and adding it
again, and only the tiles it touches are re-classified.

Keys are packed collision-free and non-negative:
``key = cell_in_tile * 65536 + (zbin + 32768)`` with ``cell_in_tile`` in
[0, 4096) for negative coordinates too (``floor_divide`` rounds toward -inf)
and ``zbin = floor(z / 0.01)`` in [-32768, 32767]. Points outside that height
range are dropped and counted, never clamped.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ..mapsvc.keyframe_raster import (
    DEFAULT_CELL_M,
    DEFAULT_MARGIN_M,
    GROUND_PERCENTILE,
    MAX_CELLS,
    OBSTACLE_MAX_M,
    OBSTACLE_MIN_M,
    swept_free_cells,
)

TILE = 64
TILE_CELLS = TILE * TILE
ZBIN_M = 0.01
Z_OFFSET = 32768
Z_RANGE = 65536
UNKNOWN, FREE, OCCUPIED = -1, 0, 100
CEILING_ABOVE_ORIGIN_M = 0.8
RAY_DOMINANCE_MIN_SWEEPS = 4
RAY_DOMINANCE_OBS_RATIO = 0.5


@dataclass
class TileCounts:
    """One tile of an aggregate: sorted unique keys and cells, with counts."""

    keys: np.ndarray  # int64, sorted: cell_in_tile * 65536 + zoff
    counts: np.ndarray  # int64
    rays: np.ndarray  # int64, sorted cell_in_tile
    ray_counts: np.ndarray  # int64

    @property
    def empty(self) -> bool:
        return len(self.keys) == 0 and len(self.rays) == 0


@dataclass
class Contribution:
    """What one submap adds to a raster, per tile."""

    tiles: dict = field(default_factory=dict)  # (tile_row, tile_col) -> TileCounts
    points: int = 0
    dropped: int = 0


def _tile_split(rows: np.ndarray, cols: np.ndarray):
    """Tile coordinates and in-tile cell index of global cells."""
    tile_rows = np.floor_divide(rows, TILE)
    tile_cols = np.floor_divide(cols, TILE)
    cell = (rows - TILE * tile_rows) * TILE + (cols - TILE * tile_cols)
    return tile_rows, tile_cols, cell


def _group(tile_rows, tile_cols, values):
    """``{tile: (unique values, counts)}``, one sort for every tile."""
    if len(values) == 0:
        return {}
    packed = (tile_rows.astype(np.int64) << np.int64(32)) ^ (
        tile_cols.astype(np.int64) & np.int64(0xFFFFFFFF)
    )
    tiles, inverse = np.unique(packed, return_inverse=True)
    combined = inverse.astype(np.int64) * np.int64(1 << 31) + values
    unique, counts = np.unique(combined, return_counts=True)
    owner = unique >> np.int64(31)
    local = unique & np.int64((1 << 31) - 1)
    starts = np.flatnonzero(np.diff(owner, prepend=-1))
    ends = np.append(starts[1:], len(unique))
    result = {}
    for start, end in zip(starts.tolist(), ends.tolist()):
        tile = int(tiles[owner[start]])
        row, col = tile >> 32, tile & 0xFFFFFFFF
        if col >= 1 << 31:
            col -= 1 << 32
        result[(row, col)] = (local[start:end], counts[start:end].astype(np.int64))
    return result


def pack_points(points: np.ndarray):
    """Tile rows, tile cols and keys of ``points`` (N x 3), and the dropped count."""
    rows = np.floor(points[:, 1] / DEFAULT_CELL_M).astype(np.int64)
    cols = np.floor(points[:, 0] / DEFAULT_CELL_M).astype(np.int64)
    zoff = np.floor(points[:, 2] / ZBIN_M).astype(np.int64) + Z_OFFSET
    keep = (zoff >= 0) & (zoff < Z_RANGE)
    dropped = int(len(points) - keep.sum())
    tile_rows, tile_cols, cell = _tile_split(rows[keep], cols[keep])
    return tile_rows, tile_cols, cell * Z_RANGE + zoff[keep], dropped


def unpack_key(tile_row: int, tile_col: int, key: np.ndarray):
    """``(row, col, zbin)`` of packed keys: the inverse of ``pack_points``."""
    cell, zoff = np.divmod(key, Z_RANGE)
    row = tile_row * TILE + cell // TILE
    col = tile_col * TILE + cell % TILE
    return row, col, zoff - Z_OFFSET


_EMPTY = np.zeros(0, dtype=np.int64)


def contribution(points: np.ndarray, origins: np.ndarray, spans: np.ndarray):
    """One submap's contribution from its points and rays in the raster frame."""
    result = Contribution(points=int(len(points)))
    if not len(points):
        return result
    packed_points = points
    if len(origins) > 0 and len(spans) > 0:
        keep = np.ones(len(points), dtype=bool)
        for k in range(len(origins)):
            start, end = int(spans[k, 0]), int(spans[k, 1])
            if end > start:
                keep[start:end] = (
                    points[start:end, 2]
                    <= float(origins[k, 2]) + CEILING_ABOVE_ORIGIN_M
                )
        packed_points = points[keep]
    if len(packed_points):
        tile_rows, tile_cols, keys, result.dropped = pack_points(packed_points)
        counted = _group(tile_rows, tile_cols, keys)
    else:
        counted = {}
        result.dropped = 0
    cell = DEFAULT_CELL_M
    low = points[:, :2].min(axis=0) - DEFAULT_MARGIN_M
    high = points[:, :2].max(axis=0) + DEFAULT_MARGIN_M
    col0, row0 = int(math.floor(low[0] / cell)), int(math.floor(low[1] / cell))
    width = int(math.ceil((high[0] - col0 * cell) / cell)) + 1
    height = int(math.ceil((high[1] - row0 * cell) / cell)) + 1
    if width * height > MAX_CELLS:
        raise ValueError("submap extent exceeds raster cell budget")
    swept = swept_free_cells(
        points,
        origins,
        spans,
        origin_x=col0 * cell,
        origin_y=row0 * cell,
        cell=cell,
        width=width,
        height=height,
    )
    rows, cols = np.nonzero(swept.reshape(height, width))
    ray_rows, ray_cols, ray_cells = _tile_split(
        rows.astype(np.int64) + row0, cols.astype(np.int64) + col0
    )
    rays = _group(ray_rows, ray_cols, ray_cells)
    for tile in counted.keys() | rays.keys():
        tile_keys, tile_counts = counted.get(tile, (_EMPTY, _EMPTY))
        tile_rays, tile_ray_counts = rays.get(tile, (_EMPTY, _EMPTY))
        result.tiles[tile] = TileCounts(
            tile_keys, tile_counts, tile_rays, tile_ray_counts
        )
    return result


def _merge(keys_a, counts_a, keys_b, counts_b, sign=1):
    if not len(keys_b):
        return keys_a, counts_a
    if not len(keys_a) and sign > 0:
        return keys_b, counts_b
    keys = np.concatenate((keys_a, keys_b))
    counts = np.concatenate((counts_a, sign * counts_b))
    unique, inverse = np.unique(keys, return_inverse=True)
    summed = np.bincount(inverse, weights=counts, minlength=len(unique))
    summed = np.rint(summed).astype(np.int64)
    if (summed < 0).any():
        raise ValueError("raster subtraction removed more than was added")
    keep = summed != 0
    return unique[keep], summed[keep]


def merge_tiles(a: TileCounts | None, b: TileCounts, sign: int = 1):
    """``a + sign * b``; ``None`` when nothing is left."""
    if a is None:
        if sign < 0:
            raise ValueError("raster subtraction from an empty tile")
        return b
    keys, counts = _merge(a.keys, a.counts, b.keys, b.counts, sign)
    rays, ray_counts = _merge(a.rays, a.ray_counts, b.rays, b.ray_counts, sign)
    merged = TileCounts(keys, counts, rays, ray_counts)
    return None if merged.empty else merged


class Aggregate:
    """The sum of contributions, per tile, with the tiles changed since read.

    ``entries`` counts the (cell, height bin) and ray-cell entries it holds:
    what its memory is proportional to, whatever the raw points behind it.
    """

    def __init__(self):
        self.tiles: dict = {}
        self.dirty: set = set()
        self.entries = 0

    def add(self, item: Contribution, sign: int = 1) -> None:
        for key, counts in item.tiles.items():
            previous = self.tiles.get(key)
            merged = merge_tiles(previous, counts, sign)
            self.entries -= _size(previous)
            if merged is None:
                self.tiles.pop(key, None)
            else:
                self.tiles[key] = merged
                self.entries += _size(merged)
            self.dirty.add(key)

    def take_dirty(self) -> set:
        dirty, self.dirty = self.dirty, set()
        return dirty


def _size(tile: TileCounts | None) -> int:
    return 0 if tile is None else len(tile.keys) + len(tile.rays)


def sum_tiles(parts) -> TileCounts | None:
    """The per-tile sum of several aggregates' tiles."""
    total = None
    for part in parts:
        if part is not None:
            total = merge_tiles(total, part)
    return total


def classify(tile: TileCounts | None) -> np.ndarray:
    """The 64 x 64 occupancy block of one tile, as ``rasterize_points`` rules it.

    Per cell: the ground is the ``GROUND_PERCENTILE`` height (interpolated by
    rank), a bin within ``[ground + OBSTACLE_MIN_M, ground + OBSTACLE_MAX_M]``
    makes it occupied, points otherwise make it free, and so does a ray sweep.
    Heights are bin centres, so the rule holds within one 1 cm bin.
    """
    grid = np.full(TILE_CELLS, UNKNOWN, dtype=np.int8)
    if tile is None:
        return grid.reshape(TILE, TILE)
    ray_map = np.zeros(TILE_CELLS, dtype=np.int64)
    if len(tile.rays):
        grid[tile.rays] = FREE
        ray_map[tile.rays] = tile.ray_counts
    if len(tile.keys):
        cells, zoff = np.divmod(tile.keys, Z_RANGE)
        z = (zoff - Z_OFFSET + 0.5) * ZBIN_M
        counts = tile.counts
        starts = np.flatnonzero(np.diff(cells, prepend=-1))
        totals = np.add.reduceat(counts, starts)
        cumulative = np.cumsum(counts)
        before = cumulative[starts] - counts[starts]
        target = GROUND_PERCENTILE / 100.0 * (totals - 1)
        lower = np.floor(target).astype(np.int64)
        upper = np.minimum(lower + 1, totals - 1)
        low_bin = np.searchsorted(cumulative, before + lower, side="right")
        high_bin = np.searchsorted(cumulative, before + upper, side="right")
        ground = z[low_bin] + (z[high_bin] - z[low_bin]) * (target - lower)
        ground = np.repeat(ground, np.diff(np.append(starts, len(cells))))
        band = (z >= ground + OBSTACLE_MIN_M) & (z <= ground + OBSTACLE_MAX_M)
        obs_counts = np.add.reduceat(np.where(band, counts, 0), starts)
        uniq_cells = cells[starts]
        rc = ray_map[uniq_cells]
        occupied = (obs_counts > 0) & (
            (rc < RAY_DOMINANCE_MIN_SWEEPS)
            | (obs_counts >= RAY_DOMINANCE_OBS_RATIO * rc)
        )
        grid[uniq_cells] = FREE
        grid[uniq_cells[occupied]] = OCCUPIED
    return grid.reshape(TILE, TILE)


class ScopeGrid:
    """A scope's classified tiles, kept sparse, published within ``MAX_CELLS``.

    Only tiles with known cells are held, so memory follows the mapped area,
    not its bounding rectangle: two small maps 20 km apart hold two tiles.
    ``snapshot`` sizes the published grid first and max-pools each tile into
    it (occupied over free over unknown), so it never allocates more than
    ``MAX_CELLS`` cells either.
    """

    MARGIN_CELLS = int(round(DEFAULT_MARGIN_M / DEFAULT_CELL_M))

    def __init__(self):
        self.blocks: dict = {}  # (tile_row, tile_col) -> 64 x 64 int8

    def write(self, tile: tuple[int, int], block: np.ndarray) -> None:
        if (block != UNKNOWN).any():
            self.blocks[tile] = block
        else:
            self.blocks.pop(tile, None)

    def snapshot(self):
        """``(GridMeta, cells, coarsened)``: the known tiles plus a 1 m margin."""
        from ..mapsvc.grid_meta import GridMeta

        if not self.blocks:
            raise ValueError("no finite points to rasterize")
        rows = [row for row, _ in self.blocks]
        cols = [col for _, col in self.blocks]
        m = self.MARGIN_CELLS
        low_row, low_col = min(rows) * TILE - m, min(cols) * TILE - m
        height = (max(rows) + 1) * TILE + m - low_row
        width = (max(cols) + 1) * TILE + m - low_col
        factor, coarsened = 1, 0
        while -(-height // factor) * -(-width // factor) > MAX_CELLS:
            factor, coarsened = factor * 2, coarsened + 1
        cells = np.full(
            (-(-height // factor), -(-width // factor)), UNKNOWN, dtype=np.int8
        )
        for (row, col), block in self.blocks.items():
            top, left = row * TILE - low_row, col * TILE - low_col
            if factor == 1:
                cells[top : top + TILE, left : left + TILE] = block
                continue
            # Max-pool the tile's cells into the coarse cells they fall in.
            r = (top + np.arange(TILE)) // factor
            c = (left + np.arange(TILE)) // factor
            np.maximum.at(cells, (r[:, None], c[None, :]), block)
        resolution = DEFAULT_CELL_M * factor
        meta = GridMeta(
            resolution,
            cells.shape[1],
            cells.shape[0],
            low_col * DEFAULT_CELL_M,
            low_row * DEFAULT_CELL_M,
        )
        return meta, cells, coarsened
