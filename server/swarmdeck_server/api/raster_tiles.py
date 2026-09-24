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
    tile_rows, tile_cols, keys, result.dropped = pack_points(points)
    counted = _group(tile_rows, tile_cols, keys)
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
    """The sum of contributions, per tile, with the tiles changed since read."""

    def __init__(self):
        self.tiles: dict = {}
        self.dirty: set = set()

    @property
    def entries(self) -> int:
        return sum(len(tile.keys) for tile in self.tiles.values())

    def add(self, item: Contribution, sign: int = 1) -> None:
        for key, counts in item.tiles.items():
            merged = merge_tiles(self.tiles.get(key), counts, sign)
            if merged is None:
                self.tiles.pop(key, None)
            else:
                self.tiles[key] = merged
            self.dirty.add(key)

    def take_dirty(self) -> set:
        dirty, self.dirty = self.dirty, set()
        return dirty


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
    if len(tile.rays):
        grid[tile.rays] = FREE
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
        occupied = np.logical_or.reduceat(band, starts)
        grid[cells[starts]] = FREE
        grid[cells[starts][occupied]] = OCCUPIED
    return grid.reshape(TILE, TILE)


class ScopeGrid:
    """A scope's persistent occupancy grid, written one classified tile at a time."""

    MARGIN_CELLS = int(round(DEFAULT_MARGIN_M / DEFAULT_CELL_M))

    def __init__(self):
        self.blocks: set = set()  # tiles holding known cells
        self.grid = np.zeros((0, 0), dtype=np.int8)
        self.row0 = self.col0 = 0  # tile coordinates of grid[0, 0]

    def _ensure(self, row: int, col: int) -> None:
        rows, cols = (size // TILE for size in self.grid.shape)
        inside_rows = self.row0 <= row < self.row0 + rows
        if rows and inside_rows and self.col0 <= col < self.col0 + cols:
            return
        if not rows:
            low_r, high_r, low_c, high_c = row, row + 1, col, col + 1
        else:
            low_r, high_r = min(row, self.row0), max(row + 1, self.row0 + rows)
            low_c, high_c = min(col, self.col0), max(col + 1, self.col0 + cols)
            # Grow a side by half again when it grows, amortising the copies.
            low_r -= rows // 2 if low_r < self.row0 else 0
            high_r += rows // 2 if high_r > self.row0 + rows else 0
            low_c -= cols // 2 if low_c < self.col0 else 0
            high_c += cols // 2 if high_c > self.col0 + cols else 0
        grid = np.full(
            ((high_r - low_r) * TILE, (high_c - low_c) * TILE), UNKNOWN, np.int8
        )
        if rows:
            r, c = (self.row0 - low_r) * TILE, (self.col0 - low_c) * TILE
            grid[r : r + rows * TILE, c : c + cols * TILE] = self.grid
        self.grid, self.row0, self.col0 = grid, low_r, low_c

    def write(self, tile: tuple[int, int], block: np.ndarray) -> None:
        row, col = tile
        known = bool((block != UNKNOWN).any())
        if not known and tile not in self.blocks:
            return
        self._ensure(row, col)
        r, c = (row - self.row0) * TILE, (col - self.col0) * TILE
        self.grid[r : r + TILE, c : c + TILE] = block
        if known:
            self.blocks.add(tile)
        else:
            self.blocks.discard(tile)

    def snapshot(self):
        """``(GridMeta, cells)``: the known tiles plus a 1 m margin, copied.

        Past ``MAX_CELLS`` the grid is max-pooled 2 x 2 (occupied over free
        over unknown), doubling the resolution, as the old raster coarsened.
        """
        from ..mapsvc.grid_meta import GridMeta

        if not self.blocks:
            raise ValueError("no finite points to rasterize")
        rows = [row for row, _ in self.blocks]
        cols = [col for _, col in self.blocks]
        r0, r1 = (min(rows) - self.row0) * TILE, (max(rows) + 1 - self.row0) * TILE
        c0, c1 = (min(cols) - self.col0) * TILE, (max(cols) + 1 - self.col0) * TILE
        m = self.MARGIN_CELLS
        cells = np.pad(self.grid[r0:r1, c0:c1], m, constant_values=UNKNOWN)
        resolution = DEFAULT_CELL_M
        origin_x = (min(cols) * TILE - m) * DEFAULT_CELL_M
        origin_y = (min(rows) * TILE - m) * DEFAULT_CELL_M
        coarsened = 0
        while cells.size > MAX_CELLS:
            h, w = cells.shape
            cells = np.pad(cells, ((0, h % 2), (0, w % 2)), constant_values=UNKNOWN)
            cells = cells.reshape(cells.shape[0] // 2, 2, cells.shape[1] // 2, 2)
            cells = cells.max(axis=(1, 3))
            resolution *= 2.0
            coarsened += 1
        meta = GridMeta(resolution, cells.shape[1], cells.shape[0], origin_x, origin_y)
        return meta, np.ascontiguousarray(cells), coarsened
