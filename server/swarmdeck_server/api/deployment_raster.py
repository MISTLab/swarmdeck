"""Keep the deployment-frame 2D raster beside replicated 3D products.

The Global 3D view renders replicated keyframes directly. This module rasterizes
the same geometry for the 2D dashboard and stores it in the optimized-map
store: a verified component as ``component:<id>``, or the deployment composite
as ``deployment:<session>``. Both interfaces therefore show the same product.

Lifecycle: ``deployment_raster_loop`` calls ``tick`` every 3 s. Registry and
map-service placements are read on the event loop; everything else runs in a
worker thread, and each published raster's PNG is encoded there too.

Per robot, the raster keeps additive tiled aggregates (``raster_tiles``) of
that robot's own submaps in its live component: one in the component frame
(``robot:<id>`` and a verified merge ``component:<id>``) and, for a
deployment-composite member, one placed in the world frame
(``deployment:<session>``). A tick reads each robot's owner stream from the
replica index since its own cursor, so it visits only the submaps that
changed: new or replaced geometry is added (the old contribution subtracted
from chunks the raster keeps pinned), and a transform that moved a submap by
a cell or more marks it stale. A robot's stale submaps are corrected at most
once per ``CORRECTION_PERIOD_S`` (all of that robot rebuilt past half), and
the report exposes the stale count and oldest age per scope. Only dirty tiles
are re-classified, into each scope's persistent grid.

Budgets: a robot's declared points are bounded by ``max_points``, a scope's
output by ``MAX_CELLS`` (max-pooled beyond it), decoded chunks by the LRU
byte budget; no point product is retained, only per-(cell, 1 cm bin) counts.
"""

from __future__ import annotations

import asyncio
import logging
import math
import os
import time
from collections import OrderedDict
from dataclasses import dataclass
from threading import Lock
from typing import Any, Mapping

import numpy as np

from autonomy.mapping import decode_chunk_points
from ..mapsvc.grid_meta import GridMeta
from ..mapsvc import output
from ..mapsvc.keyframe_raster import composite_world_points
from . import map_routes
from . import raster_tiles
from . import replica_views
from .replica_index import index_for
from .replica_stream import displacement_bound

log = logging.getLogger(__name__)

REFRESH_INTERVAL_S = 3.0
# Observation lag (``DeploymentRasterRefresher._observation_lag``) is logged
# every this many seconds, and at once when the robots with stale submaps
# change, so a robot drawn outside its map (run 9, Q5) can be timed from the
# server log. A parked robot adds no keyframes, so a growing lag alone is no
# fault and is never a warning.
LAG_LOG_PERIOD_S = 30.0
MAX_POINTS = 8_000_000
CACHE_BYTES = 256 * 1024 * 1024
# A placement change smaller than this moves no mapped point by more than it:
# a translation directly, a yaw change by |yaw delta| times the distance of
# the farthest mapped point from the rotation centre (`_pose_delta_exceeds`).
POSE_REBUILD_TRANSLATION_M = 0.05


class _ChunkCache:
    """Decoded chunk points by hash, evicting least recently used past a budget."""

    def __init__(self, max_bytes: int):
        self.max_bytes = max_bytes
        self.used = 0
        self._entries: OrderedDict[str, np.ndarray] = OrderedDict()
        self._lock = Lock()

    def get(self, digest: str) -> np.ndarray | None:
        with self._lock:
            points = self._entries.get(digest)
            if points is not None:
                self._entries.move_to_end(digest)
            return points

    def put(self, digest: str, points: np.ndarray) -> None:
        with self._lock:
            previous = self._entries.pop(digest, None)
            if previous is not None:
                self.used -= previous.nbytes
            self._entries[digest] = points
            self.used += points.nbytes
            while self.used > self.max_bytes and len(self._entries) > 1:
                _, evicted = self._entries.popitem(last=False)
                self.used -= evicted.nbytes

    def clear(self) -> None:
        with self._lock:
            self._entries.clear()
            self.used = 0


def se2_of(matrix: Any) -> dict[str, float]:
    """The ``(x, y, yaw)`` the 2D map expects from a planar SE(3) placement."""
    rows = np.asarray(matrix, dtype=np.float64)
    return {
        "x": float(rows[0, 3]),
        "y": float(rows[1, 3]),
        "yaw": float(math.atan2(rows[1, 0], rows[0, 0])),
    }


def active_session_id() -> str | None:
    return os.environ.get("SWARMDECK_MISSION_ID") or None


def component_frames(session_id: str | None) -> dict[str, tuple[str, Any]]:
    """Each robot's live component and its navigation frame in that component."""
    if not session_id:
        return {}
    frames: dict[str, tuple[str, Any]] = {}
    for robot in list(replica_views.registry.robots.values()):
        live = robot.live_mapping
        if live is None or live["mission_id"] != session_id:
            continue
        try:
            transform = replica_views.validate_se3(
                live["T_component_navigation"], "T_component_navigation"
            )
        except (KeyError, TypeError, ValueError):
            continue
        frames[robot.robot_id] = (str(live["component_id"]), transform)
    return frames


def robot_clocks() -> dict[str, tuple[int, float]]:
    """Each robot's last reported node clock and how old that report is.

    ``clock_ns`` is the adapter's ROS node clock (simulation time under
    ``use_sim_time``), the clock its keyframes' ``observed_at_ns`` is in.
    """
    clocks: dict[str, tuple[int, float]] = {}
    now = time.monotonic()
    for robot in list(replica_views.registry.robots.values()):
        clock = getattr(robot, "clock_ns", None)
        if type(clock) is int:
            clocks[robot.robot_id] = (clock, max(0.0, now - robot.clock_received_at))
    return clocks


def verified_component(catalogue, session_id: str) -> str | None:
    """The largest component two or more robots publish, or None.

    A component with several publishers is a verified inter-robot merge: the
    Global 3D view prefers it, and so does the 2D raster.
    """
    best: tuple[int, int, str] | None = None
    for (session, component_id), sources in catalogue.groups.items():
        if session != session_id or replica_views.is_deployment_component(component_id):
            continue
        robots = {source["robot_id"] for source in sources}
        if len(robots) < 2:
            continue
        rank = (len(robots), len(sources), component_id)
        if best is None or rank > best:
            best = rank
    return None if best is None else best[2]


def _compose(world_T, T) -> tuple:
    """``world_T @ T`` in float64, as a nested tuple."""
    product = np.asarray(world_T, dtype=np.float64) @ np.asarray(T, dtype=np.float64)
    return tuple(tuple(float(v) for v in row) for row in product)


RASTER_POSE_TOLERANCE_M = 0.2
CORRECTION_PERIOD_S = 10.0
# A robot with more than this share of stale submaps (a loop closure) is
# rebuilt from its current geometry instead of corrected submap by submap.
REBUILD_STALE_SHARE = 0.5
PIN_HOLDER = "deployment-raster"


class _MissingChunk(Exception):
    """A chunk a contribution was built from can no longer be read."""

    def __init__(self, placement: int):
        super().__init__(placement)
        self.placement = placement


@dataclass
class _Slot:
    """What the raster added for one submap: enough to subtract it again."""

    value: Mapping[str, Any]
    built_T: Any  # the T_component_submap it was rasterised with
    latest_T: Any  # the stream's published T, which a correction applies
    radius: float
    digests: tuple  # the chunks it read; they stay pinned until subtracted
    placement: int
    stale_since: float | None = None


class _StreamRaster:
    """One replica stream followed, with its own cursor, into additive tiles.

    A robot's owner stream (``robot:<id>``) and a verified merge's group
    stream are drawn in their component frame; the deployment composite
    stream is placed in the world, one aggregate per placement, so moving
    one member's placement rebuilds that member only. The fleet scopes read
    the same streams the 3D view does, so 2D and 3D hold the same submaps.
    """

    def __init__(self, key: tuple, epoch: str, world: bool):
        self.key, self.epoch, self.world = key, epoch, world
        self.cursor = 0
        self.slots: dict[int, _Slot] = {}
        self.aggregates: dict[int, raster_tiles.Aggregate] = {}
        self.placements: dict[int, Mapping[str, Any]] = {}  # as built
        self.last_correction: dict[int, float] = {}
        self.dropped: set = set()  # tiles of dropped aggregates, not yet read

    def part(self, placement: int) -> int:
        return placement if self.world else 0

    def transform(self, placement: int, T):
        if not self.world:
            return T
        return _compose(self.placements[placement]["T_world_component"], T)

    def aggregate(self, placement: int) -> raster_tiles.Aggregate:
        return self.aggregates.setdefault(
            self.part(placement), raster_tiles.Aggregate()
        )

    @property
    def entries(self) -> int:
        return sum(aggregate.entries for aggregate in self.aggregates.values())

    def take_dirty(self) -> set:
        tiles, self.dropped = self.dropped, set()
        for aggregate in self.aggregates.values():
            tiles |= aggregate.take_dirty()
        return tiles

    def stale(self, now: float) -> tuple[int, float | None]:
        ages = [now - s.stale_since for s in self.slots.values() if s.stale_since]
        return len(ages), (max(ages) if ages else None)


class DeploymentRasterRefresher:
    """Tiled aggregates per followed stream; a change costs what it touches.

    Each scope follows one replica stream from the index with its own cursor:
    ``robot:<id>`` that robot's owner stream, a verified merge its group
    stream, the deployment composite the composite stream (the 3D view's).
    A tick visits only the submaps that changed. A new or replaced submap is
    added (its old contribution subtracted, from chunks the raster keeps
    pinned); a transform that moved a submap by a cell or more marks it
    stale, and stale submaps are corrected at most every
    ``CORRECTION_PERIOD_S`` per robot. Scopes re-classify only dirty tiles.
    """

    def __init__(
        self,
        *,
        max_points: int = MAX_POINTS,
        cache_bytes: int = CACHE_BYTES,
        clock=time.monotonic,
    ):
        # Bounds a scope's aggregate entries (cell height bins and ray
        # cells), and any one submap's declared points.
        self.max_points = max_points
        self.chunks = _ChunkCache(cache_bytes)
        self.clock = clock
        self.failed: tuple[str, str] | None = None
        self.streams: dict[str, _StreamRaster] = {}
        self.grids: dict[str, raster_tiles.ScopeGrid] = {}
        self.pending: dict[str, set] = {}
        self.headers: dict[str, tuple] = {}
        self.session: str | None = None
        self.generation: int | None = None
        self.pins: dict[str, int] = {}
        self._pin, self._unpin = set(), set()
        # The world extent of the last composite raster; the lever arm a
        # placement's yaw change is measured with.
        self._composite_meta: GridMeta | None = None
        self.counters = self._zero_counters()
        self._lag_logged_at = -math.inf
        self._lag_logged_stale: frozenset = frozenset()

    @staticmethod
    def _zero_counters() -> dict[str, int]:
        return dict.fromkeys(
            (
                "contributions",
                "chunk_reads",
                "points",
                "missing_chunks",
                "out_of_range_points",
                "corrected",
                "rebuilt",
                "rebuilt_missing_chunk",
            ),
            0,
        )

    def reset(self) -> None:
        self._release_all()
        self.failed = None
        self.grids.clear()
        self.pending.clear()
        self.headers.clear()
        self._composite_meta = None
        self.chunks.clear()

    def _release_all(self) -> None:
        for scope in list(self.streams):
            self._drop_stream(scope)
        self.pending.clear()
        self._flush_pins()

    @staticmethod
    def _pose_delta_exceeds(
        a: Mapping[str, Any], b: Mapping[str, Any], extent: GridMeta | None
    ) -> bool:
        """Whether moving placement ``a`` to ``b`` moves a mapped point by
        `POSE_REBUILD_TRANSLATION_M` or more.

        A yaw change turns each point about the transform's origin, so it
        moves the farthest corner of ``extent`` (the last composite raster)
        by about |yaw delta| x that corner's distance: a fixed angular
        tolerance would let placements drift further the larger the map.
        Without an extent, any yaw change counts.
        """
        a_nav = se2_of(a["T_world_navigation"])
        b_nav = se2_of(b["T_world_navigation"])
        a_component = se2_of(a["T_world_component"])
        b_component = se2_of(b["T_world_component"])
        for first, second in ((a_nav, b_nav), (a_component, b_component)):
            if (
                math.hypot(first["x"] - second["x"], first["y"] - second["y"])
                >= POSE_REBUILD_TRANSLATION_M
            ):
                return True
            yaw_delta = math.atan2(
                math.sin(first["yaw"] - second["yaw"]),
                math.cos(first["yaw"] - second["yaw"]),
            )
            if yaw_delta == 0.0:
                continue
            if extent is None:
                return True
            x0, y0 = extent.origin_x, extent.origin_y
            x1 = x0 + extent.width * extent.resolution
            y1 = y0 + extent.height * extent.resolution
            lever = max(
                math.hypot(x - first["x"], y - first["y"])
                for x in (x0, x1)
                for y in (y0, y1)
            )
            if abs(yaw_delta) * lever >= POSE_REBUILD_TRANSLATION_M:
                return True
        return False

    # ------------------------------------------------------------ event loop

    async def tick(self) -> dict[str, Any]:
        """One refresh: placements on the loop, everything else in a thread."""
        session_id = active_session_id()
        placements = replica_views.deployment_placements(session_id)
        frames = component_frames(session_id)
        clocks = robot_clocks()
        return await asyncio.to_thread(
            self.refresh, session_id, placements, frames, clocks
        )

    def _chunk_points(self, chunk: Mapping[str, Any]) -> np.ndarray | None:
        digest = str(chunk["sha256"])
        cached = self.chunks.get(digest)
        if cached is not None:
            return cached
        try:
            payload = replica_views.store().read_chunk(digest)
            points = decode_chunk_points(payload, str(chunk["encoding"]))
        except (OSError, ValueError):
            return None
        points = np.ascontiguousarray(points, dtype=np.float32)
        self.chunks.put(digest, points)
        return points

    # ---------------------------------------------------------- contributions

    def _points(self, value, T, digests=None):
        """One submap's points and rays in the frame ``T`` places it in.

        ``gathered["read"]`` names the chunks that were read; with
        ``digests``, only those chunks are.
        """
        chunks = value["chunks"]
        if digests is not None:
            chunks = [c for c in chunks if c["sha256"] in digests]
        submap = {**value, "chunks": chunks, "T_component_submap": T}
        read = []

        def reader(chunk):
            points = self._chunk_points(chunk)
            if points is not None:
                read.append(chunk["sha256"])
            return points

        points, gathered = composite_world_points(
            {"selected": {"submaps": [submap]}}, reader, max_points=self.max_points
        )
        gathered["read"] = tuple(read)
        return points, gathered

    def _contribution(self, value, T, digests=None):
        points, gathered = self._points(value, T, digests)
        self.counters["contributions"] += 1
        self.counters["chunk_reads"] += gathered["chunks"]
        self.counters["points"] += len(points)
        if digests is not None and gathered["missing_chunks"]:
            raise _MissingChunk(-1)
        item = raster_tiles.contribution(points, gathered["origins"], gathered["spans"])
        self.counters["out_of_range_points"] += item.dropped
        return item, gathered

    def _add(self, state: _StreamRaster, slot: int, value, T, radius, placement):
        item, gathered = self._contribution(value, state.transform(placement, T))
        self.counters["missing_chunks"] += gathered["missing_chunks"]
        aggregate = state.aggregate(placement)
        aggregate.add(item)
        state.slots[slot] = _Slot(value, T, T, radius, gathered["read"], placement)
        self._hold(gathered["read"])
        if aggregate.entries > self.max_points:
            # Bounded by what the aggregate holds, not by the raw points
            # behind it: repeated views of one area add no entries.
            raise OverflowError(
                f"raster holds {state.entries} cell bins, above the "
                f"{self.max_points} budget"
            )

    def _subtract(self, state: _StreamRaster, slot: int) -> None:
        """Subtract what ``_add`` added, from the same (pinned) chunks."""
        old = state.slots[slot]
        try:
            item, _ = self._contribution(
                old.value, state.transform(old.placement, old.built_T), old.digests
            )
        except _MissingChunk:
            raise _MissingChunk(old.placement) from None
        state.aggregate(old.placement).add(item, -1)
        del state.slots[slot]
        self._release(old.digests)

    def _hold(self, digests) -> None:
        for digest in digests:
            self.pins[digest] = self.pins.get(digest, 0) + 1
            if self.pins[digest] == 1:
                self._pin.add(digest)
                self._unpin.discard(digest)

    def _release(self, digests) -> None:
        for digest in digests:
            self.pins[digest] -= 1
            if not self.pins[digest]:
                del self.pins[digest]
                self._unpin.add(digest)
                self._pin.discard(digest)

    def _flush_pins(self) -> None:
        if not (self._pin or self._unpin) or self.session is None:
            self._pin, self._unpin = set(), set()
            return
        store = replica_views.store()
        if self._pin:
            store.pin(PIN_HOLDER, self.session, sorted(self._pin))
        if self._unpin:
            store.unpin(PIN_HOLDER, self.session, sorted(self._unpin))
        self._pin, self._unpin = set(), set()

    def _drop_stream(self, scope: str) -> None:
        state = self.streams.pop(scope)
        for old in state.slots.values():
            self._release(old.digests)
        tiles = state.take_dirty()
        for aggregate in state.aggregates.values():
            tiles |= set(aggregate.tiles)
        self._mark(scope, tiles)

    def _rebuild(self, state: _StreamRaster, part: int) -> None:
        """One part (a placement, or the whole local frame) from current geometry."""
        old = state.aggregates.pop(part, None)
        if old is not None:
            state.dropped |= set(old.tiles) | old.dirty
        rebuilt = [
            (slot, s)
            for slot, s in state.slots.items()
            if state.part(s.placement) == part
        ]
        for slot, s in rebuilt:
            self._release(s.digests)
            del state.slots[slot]
        overflow = None
        for slot, s in rebuilt:
            try:
                self._add(state, slot, s.value, s.latest_T, s.radius, s.placement)
            except OverflowError as exc:  # every slot is back; report it after
                overflow = exc
        if overflow is not None:
            raise overflow

    # --------------------------------------------------------------- streams

    def _follow(
        self,
        scope,
        session_id,
        component_id,
        *,
        robot_id=None,
        placements=None,
        now=0.0,
    ) -> _StreamRaster:
        """Apply one stream's changes since this raster's cursor to its tiles."""
        state = self.streams.get(scope)
        key = (component_id, robot_id)
        since = (
            None if state is None or state.key != key else (state.epoch, state.cursor)
        )
        delta = index_for(replica_views.store()).read_changes(
            session_id,
            component_id,
            robot_id=robot_id,
            placements=placements,
            since=since,
        )
        if state is None or since is None or delta.reset:
            if state is not None:
                self._drop_stream(scope)
            state = self.streams[scope] = _StreamRaster(
                key, delta.epoch, placements is not None
            )
        rebuilt: set = set()
        while True:
            try:
                self._apply(state, delta, now)
                self._correct(state, now)
                break
            except _MissingChunk as missing:
                # A chunk it must subtract is gone (lost, or collected by
                # another process): rebuild that robot's part only, then apply
                # the changes again (they are idempotent). A rebuilt part
                # holds only chunks it could read, so each part is rebuilt at
                # most once; a part missing chunks again defers the whole
                # delta to the next tick, with the cursor where it was.
                part = state.part(missing.placement)
                if part in rebuilt:
                    raise ValueError(
                        f"chunks of {scope} placement {part} keep disappearing"
                    ) from None
                rebuilt.add(part)
                self.counters["rebuilt_missing_chunk"] += 1
                log.warning("Fleet raster %s: a chunk is missing; rebuilding", scope)
                self._rebuild(state, part)
        # Only now is every change of the delta applied.
        state.cursor = delta.head
        self._mark(scope, state.take_dirty())
        return state

    def _apply(self, state: _StreamRaster, delta, now: float) -> None:
        for index, value in sorted(delta.placements.items()):
            if not state.world:
                continue
            if value is None:
                self._drop_placement(state, index)
            elif index not in state.placements:
                state.placements[index] = value
            elif self._pose_delta_exceeds(
                state.placements[index], value, self._composite_meta
            ):
                state.placements[index] = value
                self._rebuild(state, index)
        for change in delta.slots:
            old = state.slots.get(change.slot)
            if change.kind == "removed":
                if old is not None:
                    self._subtract(state, change.slot)
            elif change.kind == "geometry":
                if old is not None:
                    self._subtract(state, change.slot)
                self._add(
                    state,
                    change.slot,
                    change.value,
                    change.T,
                    change.radius,
                    change.placement,
                )
            elif old is not None:
                old.latest_T = change.T
                moved = displacement_bound(old.built_T, change.T, old.radius)
                if moved >= RASTER_POSE_TOLERANCE_M:
                    old.stale_since = old.stale_since or now
                elif old.stale_since is not None and moved == 0.0:
                    old.stale_since = None

    def _drop_placement(self, state: _StreamRaster, index: int) -> None:
        for slot in [s for s, v in state.slots.items() if v.placement == index]:
            self._release(state.slots.pop(slot).digests)
        old = state.aggregates.pop(index, None)
        if old is not None:
            state.dropped |= set(old.tiles) | old.dirty
        state.placements.pop(index, None)
        state.last_correction.pop(index, None)

    def _correct(self, state: _StreamRaster, now: float) -> None:
        """Re-rasterise stale submaps, at most once per period per robot."""
        stale: dict[int, list[int]] = {}
        for slot, s in state.slots.items():
            if s.stale_since is not None:
                stale.setdefault(state.part(s.placement), []).append(slot)
        for part, slots in stale.items():
            if now - state.last_correction.get(part, -math.inf) < CORRECTION_PERIOD_S:
                continue
            state.last_correction[part] = now
            total = sum(
                1 for s in state.slots.values() if state.part(s.placement) == part
            )
            if len(slots) > REBUILD_STALE_SHARE * total:
                self.counters["rebuilt"] += 1
                self._rebuild(state, part)
                continue
            for slot in slots:
                s = state.slots[slot]
                self._subtract(state, slot)
                self._add(state, slot, s.value, s.latest_T, s.radius, s.placement)
                self.counters["corrected"] += 1

    # ---------------------------------------------------------------- scopes

    def _mark(self, scope: str, tiles) -> None:
        self.pending.setdefault(scope, set()).update(tiles)

    def _publish_scope(self, scope, robots, transforms, generation):
        """Re-classify the scope's dirty tiles and publish it if anything moved."""
        state = self.streams[scope]
        grid = self.grids.setdefault(scope, raster_tiles.ScopeGrid())
        pending = self.pending.pop(scope, set())
        for tile in pending:
            total = raster_tiles.sum_tiles(
                aggregate.tiles.get(tile) for aggregate in state.aggregates.values()
            )
            grid.write(tile, raster_tiles.classify(total))
        header = (tuple(robots), transforms)
        if (
            not pending
            and self.headers.get(scope) == header
            and map_routes.has_optimized_map(scope)
        ):
            return "unchanged", None
        meta, cells, coarsened = grid.snapshot()
        # Encoded here, in the refresher thread, and published with the map:
        # no request encodes it, even one that arrives at once.
        png = output.grid_png(meta, cells)
        if not map_routes.publish_optimized_map(
            scope,
            meta,
            cells,
            tuple(robots),
            transforms,
            expected_generation=generation,
            png=png,
        ):
            return "superseded", None
        self.headers[scope] = header
        return "built", (meta, cells, coarsened)

    def _report_corrections(self, scope: str, now: float) -> dict[str, Any]:
        """Pending corrections, in the report and on the optimized-map index."""
        state = self.streams.get(scope)
        count, oldest = (0, None) if state is None else state.stale(now)
        map_routes.set_raster_corrections(scope, count, oldest)
        return {"stale_slots": count, "oldest_stale_s": oldest}

    # ---------------------------------------------------------------- thread

    def refresh(
        self,
        session_id: str | None,
        placements: Mapping[str, Mapping[str, Any]],
        frames: Mapping[str, tuple[str, Any]] | None = None,
        clocks: Mapping[str, tuple[int, float]] | None = None,
    ) -> dict[str, Any]:
        """Bring every raster scope of the active mission up to date.

        ``placements`` are ``deployment_placements``, read on the loop as the
        3D stream route reads them; ``frames`` maps each robot to
        ``(component_id, T_component_navigation)`` from its live authority;
        ``clocks`` is ``robot_clocks()``. Returns a small report (``status``
        plus counts, ``tick_ms`` and ``observation_lag``) for logs and tests.
        """
        started = time.perf_counter()
        report = self._refresh(session_id, placements, frames)
        tick_ms = (time.perf_counter() - started) * 1000.0
        report["tick_ms"] = tick_ms
        scope = report.get("scope")
        if session_id and scope in self.streams:
            lag = self._observation_lag(self.streams[scope], clocks or {})
            report["observation_lag"] = lag
            self._log_lag(scope, lag, tick_ms)
        return report

    @staticmethod
    def _observation_lag(
        state: _StreamRaster, clocks: Mapping[str, tuple[int, float]]
    ) -> dict[str, dict[str, Any]]:
        """Per robot in the fleet scope: its newest submap's ``observed_at_ns``
        against the robot's last reported clock, and its stale submaps."""
        newest: dict[str, int] = {}
        stale: dict[str, int] = {}
        for slot in state.slots.values():
            robot = str(slot.value.get("submap_id", "")).split("/", 1)[0]
            observed = slot.value.get("observed_at_ns", 0)
            if type(observed) is int:
                newest[robot] = max(newest.get(robot, 0), observed)
            stale[robot] = stale.get(robot, 0) + (slot.stale_since is not None)
        lag: dict[str, dict[str, Any]] = {}
        for robot in sorted(newest):
            observed = newest.get(robot)
            clock, clock_age = clocks.get(robot, (None, None))
            lag[robot] = {
                "newest_observed_ns": observed,
                "clock_ns": clock,
                "clock_age_s": clock_age,
                "observed_lag_s": (
                    (clock - observed) / 1e9 if clock is not None and observed else None
                ),
                "stale_slots": stale.get(robot, 0),
            }
        return lag

    def _log_lag(self, scope: str, lag: Mapping[str, Mapping], tick_ms: float):
        now = time.monotonic()
        stale = frozenset(robot for robot, value in lag.items() if value["stale_slots"])
        if (
            stale == self._lag_logged_stale
            and now - self._lag_logged_at < LAG_LOG_PERIOD_S
        ):
            return
        self._lag_logged_at, self._lag_logged_stale = now, stale
        parts = []
        for robot, value in lag.items():
            behind = value["observed_lag_s"]
            parts.append(
                f"{robot} observed {value['newest_observed_ns'] / 1e9:.1f}"
                + (
                    f", {behind:.1f} s behind its clock"
                    f" ({value['clock_age_s']:.1f} s old)"
                    if behind is not None
                    else ", clock unknown"
                )
                + f", {value['stale_slots']} stale"
            )
        log.info(
            "Raster observation lag %s: tick %.0f ms; %s",
            scope,
            tick_ms,
            "; ".join(parts) or "no robots",
        )

    def _refresh(
        self,
        session_id: str | None,
        placements: Mapping[str, Mapping[str, Any]],
        frames: Mapping[str, tuple[str, Any]] | None,
    ) -> dict[str, Any]:
        generation = map_routes.raster_generation()
        frames = frames or {}
        now = self.clock()
        self.counters = self._zero_counters()
        if generation != self.generation or session_id != self.session:
            # A reset retired every raster, or the mission changed.
            self._release_all()
            self.grids.clear()
            self.pending.clear()
            self.headers.clear()
            self.generation, self.session = generation, session_id
        if not session_id:
            retired = map_routes.retire_server_scopes(keep=None)
            if retired:
                log.info("Retired fleet raster(s) %s", ", ".join(retired))
                self.chunks.clear()
            self._composite_meta = None
            return {"status": "no mission", "retired": retired}
        try:
            catalogue = replica_views.current_catalogue(session_id)
        except (OverflowError, ValueError, KeyError, TypeError) as exc:
            scope = replica_views.deployment_component_id(session_id)
            return self._skip(scope, (session_id, "catalogue"), str(exc), [])
        # A verified merge (a component two or more robots publish) is the
        # fleet map; the composite is what there is without one.
        merged = verified_component(catalogue, session_id)
        if merged is not None:
            scope = merged if merged.startswith("component:") else f"component:{merged}"
        else:
            scope = replica_views.deployment_component_id(session_id)
        robot_scopes = {f"robot:{robot}": robot for robot in frames}
        retired = map_routes.retire_server_scopes(keep={scope, *robot_scopes})
        for name in [n for n in self.streams if n != scope and n not in robot_scopes]:
            self._drop_stream(name)
        for name in {*retired, *self.grids} - {scope, *robot_scopes}:
            self.grids.pop(name, None)
            self.pending.pop(name, None)
            self.headers.pop(name, None)
        if retired:
            log.info("Retired fleet raster(s) %s", ", ".join(retired))
        robot_reports = {}
        for name, robot in robot_scopes.items():
            component, transform = frames[robot]
            try:
                self._follow(name, session_id, component, robot_id=robot, now=now)
                robot_reports[robot], _ = self._publish_scope(
                    name, (robot,), {robot: se2_of(transform)}, generation
                )
            except (OverflowError, ValueError, LookupError, TypeError) as exc:
                robot_reports[robot] = f"skipped: {exc}"
            self._report_corrections(name, now)
        self._flush_pins()
        report = self._refresh_fleet(
            session_id, scope, merged, frames, placements, generation, now
        )
        self._flush_pins()
        return {**report, "retired": retired, "robot_rasters": robot_reports}

    def _refresh_fleet(
        self, session_id, scope, merged, frames, placements, generation, now
    ):
        started = time.perf_counter()
        try:
            if merged is not None:
                # A merge in progress raises LookupError until every publisher
                # carries the same accepted solution; the last raster stays.
                self._follow(scope, session_id, merged, now=now)
                robots = tuple(sorted(r for r, (c, _) in frames.items() if c == merged))
                transforms = {robot: se2_of(frames[robot][1]) for robot in robots}
            else:
                component = replica_views.deployment_component_id(session_id)
                try:
                    state = self._follow(
                        scope, session_id, component, placements=placements, now=now
                    )
                except KeyError:
                    return {"status": "no composite", "scope": scope}
                # ``T_world_navigation`` is the transform ``robot_state``
                # applies to that robot's telemetry: the overlay re-projects
                # nothing. Placements as built, so jitter publishes nothing.
                members = sorted(
                    state.placements.values(), key=lambda value: value["robot_id"]
                )
                robots = tuple(value["robot_id"] for value in members)
                transforms = {
                    value["robot_id"]: se2_of(value["T_world_navigation"])
                    for value in members
                }
            status, built = self._publish_scope(scope, robots, transforms, generation)
        except (OverflowError, ValueError, LookupError, TypeError) as exc:
            skipped = self._skip(scope, (session_id, str(exc)), str(exc), [])
            skipped.pop("retired")
            return {**skipped, **self._report_corrections(scope, now)}
        if status == "superseded":
            return {"status": "superseded", "scope": scope}
        report = {
            "status": status,
            "scope": scope,
            **self.counters,
            **self._report_corrections(scope, now),
        }
        if status == "unchanged":
            return report
        self.failed = None
        meta, cells, coarsened = built
        if merged is None:
            self._composite_meta = meta
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        known = int((cells != raster_tiles.UNKNOWN).sum())
        occupied = int((cells == raster_tiles.OCCUPIED).sum())
        log.info(
            "Fleet raster %s: %d robots, %d chunks (%d missing), %d points, "
            "%dx%d cells at %.2f m (%d known, %d occupied, coarsened %d), %.0f ms",
            scope,
            len(robots),
            self.counters["chunk_reads"],
            self.counters["missing_chunks"],
            self.counters["points"],
            meta.width,
            meta.height,
            meta.resolution,
            known,
            occupied,
            coarsened,
            elapsed_ms,
        )
        report.update(
            robots=list(robots),
            cells=meta.width * meta.height,
            known_cells=known,
            occupied_cells=occupied,
            elapsed_ms=elapsed_ms,
        )
        return report

    def _skip(
        self, scope: str, key: tuple[str, str], detail: str, retired: list[str]
    ) -> dict[str, Any]:
        # One warning per failing publication, not one per tick.
        if key != self.failed:
            log.warning("Fleet raster %s skipped: %s", scope, detail)
            self.failed = key
        return {
            "status": "skipped",
            "scope": scope,
            "detail": detail,
            "retired": retired,
        }


refresher = DeploymentRasterRefresher()


async def deployment_raster_loop(interval_s: float = REFRESH_INTERVAL_S) -> None:
    """Refresh the deployment raster every few seconds, never blocking the loop."""
    while True:
        await asyncio.sleep(interval_s)
        try:
            await refresher.tick()
        except asyncio.CancelledError:
            raise
        except Exception:
            log.exception("Deployment raster refresh failed")
