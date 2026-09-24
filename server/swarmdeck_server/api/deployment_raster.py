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
from ..mapsvc.keyframe_raster import composite_world_points
from . import map_routes
from . import raster_tiles
from . import replica_views
from .replica_index import index_for
from .replica_stream import displacement_bound, matrix

log = logging.getLogger(__name__)

REFRESH_INTERVAL_S = 3.0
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


@dataclass
class _Slot:
    """What the raster added for one submap: enough to subtract it again."""

    value: Mapping[str, Any]
    built_T: Any  # T_component_submap it was rasterised with
    radius: float
    digests: tuple  # the chunks it read; they stay pinned until subtracted
    declared: int
    stale_since: float | None = None


class _RobotRaster:
    """One robot's own submaps in its live component, as tiled aggregates.

    ``local`` is in the component frame (``robot:<id>`` and a verified
    merge); ``world`` is placed by ``T_world_component`` (the deployment
    composite) and exists only while the robot is a composite member.
    """

    def __init__(self, robot_id: str, component_id: str, epoch: str):
        self.robot_id, self.component_id, self.epoch = robot_id, component_id, epoch
        self.cursor = 0
        self.slots: dict[int, _Slot] = {}
        self.local = raster_tiles.Aggregate()
        self.world: raster_tiles.Aggregate | None = None
        self.world_T = None
        self.declared = 0
        self.last_correction = -math.inf

    def stale(self, now: float) -> tuple[int, float | None]:
        ages = [now - s.stale_since for s in self.slots.values() if s.stale_since]
        return len(ages), (max(ages) if ages else None)


class DeploymentRasterRefresher:
    """Per-robot tiled aggregates; a change costs the submaps and tiles it touches.

    Each robot's own submaps are read from the replica index's owner stream
    for its live component, with the stream's cursor: a tick visits only the
    submaps that changed since the last one. A new or replaced submap is
    added (and its old contribution subtracted, from chunks the raster keeps
    pinned); a transform that moved a submap by a cell or more marks it stale,
    and a robot's stale submaps are corrected at most every
    ``CORRECTION_PERIOD_S``. Scopes re-classify only their dirty tiles.
    """

    def __init__(
        self,
        *,
        max_points: int = MAX_POINTS,
        cache_bytes: int = CACHE_BYTES,
        clock=time.monotonic,
    ):
        self.max_points = max_points
        self.chunks = _ChunkCache(cache_bytes)
        self.clock = clock
        self.failed: tuple[str, str] | None = None
        self.robots: dict[str, _RobotRaster] = {}
        self.grids: dict[str, raster_tiles.ScopeGrid] = {}
        self.pending: dict[str, set] = {}
        self.headers: dict[str, tuple] = {}
        self.session: str | None = None
        self.generation: int | None = None
        self.pins: dict[str, int] = {}
        self._pin, self._unpin = set(), set()
        # Tiles of robots (or placements) that left, per frame, not yet
        # re-classified in the scopes they fed.
        self._dropped = {"local": set(), "world": set()}
        self._placement_cache: dict[str, dict[str, Mapping[str, Any]]] = {}
        # The world extent of the last composite raster built from the cached
        # placements; the lever arm a yaw change is measured with.
        self._composite_meta: GridMeta | None = None
        self.counters = self._zero_counters()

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
        self._placement_cache.clear()
        self._composite_meta = None
        self.chunks.clear()

    def _release_all(self) -> None:
        for robot_id in list(self.robots):
            self._drop_robot(robot_id)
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

    def _placements_for_raster(
        self, session_id: str, placements: Mapping[str, Mapping[str, Any]]
    ) -> Mapping[str, Mapping[str, Any]]:
        previous = self._placement_cache.get(session_id)
        if previous is None or set(previous) != set(placements):
            current = dict(placements)
            self._placement_cache = {session_id: current}
            return current
        for robot_id, placement in placements.items():
            old = previous[robot_id]
            if (
                old.get("component_id") != placement.get("component_id")
                or old.get("solution_order") != placement.get("solution_order")
                or self._pose_delta_exceeds(old, placement, self._composite_meta)
            ):
                current = dict(placements)
                self._placement_cache = {session_id: current}
                return current
        return previous

    # ------------------------------------------------------------ event loop

    async def tick(self) -> dict[str, Any]:
        """One refresh: placements on the loop, everything else in a thread."""
        session_id = active_session_id()
        placements = replica_views.deployment_placements(session_id)
        frames = component_frames(session_id)
        return await asyncio.to_thread(self.refresh, session_id, placements, frames)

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
            raise _MissingChunk
        item = raster_tiles.contribution(points, gathered["origins"], gathered["spans"])
        self.counters["out_of_range_points"] += item.dropped
        return item, gathered

    def _add_slot(self, state: _RobotRaster, slot: int, record) -> None:
        value, T = record.value, record.pub
        declared = sum(int(chunk["point_count"]) for chunk in value["chunks"])
        if state.declared + declared > self.max_points:
            raise OverflowError(
                f"raster declares {state.declared + declared} points, above the "
                f"{self.max_points} budget"
            )
        item, gathered = self._contribution(value, T)
        self.counters["missing_chunks"] += gathered["missing_chunks"]
        available = gathered["read"]
        state.local.add(item)
        if state.world is not None:
            world, _ = self._contribution(value, _compose(state.world_T, T), available)
            state.world.add(world)
        state.slots[slot] = _Slot(value, T, record.radius, available, declared)
        state.declared += declared
        for digest in available:
            self.pins[digest] = self.pins.get(digest, 0) + 1
            if self.pins[digest] == 1:
                self._pin.add(digest)
                self._unpin.discard(digest)

    def _subtract_slot(self, state: _RobotRaster, slot: int) -> None:
        """Subtract what ``_add_slot`` added, from the same (pinned) chunks."""
        old = state.slots[slot]
        item, _ = self._contribution(old.value, old.built_T, set(old.digests))
        world = None
        if state.world is not None:
            world, _ = self._contribution(
                old.value, _compose(state.world_T, old.built_T), set(old.digests)
            )
        state.local.add(item, -1)
        if world is not None:
            state.world.add(world, -1)
        del state.slots[slot]
        state.declared -= old.declared
        self._release(old)

    def _release(self, old: _Slot) -> None:
        for digest in old.digests:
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

    def _drop_robot(self, robot_id: str) -> None:
        state = self.robots.pop(robot_id)
        for old in state.slots.values():
            self._release(old)
        for scope_kind, aggregate in (("local", state.local), ("world", state.world)):
            if aggregate is not None:
                self._dropped[scope_kind] |= set(aggregate.tiles) | aggregate.dirty

    def _rebuild(self, state: _RobotRaster, stream) -> None:
        """Every aggregate of one robot from its current geometry."""
        for old in state.slots.values():
            self._release(old)
        old_local = set(state.local.tiles) | state.local.dirty
        state.local = raster_tiles.Aggregate()
        state.local.dirty = old_local
        if state.world is not None:
            old_world = set(state.world.tiles) | state.world.dirty
            state.world = raster_tiles.Aggregate()
            state.world.dirty = old_world
        state.slots, state.declared = {}, 0
        for slot, record in stream.records.items():
            if record.removed is None:
                self._add_slot(state, slot, record)

    def _set_world(self, state: _RobotRaster, target) -> None:
        """Place (or stop placing) the robot in the composite with ``target``."""
        if target == state.world_T and (target is None) == (state.world is None):
            return
        old = set()
        if state.world is not None:
            old = set(state.world.tiles) | state.world.dirty
        state.world_T = target
        if target is None:
            state.world = None
            self._dropped["world"] |= old
            return
        state.world = raster_tiles.Aggregate()
        state.world.dirty = old
        for slot in state.slots.values():
            item, _ = self._contribution(
                slot.value, _compose(target, slot.built_T), set(slot.digests)
            )
            state.world.add(item)

    # ------------------------------------------------------------- per robot

    def _update_robot(self, session_id, robot_id, component_id, world_T, now):
        """Bring one robot's aggregates up to its owner stream; O(its changes)."""
        index = index_for(replica_views.store())
        stream = index.refresh_stream(session_id, component_id, robot_id=robot_id).log
        state = self.robots.get(robot_id)
        if state is not None and (
            state.epoch != stream.epoch or state.component_id != component_id
        ):
            self._drop_robot(robot_id)
            state = None
        if state is None:
            state = self.robots[robot_id] = _RobotRaster(
                robot_id, component_id, stream.epoch
            )
        try:
            self._apply_changes(state, stream, now)
            self._set_world(state, world_T)
            self._correct(state, stream, now)
        except _MissingChunk:
            # A chunk it must subtract is gone (lost, or collected by another
            # process): rebuild this robot only, from its current chunks.
            self.counters["rebuilt_missing_chunk"] += 1
            log.warning(
                "Fleet raster: a chunk of %s is missing; rebuilding that robot",
                robot_id,
            )
            self._rebuild(state, stream)
            self._set_world(state, world_T)
        state.cursor = stream.head

    def _apply_changes(self, state: _RobotRaster, stream, now: float) -> None:
        if stream.head <= state.cursor:
            return
        for slot, kind in stream.slot_changes(state.cursor):
            record = stream.records[slot]
            old = state.slots.get(slot)
            if kind == "removed":
                if old is not None:
                    self._subtract_slot(state, slot)
            elif kind == "geometry":
                if old is not None:
                    self._subtract_slot(state, slot)
                self._add_slot(state, slot, record)
            elif old is not None and old.stale_since is None:
                moved = displacement_bound(old.built_T, record.pub, old.radius)
                if moved >= RASTER_POSE_TOLERANCE_M:
                    old.stale_since = now

    def _correct(self, state: _RobotRaster, stream, now: float) -> None:
        """Re-rasterise stale submaps, at most once per correction period."""
        stale = [slot for slot, s in state.slots.items() if s.stale_since is not None]
        if not stale or now - state.last_correction < CORRECTION_PERIOD_S:
            return
        state.last_correction = now
        if len(stale) > REBUILD_STALE_SHARE * len(state.slots):
            self.counters["rebuilt"] += 1
            self._rebuild(state, stream)
            return
        for slot in stale:
            self._subtract_slot(state, slot)
            self._add_slot(state, slot, stream.records[slot])
            self.counters["corrected"] += 1

    # ---------------------------------------------------------------- scopes

    def _publish_scope(self, scope, sources, robots, transforms, generation):
        """Re-classify the scope's dirty tiles and publish it if anything moved."""
        grid = self.grids.setdefault(scope, raster_tiles.ScopeGrid())
        pending = self.pending.pop(scope, set())
        for tile in pending:
            total = raster_tiles.sum_tiles(
                source.tiles.get(tile) for source in sources if source is not None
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
        if not map_routes.publish_optimized_map(
            scope,
            meta,
            cells,
            tuple(robots),
            transforms,
            expected_generation=generation,
        ):
            return "superseded", None
        # Encode the PNG here, in the refresher thread, not in the request.
        map_routes.prepare_optimized_png(scope)
        self.headers[scope] = header
        return "built", (meta, cells, coarsened)

    def _mark(self, scope: str, tiles) -> None:
        self.pending.setdefault(scope, set()).update(tiles)

    def _stale_report(self, robots, now) -> dict[str, Any]:
        counts = [self.robots[r].stale(now) for r in robots if r in self.robots]
        ages = [age for _, age in counts if age is not None]
        return {
            "stale_slots": sum(count for count, _ in counts),
            "oldest_stale_s": max(ages) if ages else None,
        }

    # ---------------------------------------------------------------- thread

    def refresh(
        self,
        session_id: str | None,
        placements: Mapping[str, Mapping[str, Any]],
        frames: Mapping[str, tuple[str, Any]] | None = None,
    ) -> dict[str, Any]:
        """Bring every raster scope of the active mission up to date.

        ``frames`` maps each robot to ``(component_id, T_component_navigation)``
        from its live authority, for ``robot:<id>`` and a verified component.
        Returns a small report (``status`` plus counts) for logs and tests.
        """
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
            self._dropped = {"local": set(), "world": set()}
            self.generation, self.session = generation, session_id
        if not session_id:
            retired = map_routes.retire_server_scopes(keep=None)
            if retired:
                log.info("Retired fleet raster(s) %s", ", ".join(retired))
                self.chunks.clear()
            self._placement_cache.clear()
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
        robot_scopes = {robot: f"robot:{robot}" for robot in frames}
        retired = map_routes.retire_server_scopes(keep={scope, *robot_scopes.values()})
        if retired:
            log.info("Retired fleet raster(s) %s", ", ".join(retired))
            for name in retired:
                self.grids.pop(name, None)
                self.pending.pop(name, None)
                self.headers.pop(name, None)
        raster_placements = self._placements_for_raster(session_id, placements)
        members = []
        if merged is None:
            members = replica_views.deployment_members(
                catalogue, session_id, raster_placements
            )
        errors = self._update_robots(session_id, frames, members, now)
        self._route_dirty(scope, merged, frames, robot_scopes)
        robot_reports = {}
        for robot, name in robot_scopes.items():
            if robot in errors:
                robot_reports[robot] = f"skipped: {errors[robot]}"
                continue
            try:
                robot_reports[robot], _ = self._publish_scope(
                    name,
                    [self.robots[robot].local],
                    (robot,),
                    {robot: se2_of(frames[robot][1])},
                    generation,
                )
            except ValueError as exc:
                robot_reports[robot] = f"skipped: {exc}"
        return self._refresh_fleet(
            session_id,
            catalogue,
            scope,
            merged,
            frames,
            members,
            errors,
            generation,
            retired,
            robot_reports,
            now,
        )

    def _update_robots(self, session_id, frames, members, now) -> dict[str, str]:
        wanted = {robot: component for robot, (component, _) in frames.items()}
        world = {}
        for robot, placement, _view in members:
            wanted.setdefault(robot, placement["component_id"])
            if wanted[robot] == placement["component_id"]:
                world[robot] = matrix(placement["T_world_component"])
        for robot in list(self.robots):
            if robot not in wanted:
                self._drop_robot(robot)
        errors = {}
        for robot, component in sorted(wanted.items()):
            try:
                self._update_robot(session_id, robot, component, world.get(robot), now)
            except (OverflowError, ValueError, LookupError, TypeError) as exc:
                errors[robot] = str(exc)
        self._flush_pins()
        return errors

    def _route_dirty(self, scope, merged, frames, robot_scopes) -> None:
        """Hand each aggregate's changed tiles to every scope it feeds."""
        dropped, self._dropped = self._dropped, {"local": set(), "world": set()}
        local = {r: s.local.take_dirty() for r, s in self.robots.items()}
        world = {r: s.world.take_dirty() for r, s in self.robots.items() if s.world}
        for robot, name in robot_scopes.items():
            self._mark(name, local.get(robot, set()) | dropped["local"])
        if merged is not None:
            self._mark(scope, dropped["local"])
            for robot, (component, _) in frames.items():
                if component == merged:
                    self._mark(scope, local.get(robot, set()))
        else:
            self._mark(scope, dropped["world"])
            for tiles in world.values():
                self._mark(scope, tiles)

    def _refresh_fleet(
        self,
        session_id,
        catalogue,
        scope,
        merged,
        frames,
        members,
        errors,
        generation,
        retired,
        robot_reports,
        now,
    ) -> dict[str, Any]:
        base = {"scope": scope, "retired": retired, "robot_rasters": robot_reports}
        if merged is not None:
            try:
                # A merge in progress raises LookupError until every publisher
                # carries the same accepted solution; the last raster stays.
                catalogue.view(session_id, merged)
            except (OverflowError, ValueError, LookupError, TypeError) as exc:
                skipped = self._skip(scope, (session_id, str(exc)), str(exc), retired)
                return {**skipped, "robot_rasters": robot_reports}
            robots = tuple(sorted(r for r, (c, _) in frames.items() if c == merged))
            transforms = {robot: se2_of(frames[robot][1]) for robot in robots}
            sources = [self.robots[r].local for r in robots if r in self.robots]
        else:
            if len(members) < 2:
                return {"status": "no composite", **base}
            # ``T_world_navigation`` is the transform ``robot_state`` applies
            # to that robot's telemetry, so the 2D overlay re-projects nothing.
            robots = tuple(robot for robot, _, _ in members)
            transforms = {
                robot: se2_of(placement["T_world_navigation"])
                for robot, placement, _ in members
            }
            sources = [self.robots[r].world for r in robots if r in self.robots]
        failed = [errors[robot] for robot in robots if robot in errors]
        if failed:
            skipped = self._skip(scope, (session_id, failed[0]), failed[0], retired)
            return {**skipped, "robot_rasters": robot_reports}
        started = time.perf_counter()
        try:
            status, built = self._publish_scope(
                scope, sources, robots, transforms, generation
            )
        except ValueError as exc:
            skipped = self._skip(scope, (session_id, str(exc)), str(exc), retired)
            return {**skipped, "robot_rasters": robot_reports}
        if status == "superseded":
            return {"status": "superseded", "scope": scope, "retired": retired}
        report = {
            "status": status,
            **base,
            **self.counters,
            **self._stale_report(robots, now),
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
