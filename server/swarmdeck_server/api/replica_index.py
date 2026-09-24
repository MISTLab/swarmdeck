"""The replica index: what each stream shows, refreshed on demand.

One ``ReplicaIndex`` per replica store. For each stream a reader asks for
(the deployment composite, a component group, or one owner's scope of a
component) it keeps a ``StreamLog`` and brings it up to date from the
store's current catalogue when the store or the placements changed since the
last refresh. Every refresh that changes something is one batch, so one
``seq`` (PROTOCOL.md 1.3).

Pull, not push: nothing is computed for a stream no one reads, and an idle
reader costs one ``snapshot_versions`` query before its 304.
"""

from __future__ import annotations

import gzip
import hashlib
import itertools
import os
from collections import OrderedDict
from dataclasses import dataclass
from threading import Lock
from typing import Any, Callable, Mapping
from weakref import WeakKeyDictionary

from autonomy.contracts import IDENTITY_SE3
from .replica_components import MAX_SOURCE_SUBMAPS, digest
from .replica_stream import RecordSource, StreamLog, StreamPage

MAX_STREAMS = 32
GZIP_MIN_BYTES = 1024
DEPLOYMENT_FRAME = "deployment"
_IDENTITY_ROWS = [[float(v) for v in row] for row in IDENTITY_SE3]


def _rows(matrix) -> list[list[float]]:
    return [[float(value) for value in row] for row in matrix]


def _order(value) -> list[int] | None:
    return None if value is None else [int(value[0]), int(value[1])]


def _owner(submap_id: str) -> str:
    return submap_id.split("/", 1)[0]


class StreamState:
    """What one stream shows now: header, placements and records.

    ``keep`` names placements whose records are unchanged and left out of
    ``records``; ``members`` is the composite's per-member cache to keep once
    the state is applied.
    """

    def __init__(
        self, header, placements, records, frame_revision, keep=(), members=None
    ):
        self.header = header
        self.placements = placements
        self.records = records
        self.frame_revision = frame_revision
        self.keep = frozenset(keep)
        self.members = members


@dataclass
class _Member:
    """One composite member's resolved group, and what it depends on."""

    key: tuple
    self_contained: bool  # only its own submaps, no tombstones
    group: dict
    placement_key: tuple
    ids: frozenset
    chunks: dict  # sha256 -> descriptor
    records: dict  # submap_id -> RecordSource


def _member(catalogue, session_id, robot_id, component_id, own, everything):
    """A member's group, or ``None`` when it is not a ready single-robot one."""
    sources = catalogue.groups.get((session_id, component_id))
    if not sources or [source["robot_id"] for source in sources] != [robot_id]:
        return None
    try:
        group = catalogue.resolved(session_id, component_id)
    except (LookupError, TypeError, ValueError):
        return None
    if group.get("solution_order_known") is not True:
        return None
    # Judged on the publication's candidates, not on what is visible: a relay
    # hidden by its owner's direct copy still depends on that owner.
    candidates = sources[0]["components"][component_id]
    self_contained = not candidates["tombstones"] and all(
        owner == robot_id for owner, _ in candidates["submaps"]
    )
    key = (robot_id, sources[0]["run_id"], component_id)
    return _Member(
        (component_id, own) if self_contained else (component_id, everything),
        self_contained,
        group,
        key,
        frozenset(value["submap_id"] for value in group["submaps"]),
        {chunk["sha256"]: chunk for chunk in group["chunks"]},
        {
            value["submap_id"]: RecordSource(
                key, _owner(value["submap_id"]), value, value["T_component_submap"]
            )
            for value in group["submaps"]
        },
    )


def _check_members(members: dict, changed: set) -> None:
    """``check_composite`` for what changed: each changed member against all
    the others (the members were each verified by their own group)."""
    from . import replica_views

    for robot in sorted(changed):
        member = members[robot]
        for other_robot, other in members.items():
            if other_robot == robot:
                continue
            if not member.ids.isdisjoint(other.ids):
                raise ValueError("Deployment members repeat an active submap")
            for sha, chunk in member.chunks.items():
                previous = other.chunks.get(sha)
                if previous is not None and previous != chunk:
                    raise ValueError("One chunk hash has conflicting descriptors")
    submaps = sum(len(member.ids) for member in members.values())
    if submaps > replica_views.MAX_SUBMAPS:
        raise OverflowError("Deployment composite exceeds the submap budget")
    # Unique tombstones, as the legacy composite unions them: relays of one
    # tombstone count once.
    tombstones = len(
        set().union(*(member.group["tombstones"] for member in members.values()))
    )
    if submaps + tombstones > replica_views.MAX_SOURCE_SUBMAPS:
        raise OverflowError("Deployment composite exceeds the source budget")


def composite_state(
    catalogue, session_id: str, placements, cache=None, versions=(), tombstones=()
) -> StreamState:
    """The deployment composite: each member's component on its own placement.

    ``cache`` holds the members applied to the stream last time. A member
    whose group depends only on its own publication (no relays, no
    tombstones) is reused while that publication and its run tombstones are
    unchanged: it is not resolved, verified or diffed again. Any other member
    is recomputed whenever anything in the session changed.
    """
    cache = cache or {}
    everything = (tuple(versions), tuple(tombstones))
    members, changed = {}, set()
    for robot_id in sorted(placements):
        component_id = placements[robot_id]["component_id"]
        own = (
            tuple(row for row in versions if row[0] == robot_id),
            tuple(row for row in tombstones if row[0] == robot_id),
        )
        member = cache.get(robot_id)
        wanted = None
        if member is not None:
            wanted = (component_id, own if member.self_contained else everything)
        # Membership is re-checked on every refresh: another publisher joining
        # the member's component makes it a merge, which is never composed,
        # though the member's own publication did not change.
        sources = catalogue.groups.get((session_id, component_id))
        if not sources or [source["robot_id"] for source in sources] != [robot_id]:
            continue
        if member is None or member.key != wanted:
            member = _member(
                catalogue, session_id, robot_id, component_id, own, everything
            )
            if member is None:
                continue
            changed.add(robot_id)
        members[robot_id] = member
    if len(members) < 2:
        raise KeyError("Replica component not found")
    # The same verification as the legacy composite view (design 1.1).
    _check_members(members, changed)
    stream_placements, records, member_records, sources = {}, {}, [], []
    for robot_id, member in members.items():
        placement = placements[robot_id]
        key = member.placement_key
        stream_placements[key] = {
            "robot_id": robot_id,
            "run_id": key[1],
            "component_id": key[2],
            "solution_order": _order(placement["solution_order"]),
            "T_world_component": _rows(placement["T_world_component"]),
            "T_world_navigation": _rows(placement["T_world_navigation"]),
        }
        if robot_id in changed:
            records.update(member.records)
        member_records.append(
            {
                "robot_id": robot_id,
                "component_id": key[2],
                "solution_order": _order(placement["solution_order"]),
                # Each publication's snapshot id hashes its content: an
                # O(sources) identity instead of the view's O(map) digest.
                "sources": member.group["sources"],
                "T_world_component": _rows(placement["T_world_component"]),
                "T_world_navigation": _rows(placement["T_world_navigation"]),
            }
        )
        sources.extend(member.group["sources"])
    header = {
        "frame_id": DEPLOYMENT_FRAME,
        "frame_revision": DEPLOYMENT_FRAME,
        "composite": True,
        "solution_order": None,
        "solution_order_known": True,
        "snapshot_id": digest([DEPLOYMENT_FRAME, session_id, member_records]),
        "sources": sorted(sources, key=lambda source: source["robot_id"]),
    }
    keep = {m.placement_key for r, m in members.items() if r not in changed}
    return StreamState(
        header, stream_placements, records, DEPLOYMENT_FRAME, keep, members
    )


def _frame_revision(frame_id, order, known) -> str:
    if order is not None:
        return f"{frame_id}|optimizer:{order[1]}"
    return f"{frame_id}|{'unoptimized' if known else 'unknown'}"


def group_state(catalogue, session_id: str, component_id: str) -> StreamState:
    """A component group, as the catalogue assembles it, on placement 0."""
    view = catalogue.resolved(session_id, component_id)
    selected = view
    order = _order(view["solution_order"])
    key = (None, None, component_id)
    placement = {
        "robot_id": None,
        "run_id": None,
        "component_id": component_id,
        "solution_order": order,
        "T_world_component": _IDENTITY_ROWS,
        "T_world_navigation": _IDENTITY_ROWS,
    }
    records = {
        value["submap_id"]: RecordSource(
            key, _owner(value["submap_id"]), value, value["T_component_submap"]
        )
        for value in selected["submaps"]
    }
    header = {
        "frame_id": selected["frame_id"],
        "frame_revision": _frame_revision(
            selected["frame_id"], order, view["solution_order_known"]
        ),
        "composite": False,
        "solution_order": order,
        "solution_order_known": view["solution_order_known"],
        "solution_orders": {
            robot: _order(value) for robot, value in view["solution_orders"].items()
        },
        "snapshot_id": digest(
            [session_id, component_id, view["sources"], view["solution_order"]]
        ),
        "sources": view["sources"],
    }
    return StreamState(header, {key: placement}, records, header["frame_revision"])


def owner_state(catalogue, session_id, component_id, robot_id) -> StreamState:
    """One owner's own submaps in a component, from its own publication."""
    source = next(
        (
            source
            for source in catalogue.groups.get((session_id, component_id), ())
            if source["robot_id"] == robot_id
        ),
        None,
    )
    if source is None:
        raise KeyError("Replica component not found")
    component = source["components"][component_id]
    order = _order(source["solution_order"])
    key = (robot_id, source["run_id"], component_id)
    records = {
        value["submap_id"]: RecordSource(
            key, robot_id, value, value["T_component_submap"]
        )
        for owner, value in component["submaps"]
        if owner == robot_id
    }
    graph_epoch = max(
        (value["pose_revision"]["epoch"] for _, value in component["submaps"]),
        default=0,
    )
    frame_revision = f"{component['frame_id']}|{source['run_id']}|{graph_epoch}"
    header = {
        "frame_id": component["frame_id"],
        "frame_revision": frame_revision,
        "composite": False,
        "solution_order": order,
        "solution_order_known": source["solution_order_known"],
        "solution_orders": {robot_id: order},
        "snapshot_id": source["snapshot_id"],
        "sources": [
            {
                "robot_id": robot_id,
                "session_id": session_id,
                "revision": source["revision"],
                "snapshot_id": source["snapshot_id"],
            }
        ],
    }
    placement = {
        "robot_id": robot_id,
        "run_id": source["run_id"],
        "component_id": component_id,
        "solution_order": order,
        "T_world_component": _IDENTITY_ROWS,
        "T_world_navigation": _IDENTITY_ROWS,
    }
    return StreamState(header, {key: placement}, records, frame_revision)


def _placements_key(placements: Mapping[str, Mapping[str, Any]]) -> tuple:
    return tuple(
        (
            robot_id,
            value["component_id"],
            tuple(value["solution_order"]),
            tuple(map(tuple, value["T_world_component"])),
            tuple(map(tuple, value["T_world_navigation"])),
        )
        for robot_id, value in sorted(placements.items())
    )


@dataclass(frozen=True)
class SlotChange:
    """One slot's change, as the stream held it when it was read."""

    slot: int
    kind: str  # removed, geometry or pose
    value: Mapping[str, Any]
    T: Any  # the published T_component_submap
    radius: float
    placement: int


@dataclass(frozen=True)
class StreamDelta:
    """``read_changes``: a stream's changes up to ``head``, immutable."""

    epoch: str
    head: int
    reset: bool
    slots: list
    placements: dict  # index -> placement value, or None when removed


class _Stream:
    def __init__(self):
        self.lock = Lock()
        self.log: StreamLog | None = None
        self.source_key = None
        self.frame_revision = None
        self.generation = None
        self.error: Exception | None = None
        self.members: dict | None = None  # the composite's applied members


class ReplicaIndex:
    """The streams of one replica store (design 2.4), refreshed on request."""

    def __init__(self, store, *, catalogue=None, epoch_factory=None):
        self.store = store
        self._catalogue = catalogue
        self.nonce = os.urandom(16).hex()
        self.epoch_factory: Callable[..., str] = epoch_factory or self._epoch
        self._lock = Lock()
        self._streams: OrderedDict[tuple, _Stream] = OrderedDict()
        self._generations: dict[str | None, int] = {}
        # Every new StreamLog is a new incarnation: a stream evicted and built
        # again, or a frame left and re-entered, restarts its sequence at 1, so
        # it must never reuse an epoch a client may still hold a cursor for.
        self._incarnations = itertools.count(1)

    def _epoch(
        self, session_id, component_id, robot_id, frame_revision, generation, number
    ):
        value = [self.nonce, session_id, component_id, robot_id]
        value += [frame_revision, generation, number]
        return hashlib.sha256(repr(value).encode()).hexdigest()[:16]

    def catalogue(self, session_id):
        if self._catalogue is not None:
            return self._catalogue(session_id)
        from .replica_views import current_catalogue

        return current_catalogue(session_id)

    def reset(self, session_id: str | None = None) -> None:
        """A new generation: every stream of the session (or of every session,
        for ``None``) starts a new epoch at its next refresh."""
        with self._lock:
            self._generations[session_id] = self._generations.get(session_id, 0) + 1

    def _stream(self, key) -> _Stream:
        with self._lock:
            stream = self._streams.get(key)
            if stream is None:
                stream = self._streams[key] = _Stream()
            self._streams.move_to_end(key)
            while len(self._streams) > MAX_STREAMS:
                self._streams.popitem(last=False)
            generation = (
                self._generations.get(None, 0),
                self._generations.get(key[0], 0),
            )
            return stream, generation

    def refresh_stream(
        self,
        session_id: str,
        component_id: str,
        *,
        robot_id: str | None = None,
        placements: Mapping[str, Mapping[str, Any]] | None = None,
    ) -> _Stream:
        """Bring one stream up to date; raises what the catalogue view raises.

        ``placements`` is given for the deployment composite only: it is read
        on the event loop, where the registry and map service live.
        """
        stream, generation = self._stream((session_id, component_id, robot_id))
        versions = self.store.snapshot_versions(session_id)
        tombstones = self.store.tombstones(session_id)
        if robot_id is not None:
            # An owner scope holds only the owner's own submaps from its own
            # publication, so only that publication and the owner's retired
            # runs can change it: other robots' publications cost it nothing.
            versions = tuple(row for row in versions if row[0] == robot_id)
            tombstones = tuple(row for row in tombstones if row[0] == robot_id)
        source_key = (
            versions,
            tombstones,
            None if placements is None else _placements_key(placements),
            generation,
        )
        if robot_id is not None:
            # Owner scopes skip other owners' records, not the session's
            # validity: a failure anywhere (an owner repeating an active id
            # across components) fails every stream of the session, as the
            # catalogue does. It is cached per store version, so this is a
            # lookup unless something changed.
            self.catalogue(session_id)
        with stream.lock:
            if stream.log is not None and stream.source_key == source_key:
                return stream
            catalogue = self.catalogue(session_id)
            if placements is not None:
                # Members are reused only if the log they were applied to lives on.
                reusable = stream.log is not None and generation == stream.generation
                state = composite_state(
                    catalogue,
                    session_id,
                    placements,
                    stream.members if reusable else None,
                    versions,
                    tombstones,
                )
            elif robot_id is not None:
                state = owner_state(catalogue, session_id, component_id, robot_id)
            else:
                state = group_state(catalogue, session_id, component_id)
            if len(state.records) > MAX_SOURCE_SUBMAPS:
                raise OverflowError("Replica stream exceeds the submap budget")
            if (
                stream.log is None
                or state.frame_revision != stream.frame_revision
                or generation != stream.generation
            ):
                epoch = self.epoch_factory(
                    session_id,
                    component_id,
                    robot_id,
                    state.frame_revision,
                    generation,
                    next(self._incarnations),
                )
                stream.log = StreamLog(
                    epoch,
                    session_id=session_id,
                    component_id=component_id,
                    robot_id=robot_id,
                )
                stream.frame_revision, stream.generation = (
                    state.frame_revision,
                    generation,
                )
            stream.log.update(
                state.header, state.placements, state.records, keep=state.keep
            )
            stream.members = state.members
            stream.source_key = source_key
            return stream

    def read_changes(
        self,
        session_id: str,
        component_id: str,
        *,
        robot_id: str | None = None,
        placements: Mapping[str, Mapping[str, Any]] | None = None,
        since: tuple[str, int] | None = None,
    ) -> "StreamDelta":
        """What changed in one stream after ``since = (epoch, seq)``, captured.

        For readers that follow a stream without pages (the raster). The
        result is taken under the stream's lock and holds only immutable
        values, so a concurrent refresh cannot change what the reader
        acknowledges: it advances to ``head`` and no further. A ``since``
        from another epoch (or none) gets every alive slot and placement.
        """
        stream = self.refresh_stream(
            session_id, component_id, robot_id=robot_id, placements=placements
        )
        with stream.lock:
            log = stream.log
            reset = since is None or since[0] != log.epoch
            base = 0 if reset else since[1]
            placements_out = {}
            for index, placement in log.placements.items():
                if reset and placement.removed is not None:
                    continue
                if reset or max(placement.seq, placement.removed or 0) > base:
                    placements_out[index] = (
                        None if placement.removed is not None else placement.value
                    )
            slots = []
            if reset:
                changes = (
                    (slot, "geometry")
                    for slot, record in log.records.items()
                    if record.removed is None
                )
            else:
                changes = log.slot_changes(base)
            for slot, kind in changes:
                record = log.records[slot]
                slots.append(
                    SlotChange(
                        slot,
                        kind,
                        record.value,
                        record.pub,
                        record.radius,
                        record.placement,
                    )
                )
            return StreamDelta(log.epoch, log.head, reset, slots, placements_out)

    def registration(
        self,
        session_id: str,
        component_id: str,
        placements: Mapping[str, Mapping[str, Any]] | None = None,
    ) -> dict:
        """What the live overlay and goal dispatch fence against (design 2.6).

        Read from the component's stream after a refresh, so no legacy view is
        materialised: the frame, its solution orders, the publication
        identity and, for the composite, each member's placement. Raises what
        the stream raises (``KeyError`` for fewer than two members).
        """
        stream = self.refresh_stream(session_id, component_id, placements=placements)
        with stream.lock:
            log = stream.log
            header = log.header
            view = {
                "component_id": component_id,
                "snapshot_id": header["snapshot_id"],
                "solution_order": header["solution_order"],
                "solution_order_known": header["solution_order_known"],
                "composite": header["composite"],
                "selected": {"frame_id": header["frame_id"]},
            }
            if "solution_orders" in header:
                view["solution_orders"] = header["solution_orders"]
            if header["composite"]:
                view["members"] = sorted(
                    (
                        dict(placement.value)
                        for placement in log.placements.values()
                        if placement.removed is None
                    ),
                    key=lambda member: member["robot_id"],
                )
        return view

    def stream_page(
        self,
        session_id: str,
        component_id: str,
        *,
        robot_id: str | None = None,
        placements: Mapping[str, Mapping[str, Any]] | None = None,
        cursor: str | None = None,
        max_records: int = 512,
        if_none_match: str | None = None,
        accept_gzip: bool = False,
    ) -> StreamPage:
        """One stream page, or 304; runs in a worker thread, never on the loop."""
        stream = self.refresh_stream(
            session_id, component_id, robot_id=robot_id, placements=placements
        )
        with stream.lock:
            page = stream.log.serve(cursor, max_records, if_none_match)
            if (
                accept_gzip
                and page.body is not None
                and len(page.body) > GZIP_MIN_BYTES
                and page.gzipped is None
            ):
                page.gzipped = gzip.compress(page.body, compresslevel=1, mtime=0)
        return page


_indexes: WeakKeyDictionary = WeakKeyDictionary()
_indexes_lock = Lock()


def index_for(store) -> ReplicaIndex:
    """The store's index, created on first use."""
    with _indexes_lock:
        index = _indexes.get(store)
        if index is None:
            index = _indexes[store] = ReplicaIndex(store)
        return index


def reset_all() -> None:
    """``reset_optimized_maps``: every stream of every store starts a new epoch."""
    with _indexes_lock:
        indexes = list(_indexes.values())
    for index in indexes:
        index.reset()


def install(store, index: ReplicaIndex) -> ReplicaIndex:
    """Replace the store's index (a restart in tests, or a reset)."""
    with _indexes_lock:
        _indexes[store] = index
    return index
