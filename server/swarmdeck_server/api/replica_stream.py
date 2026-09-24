"""The replica stream protocol: one epoch of one assembly, paged by cursor.

This is the server half of the map-streaming contract (C0,
``server/tests/fixtures/replica_stream/PROTOCOL.md``). A ``StreamLog`` holds the
records and placements of one stream epoch, the sequence of batches that
changed them, and the change log that pages a cursor's pass without scanning
the records. It knows nothing about the replica store or the catalogue: the
index (``replica_index.py``) feeds it one batch per refresh.

The reference model is ``make_fixtures.py`` next to the fixtures; the golden
fixtures and a replay of its random histories pin this implementation to it.
"""

from __future__ import annotations

import base64
import bisect
import json
import math
import re
import struct
from collections import OrderedDict
from dataclasses import dataclass, field
from typing import Any, Iterable, Mapping

STREAM_POSE_TOLERANCE_M = 0.02
DEFAULT_MAX_RECORDS = 512
MAX_RECORDS_LIMIT = 4096
PAGE_BYTE_CAP = 256 * 1024
MAX_CURSOR_LENGTH = 128
STREAM_RETRY_MS = 2000
PASS_PLAN_CACHE = 16
FRAGMENT_CACHE = 65_536

_EPOCH = re.compile(r"[A-Za-z0-9]{1,32}\Z")
_UINT = r"(0|[1-9][0-9]*)"
_CURSOR = re.compile(
    rf"(?P<epoch>[A-Za-z0-9]{{1,32}})\."
    rf"(?:(?P<seq>{_UINT})"
    rf"|d(?P<base>{_UINT})\.(?P<pinned>{_UINT})\.(?P<kind>[01])\.(?P<n>{_UINT})"
    rf"|b(?P<head>{_UINT})\.(?P<obs>{_UINT})\.(?P<slot>{_UINT}))\Z"
)
_TRANSFORM = struct.Struct("<I12f")

PLACEMENT = 0
SLOT = 1


class CursorError(ValueError):
    """A cursor that is not in the grammar of PROTOCOL.md section 1.3."""


@dataclass(frozen=True)
class Cursor:
    """A parsed cursor. ``kind`` is ``applied``, ``pass`` or ``bootstrap``."""

    epoch: str
    kind: str
    base: int = 0
    pinned: int = 0
    position: tuple[int, int] | None = None


def parse_cursor(text: str | None) -> Cursor | None:
    """The cursor, ``None`` for no cursor; ``CursorError`` if malformed."""
    if text is None or text == "":
        return None
    if len(text) > MAX_CURSOR_LENGTH:
        raise CursorError("Stream cursor is too long")
    match = _CURSOR.match(text)
    if match is None:
        raise CursorError("Malformed stream cursor")
    epoch = match["epoch"]
    if match["seq"] is not None:
        return Cursor(epoch, "applied", base=int(match["seq"]))
    if match["base"] is not None:
        return Cursor(
            epoch,
            "pass",
            base=int(match["base"]),
            pinned=int(match["pinned"]),
            position=(int(match["kind"]), int(match["n"])),
        )
    return Cursor(
        epoch,
        "bootstrap",
        pinned=int(match["head"]),
        position=(-int(match["obs"]), -int(match["slot"])),
    )


def valid_epoch(epoch: str) -> bool:
    return isinstance(epoch, str) and _EPOCH.match(epoch) is not None


def submap_radius(bounds) -> float:
    """The largest distance from the submap origin to a corner of its bounds."""
    low, high = bounds
    return math.sqrt(
        sum(max(abs(float(low[i])), abs(float(high[i]))) ** 2 for i in range(3))
    )


def displacement_bound(a, b, radius: float) -> float:
    """How far any point within ``radius`` of the origin moves from ``a`` to ``b``.

    ``‖t₁−t₀‖ + ‖R₁−R₀‖_F · r`` bounds the displacement of every point in the
    submap's bounds (design 2.4).
    """
    dt = math.sqrt(sum((float(a[i][3]) - float(b[i][3])) ** 2 for i in range(3)))
    dr = math.sqrt(
        sum((float(a[i][j]) - float(b[i][j])) ** 2 for i in range(3) for j in range(3))
    )
    return dt + dr * radius


def encode_transforms(entries: Iterable[tuple[int, Any]]) -> str:
    """``<u32 slot><12 x f32 rows 0..2>`` records, little-endian, base64."""
    entries = list(entries)
    raw = bytearray(_TRANSFORM.size * len(entries))
    for position, (slot, T) in enumerate(entries):
        _TRANSFORM.pack_into(
            raw,
            position * _TRANSFORM.size,
            slot,
            *(float(value) for row in T[:3] for value in row),
        )
    return base64.b64encode(bytes(raw)).decode("ascii")


def dumps(value: Any) -> bytes:
    """The stream's JSON encoding: compact, the same as the fragment cache's."""
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


GEOMETRY_FIELDS = (
    "submap_id",
    "geometry_revision",
    "observed_at_ns",
    "resolution_m",
    "bounds",
    "chunks",
)
_POSE_FIELDS = frozenset({"T_component_submap", "pose_revision"})


def same_geometry(a: Mapping, b: Mapping) -> bool:
    """Whether two submap values differ in anything but their pose."""
    if a is b:
        return True
    keys = (a.keys() | b.keys()) - _POSE_FIELDS
    return all(a.get(key) == b.get(key) for key in keys)


@dataclass(frozen=True)
class RecordSource:
    """What an assembly holds for one submap id: where, whose, what, and its T."""

    placement: Any
    owner: str
    value: Mapping[str, Any]
    T: Any


@dataclass
class _Placement:
    key: Any
    value: dict
    birth: int
    seq: int
    removed: int | None = None


@dataclass
class _Record:
    owner: str
    placement: int
    value: Mapping[str, Any]
    src: Any
    pub: Any
    radius: float
    birth: int
    gseq: int
    pseq: int
    removed: int | None = None
    implied: bool = False


@dataclass
class StreamStats:
    """Counters for the cost tests (design 6.4)."""

    batches: int = 0
    records_visited: int = 0
    # The state diff (``update``): held slots and desired records compared.
    # Linear in the stream's records: the index's stated interim exception.
    diff_visited: int = 0
    bytes_rendered: int = 0
    pages_rendered: int = 0
    fragments_encoded: int = 0
    not_modified: int = 0


def _placement_sort_key(key) -> tuple:
    return tuple("" if part is None else str(part) for part in key)


class StreamLog:
    """One stream epoch (PROTOCOL.md 1.3): state per key, sequence, change log."""

    def __init__(
        self,
        epoch: str,
        *,
        session_id: str,
        component_id: str,
        robot_id: str | None = None,
        pose_tolerance_m: float = STREAM_POSE_TOLERANCE_M,
    ):
        if not valid_epoch(epoch):
            raise ValueError("Invalid stream epoch")
        self.epoch = epoch
        self.session_id = session_id
        self.component_id = component_id
        self.robot_id = robot_id
        self._identity = dumps(
            {
                "version": 1,
                "kind": "replica_stream_page",
                "session_id": session_id,
                "component_id": component_id,
                "robot_id": robot_id,
                "epoch": epoch,
            }
        )[:-1]
        self.pose_tolerance_m = pose_tolerance_m
        self.head = 0
        self.header: dict | None = None
        self._header_bytes = b"null"
        self.placements: dict[int, _Placement] = {}
        self.placement_of: dict[Any, int] = {}
        self.records: dict[int, _Record] = {}
        self.slot_of: dict[str, int] = {}
        self.slots_on: dict[int, set] = {}  # placement index -> alive slots
        self.log: list[tuple[int, tuple[int, int]]] = []
        self.stats = StreamStats()
        self._plans: OrderedDict[int, tuple[int, list, set]] = OrderedDict()
        self._bootstrap_order: tuple[int, int, list[int]] | None = None
        self._fragments: OrderedDict[tuple[int, int], bytes] = OrderedDict()
        self._pages: OrderedDict[tuple, "StreamPage"] = OrderedDict()

    @property
    def live_keys(self) -> int:
        return len(self.placement_of) + len(self.slot_of)

    def update(
        self,
        header: Mapping[str, Any],
        placements: Mapping[Any, Mapping[str, Any]],
        records: Mapping[str, RecordSource],
        *,
        keep: frozenset = frozenset(),
    ) -> bool:
        """Apply the difference to the desired state as one batch.

        Returns whether a batch was recorded. ``placements`` maps a placement
        key to its value (``robot_id``, ``run_id``, ``component_id``,
        ``solution_order``, ``T_world_component``, ``T_world_navigation``);
        ``records`` maps a submap id to its ``RecordSource``. ``keep`` names
        placements whose records the caller knows are unchanged: their
        records are left out of ``records`` and not compared.
        """
        ops: list[tuple] = []
        for key, value in placements.items():
            index = self.placement_of.get(key)
            if index is None or self.placements[index].value != value:
                ops.append(("place", key, value))
        ops.extend(
            ("unplace", key) for key in self.placement_of if key not in placements
        )
        unplaced = {self.placement_of[op[1]] for op in ops if op[0] == "unplace"}
        kept = {self.placement_of[key] for key in keep if key in self.placement_of}
        held = [
            slot
            for index, slots in self.slots_on.items()
            if index not in kept and index not in unplaced
            for slot in slots
        ]
        self.stats.diff_visited += len(held) + len(records)
        for slot in held:
            submap_id = self.records[slot].value["submap_id"]
            if submap_id not in records:
                ops.append(("remove", submap_id))
        for submap_id, source in records.items():
            slot = self.slot_of.get(submap_id)
            record = None if slot is None else self.records[slot]
            if (
                record is None
                or record.placement != self.placement_of.get(source.placement)
                or not same_geometry(record.value, source.value)
            ):
                ops.append(("upsert", submap_id, source))
            else:
                record.value = source.value
                if record.src is not source.T and record.src != matrix(source.T):
                    ops.append(("pose", submap_id, source.T))
        if not ops and header == self.header:
            return False
        return self.apply(header, ops)

    def apply(self, header: Mapping[str, Any], ops: Iterable[tuple]) -> bool:
        """Apply index-level ops as one batch, as the reference model does.

        Ops: ``("place", key, value)``, ``("unplace", key)``,
        ``("upsert", submap_id, RecordSource)``, ``("pose", submap_id, T)`` and
        ``("remove", submap_id)``. New placements take the next indices in key
        order; new records the next slots in ``(placement, submap_id)`` order.
        """
        ops = list(ops)
        seq = self.head + 1
        changed: set[tuple[int, int]] = set()
        created = {}
        for op in ops:
            if op[0] == "place" and op[1] not in self.placement_of:
                created.setdefault(op[1], op)
        for key in sorted(created, key=_placement_sort_key):
            index = len(self.placements)
            self.placements[index] = _Placement(key, dict(created[key][2]), seq, seq)
            self.placement_of[key] = index
            changed.add((PLACEMENT, index))
        for op in ops:
            if op[0] == "place" and created.get(op[1]) is not op:
                index = self.placement_of[op[1]]
                self.placements[index].value = dict(op[2])
                self.placements[index].seq = seq
                changed.add((PLACEMENT, index))
            elif op[0] == "unplace":
                index = self.placement_of.pop(op[1])
                self.placements[index].removed = seq
                changed.add((PLACEMENT, index))
                for slot in sorted(self.slots_on.pop(index, ())):
                    self._remove(slot, self.records[slot], seq, implied=True)
                    changed.add((SLOT, slot))
        new = sorted(
            (
                (self.placement_of[op[2].placement], op[1], op[2])
                for op in ops
                if op[0] == "upsert" and op[1] not in self.slot_of
            ),
            key=lambda item: item[:2],
        )
        for index, submap_id, source in new:
            T = matrix(source.T)
            slot = len(self.records)
            self.records[slot] = _Record(
                owner=source.owner,
                placement=index,
                value=source.value,
                src=T,
                pub=T,
                radius=submap_radius(source.value["bounds"]),
                birth=seq,
                gseq=seq,
                pseq=seq,
            )
            self.slot_of[submap_id] = slot
            self.slots_on.setdefault(index, set()).add(slot)
            changed.add((SLOT, slot))
        fresh = {submap_id for _, submap_id, _ in new}
        for op in ops:
            if (
                op[0] not in ("upsert", "pose", "remove")
                or op[1] in fresh
                or op[1] not in self.slot_of
            ):
                continue
            slot = self.slot_of[op[1]]
            record = self.records[slot]
            if op[0] == "remove":
                self._remove(slot, record, seq, implied=False)
                changed.add((SLOT, slot))
            elif op[0] == "upsert":
                source, T = op[2], matrix(op[2].T)
                self.slots_on[record.placement].discard(slot)
                record.placement = self.placement_of[source.placement]
                self.slots_on.setdefault(record.placement, set()).add(slot)
                record.owner, record.value, record.src, record.pub = (
                    source.owner,
                    source.value,
                    T,
                    T,
                )
                record.radius = submap_radius(source.value["bounds"])
                record.gseq = seq
                changed.add((SLOT, slot))
            else:
                record.src = matrix(op[2])
                bound = displacement_bound(record.pub, record.src, record.radius)
                if bound >= self.pose_tolerance_m:
                    record.pub, record.pseq = record.src, seq
                    changed.add((SLOT, slot))
        if header != self.header:
            self.header = dict(header)
            self._header_bytes = dumps(self.header)
        self.head = seq
        self.log.extend((seq, key) for key in sorted(changed))
        self.stats.batches += 1
        self._compact()
        return True

    def _remove(self, slot, record, seq, *, implied) -> None:
        record.removed, record.implied = seq, implied
        self.slots_on.get(record.placement, set()).discard(slot)
        self.slot_of.pop(record.value["submap_id"], None)
        record.value = {"submap_id": record.value["submap_id"]}

    def _compact(self) -> None:
        """Exception E5: rebuild the log from the per-key seqs when it grows.

        The bound counts every key of the epoch, removed ones included: they
        keep one entry each, so a bound over live keys alone would compact on
        every batch once removals outnumber them.
        """
        if len(self.log) <= 4 * (len(self.placements) + len(self.records)) + 1024:
            return
        latest = {}
        for index, placement in self.placements.items():
            latest[(PLACEMENT, index)] = max(placement.seq, placement.removed or 0)
        for slot, record in self.records.items():
            latest[(SLOT, slot)] = max(record.gseq, record.pseq, record.removed or 0)
        self.log = sorted((seq, key) for key, seq in latest.items())
        self._plans.clear()

    # ---- serving

    def serve(
        self, cursor: str | None, max_records: int, if_none_match: str | None = None
    ) -> "StreamPage":
        """Answer one request (PROTOCOL.md 1.1 and 1.3); ``CursorError`` if malformed."""
        parsed = parse_cursor(cursor)
        if parsed is None or parsed.epoch != self.epoch:
            return self._bootstrap(None, max_records)
        if parsed.kind == "bootstrap":
            if parsed.pinned > self.head:
                return self._bootstrap(None, max_records)
            return self._bootstrap(parsed, max_records)
        if parsed.kind == "applied":
            if parsed.base > self.head:
                return self._bootstrap(None, max_records)
            if parsed.base == self.head and if_none_match == cursor:
                self.stats.not_modified += 1
                return StreamPage(304, cursor, None)
            return self._delta(cursor, parsed.base, self.head, None, max_records)
        if parsed.pinned > self.head or parsed.base > parsed.pinned:
            return self._bootstrap(None, max_records)
        return self._delta(
            cursor, parsed.base, parsed.pinned, parsed.position, max_records
        )

    def slot_changes(self, base: int):
        """``(slot, kind)`` for each slot changed after ``base``, in slot order.

        ``kind`` is ``removed`` (implied removals included), ``geometry`` (new
        or replaced) or ``pose`` (its published transform moved). For
        readers that follow the log without rendering pages: the raster.
        """
        for kind, slot in list(self._plan(base)):
            if kind != SLOT:
                continue
            record = self.records[slot]
            if record.removed is not None:
                if record.removed > base:
                    yield slot, "removed"
            elif record.gseq > base:
                yield slot, "geometry"
            elif record.pseq > base:
                yield slot, "pose"

    def _entry(self, key, base):
        kind, n = key
        if kind == PLACEMENT:
            placement = self.placements[n]
            if placement.removed is not None:
                return ("premove", n) if placement.removed > base else None
            return ("pupsert", n) if placement.seq > base else None
        record = self.records[n]
        if record.removed is not None:
            if record.removed > base and not record.implied:
                return ("remove", n)
            return None
        if record.gseq > base:
            return ("full", n)
        if record.pseq > base:
            return ("pose", n)
        return None

    def _entry_size(self, entry) -> int:
        kind, n = entry
        if kind == "full":
            return len(self._fragment(n)) + 1 + 70
        if kind == "pose":
            return 70
        if kind == "pupsert":
            return len(self._placement_bytes(n)) + 1
        return len(str(n)) + 1

    def _plan(self, base: int) -> list[tuple[int, int]]:
        """The sorted keys changed after ``base``, extended with newer log entries."""
        cached = self._plans.get(base)
        if cached is None:
            start = bisect.bisect_right(self.log, (base, (9, 10**12)))
            keys = {key for _, key in self.log[start:]}
            cached = (len(self.log), sorted(keys), keys)
        else:
            consumed, ordered, keys = cached
            for _, key in self.log[consumed:]:
                if key not in keys:
                    keys.add(key)
                    bisect.insort(ordered, key)
            cached = (len(self.log), ordered, keys)
        self._plans[base] = cached
        self._plans.move_to_end(base)
        while len(self._plans) > PASS_PLAN_CACHE:
            self._plans.popitem(last=False)
        return cached[1]

    def _delta(self, cursor, base, pinned, position, max_records) -> "StreamPage":
        key = ("d", cursor, self.head, max_records)
        page = self._cached_page(key)
        if page is not None:
            return page
        plan = self._plan(base)
        start = 0 if position is None else bisect.bisect_right(plan, position)
        entries, last, size = [], position, 0
        for index in range(start, len(plan)):
            self.stats.records_visited += 1
            entry = self._entry(plan[index], base)
            if entry is None:
                continue
            entry_size = self._entry_size(entry)
            if len(entries) == max_records or (
                entries and size + entry_size > PAGE_BYTE_CAP
            ):
                break
            entries.append(entry)
            last, size = plan[index], size + entry_size
        else:
            last = None
        if last is None:
            next_cursor, complete = f"{self.epoch}.{pinned}", pinned == self.head
        else:
            next_cursor = f"{self.epoch}.d{base}.{pinned}.{last[0]}.{last[1]}"
            complete = False
        carried = {
            self.records[n].placement
            for kind, n in entries
            if kind == "full" and self.placements[self.records[n].placement].seq > base
        }
        return self._store_page(
            key, self._render(False, next_cursor, complete, entries, carried)
        )

    def _bootstrap(self, cursor: Cursor | None, max_records) -> "StreamPage":
        reset = cursor is None
        pinned = self.head if reset else cursor.pinned
        key = ("b", None if reset else (cursor.pinned, cursor.position))
        key += (self.head, max_records)
        page = self._cached_page(key)
        if page is not None:
            return page
        cached = self._bootstrap_order
        if cached is None or cached[:2] != (pinned, self.head):
            alive = [
                slot
                for slot, record in self.records.items()
                if record.removed is None and record.birth <= pinned
            ]
            alive.sort(key=self._keyset)
            cached = (pinned, self.head, alive, [self._keyset(s) for s in alive])
            self._bootstrap_order = cached
        order, keys = cached[2], cached[3]
        start = 0 if reset else bisect.bisect_right(keys, cursor.position)
        entries, size = [], 0
        for slot in order[start:]:
            self.stats.records_visited += 1
            entry_size = self._entry_size(("full", slot))
            if len(entries) == max_records or (
                entries and size + entry_size > PAGE_BYTE_CAP
            ):
                break
            entries.append(("full", slot))
            size += entry_size
        if start + len(entries) < len(order):
            slot = entries[-1][1]
            observed = self.records[slot].value["observed_at_ns"]
            next_cursor = f"{self.epoch}.b{pinned}.{observed}.{slot}"
            complete = False
        else:
            next_cursor, complete = f"{self.epoch}.{pinned}", pinned == self.head
        alive_placements = {
            index for index, p in self.placements.items() if p.removed is None
        }
        return self._store_page(
            key,
            self._render(reset, next_cursor, complete, entries, alive_placements),
        )

    def _keyset(self, slot: int) -> tuple[int, int]:
        return (-int(self.records[slot].value["observed_at_ns"]), -slot)

    def _fragment(self, slot: int) -> bytes:
        record = self.records[slot]
        key = (slot, record.gseq)
        fragment = self._fragments.get(key)
        if fragment is None:
            value = {name: record.value[name] for name in GEOMETRY_FIELDS}
            value.update(slot=slot, owner=record.owner, placement=record.placement)
            fragment = dumps(value)
            self.stats.fragments_encoded += 1
            self._fragments[key] = fragment
            while len(self._fragments) > FRAGMENT_CACHE:
                self._fragments.popitem(last=False)
        return fragment

    def _placement_bytes(self, index: int) -> bytes:
        return dumps({"index": index, **self.placements[index].value})

    def _render(self, reset, cursor, complete, entries, carried) -> "StreamPage":
        placements = sorted({n for kind, n in entries if kind == "pupsert"} | carried)
        transforms = sorted(
            (n, self.records[n].pub) for kind, n in entries if kind in ("full", "pose")
        )
        body = b"".join(
            (
                self._identity,
                b',"reset":',
                b"true" if reset else b"false",
                b',"cursor":',
                dumps(cursor),
                b',"head":',
                str(self.head).encode(),
                b',"complete":',
                b"true" if complete else b"false",
                b',"header":',
                self._header_bytes,
                b',"placements":[',
                b",".join(self._placement_bytes(n) for n in placements),
                b'],"removed_placements":',
                dumps(sorted(n for kind, n in entries if kind == "premove")),
                b',"removed":',
                dumps(sorted(n for kind, n in entries if kind == "remove")),
                b',"submaps":[',
                b",".join(self._fragment(n) for kind, n in entries if kind == "full"),
                b'],"transforms":"',
                encode_transforms(transforms).encode(),
                b'"}',
            )
        )
        self.stats.pages_rendered += 1
        self.stats.bytes_rendered += len(body)
        return StreamPage(200, cursor, body, entries=len(entries))

    def _cached_page(self, key) -> "StreamPage | None":
        page = self._pages.get(key)
        if page is not None:
            self._pages.move_to_end(key)
        return page

    def _store_page(self, key, page: "StreamPage") -> "StreamPage":
        self._pages[key] = page
        while len(self._pages) > 16:
            self._pages.popitem(last=False)
        return page


@dataclass
class StreamPage:
    """One answer: the status, the cursor its ETag quotes, and the JSON body."""

    status: int
    cursor: str
    body: bytes | None
    entries: int = 0
    gzipped: bytes | None = field(default=None, repr=False)


def matrix(value) -> tuple[tuple[float, ...], ...]:
    """A 4x4 transform as nested float tuples, so equal poses compare equal."""
    # Validated transforms (``validate_se3``) are already nested float tuples.
    if type(value) is tuple and type(value[0]) is tuple:
        return value
    return tuple(tuple(float(v) for v in row) for row in value)
