"""Per-owner normalisation that reuses the work of the owner's last publication.

``_normalize_envelope`` rebuilds every submap through the autonomy schema and
round-trips it, about 0.6 ms a submap: 1.25 s for each publication of a
2000-submap robot, although a keyframe changes one submap and moves the
rest. ``OwnerState`` keeps what the schema accepted, per submap, chunk and
manifest metadata. For a delta publication it reads the store's change
journal: the store built every submap the delta did not name from the
previous publication, so only the upserted submaps go through the schema and
only the pose updates are validated. Without a journal (a full publication)
it compares each raw submap's canonical bytes with the accepted ones: type
by type, since ``True == 1`` and ``1 == 1.0`` in Python but not in the
schema or the snapshot hash.

Equivalence with the reference is by construction: the fast parse either
produces exactly the parsed manifests the reference parse would, or gives up
(``_Miss``) and the reference parse runs, raising its own errors. The rules
after parsing (``_normalized``) are shared.
"""

from __future__ import annotations

import hashlib
from dataclasses import asdict, dataclass

import numpy as np
from typing import Any

from autonomy.contracts import (
    SCHEMA_VERSION,
    MapManifest,
    _jsonable,
    validate_se3,
)
from autonomy.replication import canonical, snapshot_runs
from .replica_components import (
    ParsedManifest,
    _chunk,
    _envelope_header,
    _submap,
    _submap_parts,
    _normalized,
    _parse_manifests,
    _revision,
    _snapshot_parts,
    digest,
)

MANIFEST_KEYS = frozenset(
    {
        "map_id",
        "layer_id",
        "frame_id",
        "graph_revision",
        "geometry_revision",
        "submaps",
        "chunks",
        "tombstones",
    }
)
SNAPSHOT_KEYS = frozenset({"schema", "snapshot_id", "generated_at_ns", "manifests"})
METADATA_KEYS = ("map_id", "layer_id", "frame_id", "tombstones")
POSE_KEYS = frozenset({"T_component_submap", "pose_revision"})


class _Miss(Exception):
    """The fast parse cannot vouch for this manifest; use the reference parse."""


@dataclass
class _Submap:
    raw_bytes: bytes  # canonical bytes of the raw submap without its pose
    value: dict  # the normalised value without its pose fields
    owner: str
    sizes: list
    raw_T: Any
    T: Any
    runs: frozenset  # the robot runs the raw submap references
    chunks: tuple  # (sha256, canonical bytes) of its raw chunk descriptors


def _same_bytes(schema_value: Any, raw: Any) -> bool:
    """Whether ``raw`` is the schema's own encoding, byte for byte.

    Equality by value would accept ``1`` for ``1.0``; the snapshot id is a
    hash of the schema's encoding, so the fast path only accepts raw values
    that encode to the same bytes.
    """
    return canonical(_jsonable(schema_value)) == canonical(raw)


def _without_pose(value: dict) -> dict:
    return {key: item for key, item in value.items() if key not in POSE_KEYS}


def _stable_id(raw: dict) -> str:
    key = raw["submap_id"]
    return f"{key['robot_id']}/{key['session_id']}/submap/{key['seq']}" + (
        "/depth" if key.get("source") == "depth" else ""
    )


_SCREEN_MARGIN = 1e-9


def _validated_se3(raws: list) -> list:
    """``validate_se3`` of each 4 x 4 row list of floats, vectorised.

    numpy accepts a matrix only when it is inside every tolerance of
    ``validate_se3`` by a margin far above the rounding of either order of
    summation; any other matrix goes through ``validate_se3`` itself, which
    raises or accepts it exactly as the reference does.
    """
    A = np.asarray(raws, dtype=np.float64)
    ok = np.isfinite(A).all(axis=(1, 2))
    bottom = np.abs(A[:, 3, :] - np.array([0.0, 0.0, 0.0, 1.0]))
    ok &= (bottom <= 1e-9 - 1e-12).all(axis=1)
    R = A[:, :3, :3]
    gram = np.einsum("nki,nkj->nij", R, R) - np.eye(3)
    ok &= (np.abs(gram) < 1e-5 - _SCREEN_MARGIN).all(axis=(1, 2))
    with np.errstate(invalid="ignore"):
        det = np.linalg.det(R)
    ok &= np.abs(det - 1.0) < 1e-5 - _SCREEN_MARGIN
    return [
        (
            tuple(tuple(row) for row in raw)
            if good
            else validate_se3(raw, "T_component_submap")
        )
        for raw, good in zip(raws, ok.tolist())
    ]


class OwnerState:
    """One owner's normalisation cache (design 2.3); ``normalize`` is exact."""

    def __init__(self):
        self._submaps: dict[tuple[str, str], _Submap] = {}
        self._chunks: dict[str, bytes] = {}
        self._metadata: dict[str, dict] = {}
        self._geometry: dict[str, str] = {}  # component -> verified revision
        self._chunk_values: dict[str, list] = {}
        # (run_id, revision) of the publication the caches describe.
        self.basis: tuple[str, int] | None = None
        self.stats = {"reference_parses": 0, "submaps_parsed": 0}
        self.stats.update(pose_updates_checked=0, journal_parses=0)
        self.stats["submaps_visited"] = 0
        self._pending: list = []  # moved submaps, their transforms unvalidated
        self._pending_values: list = []  # (moved submap, the value it fills)

    def normalize(
        self, envelope: dict, *, snapshot_verified: bool = False, changes=None
    ) -> dict:
        """``_normalize_envelope(envelope)``, reusing unchanged submaps.

        ``snapshot_verified``: the store already checked that the snapshot id
        hashes these manifests (a delta publication), so it is not re-hashed.
        ``changes``: the store's ``ReplicaChange``s from ``self.basis`` to
        this publication, when the store has them.
        """
        try:
            snapshot_value, raw_manifests = _snapshot_parts(envelope)
            self._pending, self._pending_values = [], []
            if self._journal_applies(envelope, changes):
                parsed, runs = self._parse_journal(raw_manifests, changes)
                self.stats["journal_parses"] += 1
            else:
                parsed, runs = self._parse(
                    snapshot_value, raw_manifests, snapshot_verified
                )
            self._validate_pending()
            self.basis = (envelope["run_id"], envelope["revision"])
            header = _envelope_header(envelope, references=runs)
            return _normalized(envelope, header, snapshot_value, parsed)
        except (_Miss, AttributeError, KeyError, TypeError, ValueError):
            # Anything the fast path cannot vouch for, including an invalid
            # publication, takes the reference path and its exact errors.
            pass
        self.stats["reference_parses"] += 1
        self.basis = None
        header = _envelope_header(envelope)
        snapshot_value, raw_manifests = _snapshot_parts(envelope)
        parsed = _parse_manifests(snapshot_value, raw_manifests)
        self._learn(raw_manifests, parsed)
        self.basis = (envelope["run_id"], envelope["revision"])
        return _normalized(envelope, header, snapshot_value, parsed)

    def _journal_applies(self, envelope, changes) -> bool:
        if not changes or self.basis is None:
            return False
        if (envelope.get("run_id"), changes[0].base_revision) != self.basis:
            return False
        last = changes[-1]
        snapshot = envelope.get("snapshot") or {}
        return (
            last.revision == envelope.get("revision")
            and last.verified_snapshot_id == snapshot.get("snapshot_id")
            and all(
                change.components is not None and change.verified_snapshot_id
                for change in changes
            )
        )

    def _learn(self, raw_manifests: list, parsed: list) -> None:
        submaps, chunks, metadata, geometry, values = {}, {}, {}, {}, {}
        for raw, manifest in zip(raw_manifests, parsed):
            component_id = manifest.graph_revision.component_id
            metadata[component_id] = {key: raw[key] for key in METADATA_KEYS}
            geometry[component_id] = raw["geometry_revision"]
            values[component_id] = manifest.chunk_values
            for raw_submap, (owner, value, sizes) in zip(
                raw["submaps"], manifest.submaps
            ):
                self.stats["submaps_parsed"] += 1
                submaps[(component_id, value["submap_id"])] = _cached(
                    raw_submap, owner, value, sizes
                )
            for raw_chunk in raw["chunks"]:
                chunks[raw_chunk["sha256"]] = canonical(raw_chunk)
        self._submaps, self._chunks, self._metadata = submaps, chunks, metadata
        self._geometry, self._chunk_values = geometry, values

    def _check_snapshot(self, snapshot_value, raw_manifests, verified) -> None:
        if set(snapshot_value) != SNAPSHOT_KEYS:
            raise _Miss
        generated = snapshot_value["generated_at_ns"]
        if snapshot_value["schema"] != SCHEMA_VERSION or type(generated) is not int:
            raise _Miss
        if generated < 0 or not isinstance(snapshot_value["snapshot_id"], str):
            raise _Miss
        if not verified:
            content = canonical(
                [{"schema": SCHEMA_VERSION, **raw} for raw in raw_manifests]
            )
            if hashlib.sha256(content).hexdigest() != snapshot_value["snapshot_id"]:
                raise _Miss

    def _parse(self, snapshot_value, raw_manifests, snapshot_verified):
        """Without a journal: every submap's bytes against the accepted ones."""
        self._check_snapshot(snapshot_value, raw_manifests, snapshot_verified)
        seen: dict[tuple[str, str], _Submap] = {}
        parsed = [self._manifest(raw, seen, None) for raw in raw_manifests]
        runs = self._keep(seen, raw_manifests)
        self._chunks = {
            name: encoded for cached in seen.values() for name, encoded in cached.chunks
        }
        return parsed, runs

    def _parse_journal(self, raw_manifests, changes):
        """From the store's journal: only what the deltas named is checked.

        The store rebuilt every submap a delta did not name from the previous
        publication, which these caches describe, and it verified the
        snapshot id against the rebuilt manifests.
        """
        touched: dict[str, dict[str, set]] = {}
        for change in changes:
            for component_id, part in change.components.items():
                entry = touched.setdefault(
                    component_id, {"upserted": set(), "posed": set(), "meta": False}
                )
                entry["upserted"] |= part.upserted
                entry["posed"] |= part.pose_updated
                entry["meta"] = entry["meta"] or part.metadata_changed
                entry["upserted"] |= part.removed  # re-verify the geometry digest
        seen: dict[tuple[str, str], _Submap] = {}
        parsed = [self._manifest(raw, seen, touched) for raw in raw_manifests]
        return parsed, self._keep(seen, raw_manifests)

    def _keep(self, seen, raw_manifests) -> set:
        """Keep only what this publication holds; return its run references."""
        self._submaps = seen
        runs = set()
        for cached in seen.values():
            runs |= cached.runs
        return runs

    def _with_T(self, cached: _Submap, raw_T) -> _Submap:
        """``cached`` moved to ``raw_T``; validated later, in one batch.

        Only rows of floats qualify (1 equals 1.0 but hashes differently in
        the snapshot); anything else takes the reference parse.
        """
        if (
            type(raw_T) is not list
            or len(raw_T) != 4
            or any(
                type(row) is not list
                or len(row) != 4
                or any(type(v) is not float for v in row)
                for row in raw_T
            )
        ):
            raise _Miss
        if raw_T == cached.raw_T:
            return cached
        self.stats["pose_updates_checked"] += 1
        moved = _Submap(
            cached.raw_bytes,
            cached.value,
            cached.owner,
            cached.sizes,
            raw_T,
            None,
            cached.runs,
            cached.chunks,
        )
        self._pending.append(moved)
        return moved

    def _validate_pending(self) -> None:
        """Validate the moved transforms at once and put them in place.

        Each is accepted as ``validate_se3`` would accept it (exception E6).
        """
        pending, self._pending = self._pending, []
        values, self._pending_values = self._pending_values, []
        if pending:
            transforms = _validated_se3([moved.raw_T for moved in pending])
            for moved, T in zip(pending, transforms):
                moved.T = T
        for moved, value in values:
            value["T_component_submap"] = moved.T

    def _manifest(self, raw: dict, seen: dict, touched) -> ParsedManifest:
        """One manifest: in journal mode (``touched`` given) or compare mode."""
        if type(raw) is not dict:
            raise _Miss
        revision = _revision(raw["graph_revision"])
        component_id = revision.component_id
        journal = touched is not None
        change = touched.get(component_id) if journal else None
        # Compare mode checks every manifest; journal mode those a delta sent.
        wired = not journal or change is not None
        if wired:
            if set(raw) != MANIFEST_KEYS:
                raise _Miss
            if type(raw["submaps"]) is not list or type(raw["chunks"]) is not list:
                raise _Miss
            metadata = {key: raw[key] for key in METADATA_KEYS}
            if (change and change["meta"]) or self._metadata.get(
                component_id
            ) != metadata:
                self._check_metadata(raw, revision)
                self._metadata[component_id] = metadata
        elif component_id not in self._chunk_values:
            raise _Miss
        upserted = change["upserted"] if change else ()
        posed = change["posed"] if change else ()
        geometry_changed = (
            not journal
            or bool(upserted)
            or raw["geometry_revision"] != self._geometry.get(component_id)
        )
        pose_value = {
            "component_id": revision.component_id,
            "epoch": revision.epoch,
            "revision": revision.revision,
        }
        submaps, content, expected = [], [], {}
        for raw_submap in raw["submaps"]:
            self.stats["submaps_visited"] += 1
            key = (component_id, _stable_id(raw_submap))
            if key in seen:
                raise _Miss
            cached = self._submaps.get(key)
            if not journal:
                if _revision(raw_submap["pose_revision"]) != revision:
                    raise _Miss
                if cached is None or cached.raw_bytes != canonical(
                    _without_pose(raw_submap)
                ):
                    cached = self._parse_submap(raw_submap, revision)
                cached = self._with_T(cached, raw_submap["T_component_submap"])
                expected.update(cached.chunks)
            elif cached is None or key[1] in upserted:
                cached = self._parse_submap(raw_submap, revision)
            elif key[1] in posed:
                if _revision(raw_submap["pose_revision"]) != revision:
                    raise _Miss
                cached = self._with_T(cached, raw_submap["T_component_submap"])
            seen[key] = cached
            value = dict(cached.value)
            value["pose_revision"] = dict(pose_value)
            value["T_component_submap"] = cached.T
            if cached.T is None:
                self._pending_values.append((cached, value))
            submaps.append((cached.owner, value, cached.sizes))
            if geometry_changed:
                content.append(
                    (
                        value["submap_id"],
                        value["geometry_revision"],
                        [chunk["sha256"] for chunk in value["chunks"]],
                    )
                )
        if geometry_changed:
            content.sort(key=lambda item: item[0])
            if raw["geometry_revision"] != digest(content):
                raise _Miss
            self._geometry[component_id] = raw["geometry_revision"]
        if not journal:
            self._check_chunks(raw["chunks"], expected)
        if wired:
            # A delta's chunk table is rebuilt by the store from its submaps.
            self._chunk_values[component_id] = [dict(c) for c in raw["chunks"]]
        return ParsedManifest(
            revision,
            raw["frame_id"],
            submaps,
            self._chunk_values[component_id],
            tuple(raw["tombstones"]),
        )

    def _check_chunks(self, raw_chunks: list, expected: dict) -> None:
        """The chunk table covers the submaps' chunks exactly, byte for byte."""
        actual = {}
        for raw_chunk in raw_chunks:
            name = raw_chunk["sha256"] if type(raw_chunk) is dict else None
            if name in actual:
                raise _Miss
            encoded = canonical(raw_chunk)
            if self._chunks.get(name) != encoded:
                if not _same_bytes(asdict(_chunk(raw_chunk)), raw_chunk):
                    raise _Miss
                self._chunks[name] = encoded
            actual[name] = encoded
        if actual != expected:
            raise _Miss

    @staticmethod
    def _check_metadata(raw: dict, revision) -> None:
        """What the schema checks of a manifest apart from its submaps."""
        manifest = MapManifest(
            map_id=raw["map_id"],
            layer_id=raw["layer_id"],
            frame_id=raw["frame_id"],
            graph_revision=revision,
            geometry_revision="0" * 64,
            submaps=(),
            chunks=(),
            tombstones=tuple(raw["tombstones"]),
        )
        if any(not isinstance(item, str) or not item for item in manifest.tombstones):
            raise _Miss
        encoded = manifest.to_dict()
        for key in (*METADATA_KEYS, "graph_revision"):
            if canonical(encoded[key]) != canonical(raw[key]):
                raise _Miss

    def _parse_submap(self, raw_submap: dict, revision) -> _Submap:
        """One new or changed submap through the schema, as the reference does."""
        if type(raw_submap) is not dict:
            raise _Miss
        submap = _submap(raw_submap)
        if submap.pose_revision != revision:
            raise _Miss
        if not _same_bytes(asdict(submap), raw_submap):
            raise _Miss
        self.stats["submaps_parsed"] += 1
        owner, value, sizes = _submap_parts(submap)
        return _cached(raw_submap, owner, value, sizes)


def _cached(raw_submap: dict, owner: str, value: dict, sizes) -> _Submap:
    return _Submap(
        canonical(_without_pose(raw_submap)),
        _without_pose(value),
        owner,
        sizes,
        raw_submap["T_component_submap"],
        value["T_component_submap"],
        frozenset(snapshot_runs(raw_submap)),
        tuple((c["sha256"], canonical(c)) for c in raw_submap["chunks"]),
    )
