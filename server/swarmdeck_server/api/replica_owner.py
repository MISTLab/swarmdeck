"""Per-owner normalisation that reuses the work of the owner's last publication.

``_normalize_envelope`` rebuilds every submap through the autonomy schema and
round-trips it, about 0.6 ms a submap: 1.25 s for each publication of a
2000-submap robot, although a keyframe changes one submap and moves the
rest. ``OwnerState`` keeps what the reference parse accepted, per submap,
chunk and manifest metadata, and accepts a publication by comparing its raw
values with those: a submap whose geometry is unchanged costs a small dict
comparison, and a moved one a transform validation.

Equivalence with the reference is by construction: the fast parse either
produces exactly the parsed manifests the reference parse would, or gives up
(``_Miss``) and the reference parse runs, raising its own errors. The rules
after parsing (``_normalized``) are shared.
"""

from __future__ import annotations

import hashlib
from dataclasses import asdict, dataclass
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
    raw: dict  # the raw submap without its pose fields
    value: dict  # the normalised value without its pose fields
    owner: str
    sizes: list
    raw_T: Any
    T: Any
    runs: frozenset  # the robot runs the raw submap references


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
    return f"{key['robot_id']}/{key['session_id']}/submap/{key['seq']}"


class OwnerState:
    """One owner's normalisation cache (design 2.3); ``normalize`` is exact."""

    def __init__(self):
        self._submaps: dict[tuple[str, str], _Submap] = {}
        self._chunks: dict[str, dict] = {}
        self._metadata: dict[str, dict] = {}
        self.stats = {"reference_parses": 0, "submaps_parsed": 0}
        self.stats["pose_updates_checked"] = 0

    def normalize(self, envelope: dict, *, snapshot_verified: bool = False) -> dict:
        """``_normalize_envelope(envelope)``, reusing unchanged submaps.

        ``snapshot_verified``: the store already checked that the snapshot id
        hashes these manifests (a delta publication), so it is not re-hashed.
        """
        try:
            snapshot_value, raw_manifests = _snapshot_parts(envelope)
            parsed, runs = self._parse(snapshot_value, raw_manifests, snapshot_verified)
            header = _envelope_header(envelope, references=runs)
            return _normalized(envelope, header, snapshot_value, parsed)
        except (_Miss, AttributeError, KeyError, TypeError, ValueError):
            # Anything the fast path cannot vouch for, including an invalid
            # publication, takes the reference path and its exact errors.
            pass
        self.stats["reference_parses"] += 1
        header = _envelope_header(envelope)
        snapshot_value, raw_manifests = _snapshot_parts(envelope)
        parsed = _parse_manifests(snapshot_value, raw_manifests)
        self._learn(raw_manifests, parsed)
        return _normalized(envelope, header, snapshot_value, parsed)

    def _learn(self, raw_manifests: list, parsed: list) -> None:
        submaps, chunks, metadata = {}, {}, {}
        for raw, manifest in zip(raw_manifests, parsed):
            component_id = manifest.graph_revision.component_id
            metadata[component_id] = {key: raw[key] for key in METADATA_KEYS}
            for raw_submap, (owner, value, sizes) in zip(
                raw["submaps"], manifest.submaps
            ):
                self.stats["submaps_parsed"] += 1
                submaps[(component_id, value["submap_id"])] = _Submap(
                    _without_pose(raw_submap),
                    _without_pose(value),
                    owner,
                    sizes,
                    raw_submap["T_component_submap"],
                    value["T_component_submap"],
                    frozenset(snapshot_runs(raw_submap)),
                )
            for raw_chunk in raw["chunks"]:
                chunks[raw_chunk["sha256"]] = raw_chunk
        self._submaps, self._chunks, self._metadata = submaps, chunks, metadata

    def _parse(self, snapshot_value, raw_manifests, snapshot_verified) -> list:
        if set(snapshot_value) != SNAPSHOT_KEYS:
            raise _Miss
        generated = snapshot_value["generated_at_ns"]
        if snapshot_value["schema"] != SCHEMA_VERSION or type(generated) is not int:
            raise _Miss
        if generated < 0 or not isinstance(snapshot_value["snapshot_id"], str):
            raise _Miss
        if not snapshot_verified:
            content = canonical(
                [{"schema": SCHEMA_VERSION, **raw} for raw in raw_manifests]
            )
            if hashlib.sha256(content).hexdigest() != snapshot_value["snapshot_id"]:
                raise _Miss
        seen: dict[tuple[str, str], _Submap] = {}
        parsed = [self._manifest(raw, seen) for raw in raw_manifests]
        runs = set()
        for cached in seen.values():
            runs |= cached.runs
        # Keep only what this publication holds, so the cache stays bounded.
        self._submaps = seen
        self._chunks = {
            raw_chunk["sha256"]: raw_chunk
            for raw in raw_manifests
            for raw_chunk in raw["chunks"]
        }
        return parsed, runs

    def _manifest(self, raw: dict, seen: dict) -> ParsedManifest:
        if type(raw) is not dict or set(raw) != MANIFEST_KEYS:
            raise _Miss
        revision = _revision(raw["graph_revision"])
        component_id = revision.component_id
        metadata = {key: raw[key] for key in METADATA_KEYS}
        if self._metadata.get(component_id) != metadata:
            self._check_metadata(raw, revision)
            self._metadata[component_id] = metadata
        if type(raw["submaps"]) is not list or type(raw["chunks"]) is not list:
            raise _Miss
        submaps, expected_chunks, content = [], {}, []
        for raw_submap in raw["submaps"]:
            if type(raw_submap) is not dict:
                raise _Miss
            key = (component_id, _stable_id(raw_submap))
            if key in seen:
                raise _Miss
            if _revision(raw_submap["pose_revision"]) != revision:
                raise _Miss
            cached = self._submaps.get(key)
            if cached is None or _without_pose(raw_submap) != cached.raw:
                cached = self._parse_submap(raw_submap, revision)
            raw_T = raw_submap["T_component_submap"]
            # By type too: 1 equals 1.0 but hashes differently in the snapshot.
            if raw_T != cached.raw_T or any(
                type(v) is not float for row in raw_T for v in row
            ):
                self.stats["pose_updates_checked"] += 1
                T = validate_se3(raw_T, "T_component_submap")
                if not all(type(v) is float for row in raw_T for v in row):
                    raise _Miss
                if [list(row) for row in T] != raw_T:
                    raise _Miss
                cached = _Submap(
                    cached.raw,
                    cached.value,
                    cached.owner,
                    cached.sizes,
                    raw_T,
                    T,
                    cached.runs,
                )
            seen[key] = cached
            value = dict(cached.value)
            value["pose_revision"] = {
                "component_id": revision.component_id,
                "epoch": revision.epoch,
                "revision": revision.revision,
            }
            value["T_component_submap"] = cached.T
            submaps.append((cached.owner, value, cached.sizes))
            for raw_chunk in cached.raw["chunks"]:
                expected_chunks[raw_chunk["sha256"]] = raw_chunk
            content.append(
                (
                    value["submap_id"],
                    value["geometry_revision"],
                    [chunk["sha256"] for chunk in value["chunks"]],
                )
            )
        actual_chunks = {}
        for raw_chunk in raw["chunks"]:
            name = raw_chunk["sha256"] if type(raw_chunk) is dict else None
            if name in actual_chunks:
                raise _Miss
            if self._chunks.get(name) != raw_chunk:
                if not _same_bytes(asdict(_chunk(raw_chunk)), raw_chunk):
                    raise _Miss
                self._chunks[name] = raw_chunk
            actual_chunks[name] = raw_chunk
        if actual_chunks != expected_chunks:
            raise _Miss
        content.sort(key=lambda item: item[0])
        if raw["geometry_revision"] != digest(content):
            raise _Miss
        return ParsedManifest(
            revision,
            raw["frame_id"],
            submaps,
            [dict(raw_chunk) for raw_chunk in raw["chunks"]],
            tuple(raw["tombstones"]),
        )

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
        if any(encoded[key] != raw[key] for key in METADATA_KEYS):
            raise _Miss
        if encoded["graph_revision"] != raw["graph_revision"]:
            raise _Miss

    def _parse_submap(self, raw_submap: dict, revision) -> _Submap:
        """One new or changed submap through the schema, as the reference does."""
        submap = _submap(raw_submap)
        if submap.pose_revision != revision:
            raise _Miss
        if not _same_bytes(asdict(submap), raw_submap):
            raise _Miss
        self.stats["submaps_parsed"] += 1
        owner, value, sizes = _submap_parts(submap)
        return _Submap(
            _without_pose(raw_submap),
            _without_pose(value),
            owner,
            sizes,
            raw_submap["T_component_submap"],
            value["T_component_submap"],
            frozenset(snapshot_runs(raw_submap)),
        )
