#!/usr/bin/env python3
"""Continuously turn coherent onboard map snapshots into MOLA metric maps.

The capture/graph process owns ``snapshot.json`` and immutable chunks. This
worker only consumes them. Each component is imported independently, then the
complete generation is published as a self-described product under
``<peer>/mola/``:

1. the component artifacts (``components/*.metricmap`` and, with planner maps,
   ``components/*.sdpg``), each written once and never modified;
2. ``source.json``: the exact bytes of the ``snapshot.json`` the generation was
   built from, written to a temporary file in the same directory and
   ``os.replace``d;
3. ``index.json``: atomically replaced last; its ``source_sha256`` and
   ``source_snapshot_id`` describe ``source.json``.

Readers (``autonomy/product_authority.py``'s ``read_published_product``,
which gates the bridge's map authority, and the MGG planner's ``MolaMap``
loader) read ``index.json`` and then ``source.json`` and
require ``sha256(source.json bytes) == index.source_sha256`` and
``source.snapshot_id == index.source_snapshot_id``. A mismatch means the pair
is mid-replacement and the reader retries briefly. Readers never read
``snapshot.json``: that file is the bridge's newest input and may be ahead of
the product.

``mola/worker.json`` is not part of the product: it records the outcome of
this worker's last build attempt for the peer (``error`` empty after a
published build), so a component that has outgrown the point budget, whose
product then stays at the last revision that fit, is reported by the bridge
in ``status.json`` as ``product_error`` instead of only in this log.

A completed build is therefore always published, even when ``snapshot.json``
moved on during the build. The earlier protocol validated ``index.json``
against the current ``snapshot.json`` bytes, so a build whose source changed
mid-way had to be discarded together with the native runtime state. On the
benchbot deployment (2026-09-18) the Swarm-SLAM bridge replaced
``snapshot.json`` about once per second while a robot drove, while one native
build took about 1.5 s for 90 keyframes; most builds were discarded, products
were published only 10 to 27 s apart, and 62% of MGG plan requests ran without
a map. Publishing the older-but-coherent generation keeps a map available
while the next build catches up.

Peers are built concurrently, each through its own native runtime. Every
product re-imports every keyframe, so one build takes about 1.2 s per 60
keyframes and grows linearly with the keyframe count (benchbot, 2026-09-18).
Building four robots in turn through one runtime made a robot's product
interval the sum of four builds: 2 to 6 s at 60 keyframes, reaching 20 s or
more later in a mission, which is how far the planner map then lags the robot.
``run_once`` decides on the calling thread which peers need a build and runs
those builds on a thread pool of ``parallel_peers`` workers
(``--parallel-peers``, default 4). Each build touches only its peer's
directories and its peer's ``swarmdeck-mola-import --serve`` process, so a
native failure on one peer restarts that runtime alone.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import json
import multiprocessing
import signal
import os
import shutil
import sys
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from autonomy.map_epochs import (
    map_epoch_lock,
    read_map_epoch,
    snapshot_epoch_dependencies,
    assert_map_epoch_dependencies,
)

try:
    from mola_process import MolaProcessError, NativeRequestError, PersistentImporter
except ModuleNotFoundError:  # Imported as swarmdeck_peer.mola_worker in tests.
    from swarmdeck_peer.mola_process import (
        MolaProcessError,
        NativeRequestError,
        PersistentImporter,
    )

SCHEMA = "swarmdeck.autonomy.v1"
MAX_SNAPSHOT_BYTES = 64 * 1024 * 1024
DEFAULT_MAX_OUTPUT_BYTES = 1024 * 1024 * 1024
# Shared native materialized-point limit, not the sum of historical captures.
# Metric geometry and planner surface extrema are compacted independently;
# original qualified rays feed retained planner evidence. MGG bounds materialized
# samples through map.mola.max_voxels and verifies raw source counts separately.
DEFAULT_MAX_POINTS_PER_MAP = 4_000_000
# Native metric-only coarsening: 5 cm doubled at most six times. Planner
# evidence retains its independent 20 cm grid and original measured rays.
METRIC_RESOLUTIONS_M = tuple(0.05 * 2**step for step in range(7))
# A replacement holds old and new metric geometry and planner evidence at once:
# a 4 M-voxel planner map with its samples (~8 M) plus a background rebuild's
# 1.25x reservation, with margin.
DEFAULT_MAX_RESIDENT_POINTS = 18_000_000
DEFAULT_MAX_MAPS = 256
DEFAULT_PARALLEL_PEERS = 4
# A pose correction rebuilds a component: the MOLA replace and a planner grid
# that re-carves every keyframe's rays. Measured on the workstation
# (2026-09-26, run 7's robot_1 and robot_2 captures): the replace takes about
# 3 ms per keyframe and the planner rebuild about 4 ms, 11 s at 1,737
# keyframes; replaying those keyframes twice and four times, the planner took
# 15 to 17 s at 3,470 and 24 to 27 s at 6,950 (with the replace, about 26
# and 47 s). A fixed `--timeout` of 30 s would kill such rebuilds from about
# 4,000 keyframes on, and a killed runtime restarts into the same full
# rebuild, so the product would stay frozen. Each apply therefore gets `--timeout`
# plus this allowance per keyframe of its component, about twice the measured
# cost: 60 s at 3,000 keyframes, 90 s at 6,000. The previous product stays
# published until the rebuild completes.
NATIVE_TIMEOUT_PER_KEYFRAME_S = 0.01
# ``<peer>/mola/worker.json``: the outcome of this worker's last build attempt
# for the peer, written after every attempt. ``error`` is empty after a
# published build and the failure message otherwise; ``source_sha256`` names
# the ``snapshot.json`` bytes the attempt read. The bridge folds ``error``
# into the peer's ``status.json`` as ``product_error``.
WORKER_STATUS_VERSION = 1
WORKER_STATUS_MAX_ERROR_CHARS = 2000
# With planner maps enabled, the archival loop (the complete metric product
# under ``<peer>/mola``) starts a peer's next build at most this often. Run 9
# (2026-09-27, four robots) measured its four native runtimes at 125-139 % CPU
# each, about 5.3 cores, re-importing every snapshot change, while nothing on
# the planning or UI path reads that product: MGG and the bridge's authority
# read ``<peer>/planning/mola`` and the UI raster reads the server's replica
# store. ``--archive-interval`` / ``SWARMDECK_MOLA_ARCHIVE_INTERVAL_S``
# configures it; 0 builds on every snapshot change as before.
DEFAULT_ARCHIVE_INTERVAL_S = 45.0
# Touching (creating or updating) ``<peer>/mola/archive.request`` asks the
# throttled archival loop for a build of that peer on its next poll, e.g.
# before a mission's maps are saved.
ARCHIVE_REQUEST_NAME = "archive.request"


class WorkerError(RuntimeError):
    """The source contract or native importer failed."""


def _strict_nonnegative_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise WorkerError(f"{name} must be a non-negative integer")
    return value


def _sha256_json(value: object) -> str:
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()


def _manifest_sha256(manifest: dict[str, object]) -> str:
    return _sha256_json(manifest)


def _geometry_fingerprint(manifest: dict[str, object]) -> str:
    """Hash the declared geometry membership without trusting its summary hash."""

    geometry = dict(manifest)
    geometry.pop("graph_revision", None)
    submaps = geometry.get("submaps")
    if not isinstance(submaps, list):
        raise WorkerError("manifest submaps must be a list")
    membership: list[dict[str, object]] = []
    for submap in submaps:
        if not isinstance(submap, dict):
            raise WorkerError("manifest submap must be an object")
        chunks = submap.get("chunks")
        if not isinstance(chunks, list):
            raise WorkerError("submap chunks must be a list")
        item = dict(submap)
        item.pop("T_component_submap", None)
        item.pop("pose_revision", None)
        membership.append(item)
    geometry["submaps"] = membership
    return _sha256_json(geometry)


def _canonical_mission_id(value: str) -> str:
    try:
        parsed = uuid.UUID(value)
    except (ValueError, AttributeError) as exc:
        raise ValueError("mission_id must be a canonical UUID") from exc
    canonical = str(parsed)
    if value != canonical:
        raise ValueError("mission_id must be a canonical UUID")
    return canonical


def _bounded_file_bytes(path: Path, maximum: int, label: str) -> bytes:
    try:
        with path.open("rb") as stream:
            raw = stream.read(maximum + 1)
            if len(raw) > maximum:
                raise WorkerError(f"{label} exceeds {maximum} byte limit")
            if stream.read(1):
                raise WorkerError(f"{label} exceeds {maximum} byte limit")
            # Atomic replacement changes the pathname, not this open inode.
            # Comparing a newer snapshot's size used to reject coherent reads.
            if os.fstat(stream.fileno()).st_size != len(raw):
                raise WorkerError(f"{label} changed while reading")
    except FileNotFoundError as exc:
        raise WorkerError(f"{label} disappeared while reading") from exc
    return raw


def _read_snapshot(path: Path) -> tuple[bytes, dict[str, object]]:
    raw = _bounded_file_bytes(path, MAX_SNAPSHOT_BYTES, "snapshot")
    try:
        value = json.loads(raw)
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise WorkerError("snapshot is not valid JSON") from exc
    if not isinstance(value, dict) or value.get("schema") != SCHEMA:
        raise WorkerError("unsupported autonomy snapshot schema")
    snapshot_id = value.get("snapshot_id")
    if (
        not isinstance(snapshot_id, str)
        or len(snapshot_id) != 64
        or any(char not in "0123456789abcdef" for char in snapshot_id)
    ):
        raise WorkerError("snapshot_id must be lowercase SHA-256")
    manifests = value.get("manifests")
    if not isinstance(manifests, list) or len(manifests) > 256:
        raise WorkerError("manifests must be a bounded list")
    seen: set[str] = set()
    for manifest in manifests:
        if not isinstance(manifest, dict):
            raise WorkerError("manifest must be an object")
        revision = manifest.get("graph_revision")
        if not isinstance(revision, dict):
            raise WorkerError("manifest graph_revision is required")
        component = revision.get("component_id")
        if not isinstance(component, str) or not component or len(component) > 128:
            raise WorkerError("component_id must be a nonempty bounded string")
        if component in seen:
            raise WorkerError("snapshot repeats a component_id")
        seen.add(component)
        _strict_nonnegative_int(revision.get("epoch"), "component epoch")
        _strict_nonnegative_int(revision.get("revision"), "component revision")
        geometry = manifest.get("geometry_revision")
        if (
            not isinstance(geometry, str)
            or len(geometry) != 64
            or any(char not in "0123456789abcdef" for char in geometry)
        ):
            raise WorkerError("geometry_revision must be lowercase SHA-256")
    return raw, value


def _file_identity(path: Path) -> tuple[int, int, int, int] | None:
    """Fields an atomic replacement changes, or None when the file is absent."""

    try:
        value = path.stat()
    except OSError:
        return None
    return (value.st_dev, value.st_ino, value.st_size, value.st_mtime_ns)


def _stat_matches(path: Path, expected_size: object, maximum: int) -> bool:
    """True when ``path`` is a file of exactly ``expected_size`` bytes.

    Two callers trust a sha256 they never recompute from `path`'s bytes: a
    previously published artifact this worker wrote once and never modifies
    (module docstring), trusting its own recorded sha256; and a component or
    planner map the persistent native runtime just wrote in this build,
    trusting the hash it reported for the exact bytes it wrote. Re-hashing a
    component that may be several megabytes, on every poll that finds
    nothing else to build, or a second time right after the process that
    wrote it already hashed it, costs as much as the import itself for a
    hash that would only ever match; `stat` still catches a missing,
    truncated or oversized file either way.
    """

    if not isinstance(expected_size, int) or not 0 < expected_size <= maximum:
        return False
    try:
        size = path.stat().st_size
    except OSError:
        return False
    return size == expected_size


def _write_fsynced(path: Path, payload: bytes) -> None:
    """Create ``path`` holding ``payload``, with its data fsynced."""

    with path.open("xb") as stream:
        stream.write(payload)
        stream.flush()
        os.fsync(stream.fileno())


def _fsync_directory(path: Path) -> None:
    directory = os.open(path, os.O_RDONLY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


def _atomic_bytes(path: Path, payload: bytes) -> None:
    """Replace ``path`` with ``payload`` through a fsynced sibling temporary."""

    temporary = path.with_name(f".{path.name}.{os.getpid()}.{uuid.uuid4().hex}.tmp")
    try:
        _write_fsynced(temporary, payload)
        os.replace(temporary, path)
        _fsync_directory(path.parent)
    finally:
        temporary.unlink(missing_ok=True)


def _json_bytes(value: object) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode() + b"\n"


def _atomic_json(path: Path, value: object) -> None:
    _atomic_bytes(path, _json_bytes(value))


@dataclass(frozen=True)
class ProcessResult:
    published: bool
    snapshot_id: str
    component_count: int
    # SHA-256 of the snapshot bytes the product was built from, which is also
    # the published source.json. run_once records it so an unchanged snapshot
    # is not rebuilt, even when snapshot.json moved on during the build.
    source_sha256: str
    planner_rebuild_pending: bool = False


class MolaWorker:
    def __init__(
        self,
        maps_root: Path,
        *,
        mission_id: str,
        importer: Path = Path(
            "/mapping_ws/install/swarmdeck_mapping/bin/swarmdeck-mola-import"
        ),
        timeout_s: float = 120.0,
        poll_s: float = 0.2,
        retry_s: float = 5.0,
        max_output_bytes: int = DEFAULT_MAX_OUTPUT_BYTES,
        max_points_per_map: int = DEFAULT_MAX_POINTS_PER_MAP,
        max_resident_points: int = DEFAULT_MAX_RESIDENT_POINTS,
        max_maps: int = DEFAULT_MAX_MAPS,
        keep_generations: int = 2,
        planner_maps: bool = False,
        planner_only: bool = False,
        parallel_peers: int = DEFAULT_PARALLEL_PEERS,
        min_build_interval_s: float = 0.0,
    ):
        if (
            timeout_s <= 0
            or poll_s <= 0
            or retry_s < 0
            or not min_build_interval_s >= 0
        ):
            raise ValueError("worker timing values are invalid")
        if (
            max_output_bytes <= 0
            or max_points_per_map <= 0
            or max_resident_points <= 0
            or max_maps <= 0
            or keep_generations < 1
        ):
            raise ValueError("worker runtime bounds are invalid")
        if (
            not isinstance(parallel_peers, int)
            or isinstance(parallel_peers, bool)
            or parallel_peers < 1
        ):
            raise ValueError("parallel_peers must be a positive integer")
        self.maps_root = Path(maps_root)
        self.importer = Path(importer)
        self.timeout_s = timeout_s
        self.poll_s = poll_s
        self.retry_s = retry_s
        self.max_output_bytes = max_output_bytes
        self.max_points_per_map = max_points_per_map
        self.max_resident_points = max_resident_points
        self.max_maps = max_maps
        self.keep_generations = keep_generations
        self.planner_maps = planner_maps or planner_only
        self.planner_only = planner_only
        self.mission_id = _canonical_mission_id(mission_id)
        self.parallel_peers = parallel_peers
        # A peer's next build starts at least this long after its last
        # published build started, unless ``mola/archive.request`` changed
        # since that build (DEFAULT_ARCHIVE_INTERVAL_S). A failed build is
        # retried after ``retry_s`` as before.
        self.min_build_interval_s = float(min_build_interval_s)
        self._published_build_started: dict[Path, float] = {}
        self._honoured_request: dict[Path, tuple[int, int, int, int] | None] = {}
        # Per-peer native state: one ``swarmdeck-mola-import --serve`` client
        # per peer root, created on the peer's first native build and closed
        # when the peer disappears or its runtime is invalidated, and the map
        # ids resident in that runtime. A build reads and writes only its own
        # peer's entries, so builds of different peers may run on different
        # threads without a lock; run_once iterates these dicts only while no
        # build is running.
        self._runtimes: dict[Path, PersistentImporter] = {}
        self._resident_by_peer: dict[Path, set[str]] = {}
        self._peer_runs: dict[Path, str | None] = {}
        # Poll bookkeeping, touched only on the thread that calls run_once.
        self._completed: dict[Path, str] = {}
        self._retry_after: dict[Path, float] = {}
        # snapshot.json's identity (`_file_identity`) the last time it was
        # actually read and hashed for a completed build. Unchanged between
        # polls, most of the time while a peer is parked, so the next poll
        # can skip re-reading and re-hashing the whole file.
        self._snapshot_identity: dict[Path, tuple[int, int, int, int]] = {}
        # The failure last logged per peer. A failing build is retried every
        # ``retry_s`` and the same message would otherwise repeat on every
        # retry (198 and 216 identical lines per robot on benchbot, mission
        # 1a8cc114); it is logged when it first appears, when it changes, and
        # once more when the peer publishes again. ``mola/worker.json``
        # carries the current state continuously.
        self._logged_errors: dict[Path, str] = {}

    def discover(self) -> tuple[Path, ...]:
        """Return this mission's peer roots, /maps/<mission>/<robot>/snapshot.json."""

        mission_root = self.maps_root / self.mission_id
        return tuple(
            sorted(path.parent for path in mission_root.glob("*/snapshot.json"))
        )

    @staticmethod
    def _map_id(peer_root: Path, component_id: str) -> str:
        peer_digest = hashlib.sha256(str(peer_root.resolve()).encode()).hexdigest()
        return f"{peer_digest}:{component_id}"

    def _product_peer(self, peer: Path) -> Path:
        return peer / "planning" if self.planner_only else peer

    def _published_artifacts(
        self, mola_root: Path, components_root: Path
    ) -> dict[str, dict[str, object]]:
        index_path = mola_root / "index.json"
        try:
            raw = _bounded_file_bytes(index_path, MAX_SNAPSHOT_BYTES, "MOLA index")
            value = json.loads(raw)
        except (OSError, WorkerError, UnicodeDecodeError, json.JSONDecodeError):
            return {}
        artifacts = value.get("artifacts") if isinstance(value, dict) else None
        if not isinstance(artifacts, list):
            return {}
        valid: dict[str, dict[str, object]] = {}
        for item in artifacts:
            if not isinstance(item, dict):
                continue
            component_id, relative = item.get("component_id"), item.get("path")
            expected_size, expected_sha = item.get("size_bytes"), item.get("sha256")
            if (
                not isinstance(component_id, str)
                or not isinstance(relative, str)
                or not isinstance(expected_size, int)
                or isinstance(expected_size, bool)
                or not isinstance(expected_sha, str)
            ):
                continue
            path = mola_root / relative
            if path.resolve().parent != components_root.resolve():
                continue
            artifact = dict(item)
            if "metric_resolution_m" in artifact:
                resolution = artifact["metric_resolution_m"]
                if (
                    isinstance(resolution, bool)
                    or not isinstance(resolution, (int, float))
                    or resolution not in METRIC_RESOLUTIONS_M
                ):
                    artifact.pop("metric_resolution_m")
                    print(
                        f"swarmdeck-mola-worker: {index_path}: warning: ignoring "
                        f"invalid metric_resolution_m for {component_id}",
                        flush=True,
                    )
            valid[component_id] = artifact
        return valid

    def _artifact_matches(self, mola_root: Path, item: dict[str, object]) -> bool:
        try:
            path = mola_root / str(item["path"])
        except KeyError:
            return False
        digest = item.get("sha256")
        if not isinstance(digest, str) or len(digest) != 64:
            return False
        # The published sha256 was already trusted when this artifact was
        # written (the native runtime's own response, or a prior `stat`
        # check); it never changes underneath an unmodified file, so
        # reconfirming reuse only needs to know the file is still there at
        # its recorded size.
        return _stat_matches(path, item.get("size_bytes"), self.max_output_bytes)

    def _planner_matches(self, mola_root: Path, item: dict[str, object]) -> bool:
        planner = item.get("planner")
        if not isinstance(planner, dict):
            return False
        expected = Path(str(item["path"])).with_suffix(".sdpg")
        if planner.get("path") != str(expected):
            return False
        return self._artifact_matches(mola_root, planner)

    @staticmethod
    def _validate_runtime_response(
        response: dict[str, object],
        *,
        request_mode: str,
        map_id: str,
        snapshot_id: str,
        source_sha: str,
        manifest: dict[str, object],
    ) -> None:
        revision = manifest["graph_revision"]
        assert isinstance(revision, dict)
        expected = {
            "mode": request_mode,
            "map_id": map_id,
            "source_snapshot_id": snapshot_id,
            "source_sha256": source_sha,
            "component_id": revision["component_id"],
            "epoch": revision["epoch"],
            "revision": revision["revision"],
            "geometry_revision": manifest["geometry_revision"],
        }
        for name in ("epoch", "revision"):
            _strict_nonnegative_int(response.get(name), f"native response {name}")
        if any(response.get(name) != value for name, value in expected.items()):
            raise WorkerError("native runtime response does not match the request")
        resolution = response.get("metric_resolution_m", 0.05)
        if isinstance(resolution, bool) or resolution not in METRIC_RESOLUTIONS_M:
            raise WorkerError("native metric_resolution_m is invalid")
        result = response.get("result")
        allowed = {
            "replace": {"replaced", "duplicate"},
            "pose_only": {"corrected", "duplicate"},
        }
        if result not in allowed[request_mode]:
            raise WorkerError("native runtime returned an invalid apply result")
        for name in ("submaps", "points", "output_size_bytes"):
            _strict_nonnegative_int(response.get(name), f"native response {name}")
        submaps = manifest.get("submaps")
        assert isinstance(submaps, list)
        if response["submaps"] != len(submaps):
            raise WorkerError("native runtime returned an invalid submap count")
        digest = response.get("output_sha256")
        if (
            not isinstance(digest, str)
            or len(digest) != 64
            or any(char not in "0123456789abcdef" for char in digest)
        ):
            raise WorkerError("native response output_sha256 is invalid")

    def _runtime_for(self, peer_root: Path) -> PersistentImporter:
        """Return the peer's native runtime client, creating it on first use.

        The client starts its ``--serve`` process on the first request, with
        the same limits for every peer.
        """

        runtime = self._runtimes.get(peer_root)
        if runtime is None:
            runtime = PersistentImporter(
                self.importer,
                self.timeout_s,
                max_points_per_map=self.max_points_per_map,
                max_resident_points=self.max_resident_points,
                max_maps=self.max_maps,
                max_output_bytes=self.max_output_bytes,
            )
            self._runtimes[peer_root] = runtime
        return runtime

    def _invalidate_runtime(self, peer_root: Path) -> None:
        """Close the peer's native runtime and forget its resident maps.

        Other peers' runtimes are untouched: a native failure or artifact
        mismatch on one peer must not restart the others. The next build of
        this peer starts a fresh runtime and rebuilds from immutable chunks.
        """

        runtime = self._runtimes.pop(peer_root, None)
        if runtime is not None:
            runtime.close()
        self._resident_by_peer.pop(peer_root, None)

    def _persistent_import(
        self,
        *,
        peer_root: Path,
        mode: str,
        map_id: str,
        input_path: Path,
        input_sha: str,
        chunks: Path,
        output_path: Path,
        planner_output_path: Path | None,
        snapshot_id: str,
        manifest: dict[str, object],
        metric_resolution_m: float | None = None,
    ) -> dict[str, object]:
        runtime = self._runtime_for(peer_root)
        request = {
            "mode": mode,
            "map_id": map_id,
            "local_robot_id": peer_root.name,
            "snapshot_path": str(input_path),
            "snapshot_sha256": input_sha,
            "chunks_dir": str(chunks),
            "output_path": "" if self.planner_only else str(output_path),
            "planner_only": self.planner_only,
        }
        if planner_output_path is not None:
            request["planner_output_path"] = str(planner_output_path)
        if metric_resolution_m is not None:
            request["metric_resolution_m"] = metric_resolution_m
        keyframes = len(manifest["submaps"])
        timeout_s = self.timeout_s + NATIVE_TIMEOUT_PER_KEYFRAME_S * keyframes
        started = time.monotonic()
        try:
            response = runtime.apply(request, timeout_s=timeout_s)
        except NativeRequestError as exc:
            if mode != "pose_only" or exc.code != "cache_miss":
                raise WorkerError(str(exc)) from exc
            mode = "replace"
            request["mode"] = mode
            try:
                response = runtime.apply(request, timeout_s=timeout_s)
            except MolaProcessError as retry_exc:
                self._invalidate_runtime(peer_root)
                raise WorkerError(str(retry_exc)) from retry_exc
        except MolaProcessError as exc:
            self._invalidate_runtime(peer_root)
            raise WorkerError(str(exc)) from exc
        elapsed_s = time.monotonic() - started
        if elapsed_s > self.timeout_s:
            print(
                f"swarmdeck-mola-worker: {peer_root}: {map_id} {mode} of {keyframes} "
                f"keyframes took {elapsed_s:.1f} s, over the {self.timeout_s:g} s "
                f"base timeout (allowed {timeout_s:.1f} s)",
                flush=True,
            )
        try:
            self._validate_runtime_response(
                response,
                request_mode=mode,
                map_id=map_id,
                snapshot_id=snapshot_id,
                source_sha=input_sha,
                manifest=manifest,
            )
            if (
                metric_resolution_m is not None
                and response.get("metric_resolution_m", 0.05) < metric_resolution_m
            ):
                raise WorkerError("native metric resolution regressed")
        except WorkerError:
            self._invalidate_runtime(peer_root)
            raise
        self._resident_by_peer.setdefault(peer_root, set()).add(map_id)
        return response

    def _release_inactive_maps(self, peer_root: Path, active: set[str]) -> None:
        known = self._resident_by_peer.get(peer_root, set())
        inactive = known - active
        runtime = self._runtimes.get(peer_root)
        if runtime is not None and inactive:
            try:
                for map_id in sorted(inactive):
                    runtime.release(map_id)
            except MolaProcessError:
                # Publication has already committed. Restarting this peer's
                # runtime safely bounds its native state if targeted
                # reclamation fails.
                self._invalidate_runtime(peer_root)
                return
        remaining = known & active
        if remaining:
            self._resident_by_peer[peer_root] = remaining
        else:
            self._resident_by_peer.pop(peer_root, None)

    def process_peer(self, peer_root: Path) -> ProcessResult:
        """Build and publish one generation from the peer's current snapshot.

        The snapshot bytes are read once at the start; the generation built
        from them is published whatever ``snapshot.json`` contains by the end
        (see the module docstring for why). Publication order is artifacts,
        then ``source.json`` holding those exact bytes, then ``index.json``.

        After a published build the resident native state is the published
        generation, so the next pose-only correction for a component with
        unchanged geometry bases on the generation ``index.json`` describes.
        A build that fails part way keeps the previous ``index.json`` and
        ``source.json`` and invalidates this peer's native runtime wherever
        native state may have advanced past the published generation (process
        failures, response or artifact mismatches, disappearing files); the
        next attempt then rebuilds from immutable chunks.

        This method touches only the peer's own directories, its own runtime
        and its own entries of the per-peer dicts, so ``run_once`` may call it
        for different peers on different threads at the same time.
        """

        peer_root = Path(peer_root)
        source = peer_root / "snapshot.json"
        # Read (up to MAX_SNAPSHOT_BYTES) and parsed before map_epoch_lock,
        # which the bridge's authority heartbeat takes before every send.
        # Reading it first is still safe: a snapshot read before a new epoch
        # was claimed names the retired run_id and is rejected below, and the
        # lifetime is re-checked under the lock again before publication.
        raw, snapshot = _read_snapshot(source)
        dependencies = snapshot_epoch_dependencies(snapshot)
        with map_epoch_lock(peer_root):
            lifetime = read_map_epoch(peer_root)
            chunks = (peer_root / "geometry" / "chunks").resolve()
            if not chunks.is_dir():
                raise WorkerError("geometry/chunks directory is missing")
            assert_map_epoch_dependencies(peer_root, dependencies)
        run_id = None if lifetime is None else lifetime["run_id"]
        if self._peer_runs.get(peer_root) != run_id:
            self._invalidate_runtime(peer_root)
            self._peer_runs[peer_root] = run_id
        if lifetime is not None:
            if snapshot.get("run_id") != run_id:
                raise WorkerError("snapshot belongs to a retired robot map epoch")
            for manifest in snapshot["manifests"]:
                for submap in manifest["submaps"]:
                    for key in submap["keyframes"]:
                        if (
                            key["robot_id"] == lifetime["robot_id"]
                            and key["session_id"] != run_id
                        ):
                            raise WorkerError(
                                "snapshot belongs to a retired robot map epoch"
                            )
        source_sha = hashlib.sha256(raw).hexdigest()
        snapshot_id = str(snapshot["snapshot_id"])
        manifests = snapshot["manifests"]
        assert isinstance(
            manifests, list
        )  # narrowed by _read_snapshot; never a test predicate

        mola_root = self._product_peer(peer_root) / "mola"
        components_root = mola_root / "components"
        mola_root.mkdir(parents=True, exist_ok=True)
        components_root.mkdir(exist_ok=True)
        staging = mola_root / f".staging-{uuid.uuid4().hex}"
        staging.mkdir()
        published = self._published_artifacts(mola_root, components_root)
        staged: list[tuple[Path, Path]] = []
        artifacts: list[dict[str, object]] = []
        try:
            for ordinal, manifest in enumerate(manifests):
                assert isinstance(manifest, dict)
                revision = manifest["graph_revision"]
                assert isinstance(revision, dict)
                component_id = revision["component_id"]
                assert isinstance(component_id, str)
                manifest_sha = _manifest_sha256(manifest)
                geometry_fingerprint = _geometry_fingerprint(manifest)
                prior = published.get(component_id)
                if (
                    prior is not None
                    and not prior.get("planner_rebuild_pending", False)
                    and prior.get("manifest_sha256") == manifest_sha
                    and self._artifact_matches(mola_root, prior)
                    and (
                        not self.planner_maps or self._planner_matches(mola_root, prior)
                    )
                ):
                    artifacts.append(prior)
                    continue
                component_hash = hashlib.sha256(component_id.encode()).hexdigest()[:20]
                filename = (
                    f"{component_hash}-e{revision['epoch']}-r{revision['revision']}-"
                    f"{manifest_sha[:16]}-{uuid.uuid4().hex[:16]}.metricmap"
                )
                component_snapshot = {
                    "schema": SCHEMA,
                    "snapshot_id": snapshot_id,
                    "generated_at_ns": snapshot.get("generated_at_ns", 0),
                    "manifests": [manifest],
                }
                input_path = staging / f"component-{ordinal}.json"
                input_bytes = json.dumps(
                    component_snapshot, sort_keys=True, separators=(",", ":")
                ).encode()
                input_path.write_bytes(input_bytes)
                input_sha = hashlib.sha256(input_bytes).hexdigest()
                if self.planner_only:
                    filename = str(Path(filename).with_suffix(".sdpg"))
                output_path = staging / filename
                planner_path = (
                    output_path.with_suffix(".sdpg") if self.planner_maps else None
                )
                map_id = self._map_id(peer_root, component_id)
                request_mode = (
                    "pose_only"
                    if map_id in self._resident_by_peer.get(peer_root, ())
                    and prior is not None
                    and prior.get("geometry_fingerprint") == geometry_fingerprint
                    else "replace"
                )
                response = self._persistent_import(
                    peer_root=peer_root,
                    mode=request_mode,
                    map_id=map_id,
                    input_path=input_path,
                    input_sha=input_sha,
                    chunks=chunks,
                    output_path=output_path,
                    planner_output_path=planner_path,
                    snapshot_id=snapshot_id,
                    manifest=manifest,
                    metric_resolution_m=(
                        prior.get("metric_resolution_m", 0.05) if prior else None
                    ),
                )
                # `_validate_runtime_response` already checked
                # `output_size_bytes` and `output_sha256` are well-formed;
                # the native runtime computed that hash itself from the
                # exact bytes it wrote, so trust it rather than re-reading
                # and re-hashing what may be a multi-megabyte artifact
                # only to compare against a hash that came from the same
                # process in the first place. `stat` still catches a
                # truncated, missing or oversized write.
                size, digest = (
                    response["output_size_bytes"],
                    response["output_sha256"],
                )
                if not _stat_matches(output_path, size, self.max_output_bytes):
                    self._invalidate_runtime(peer_root)
                    raise WorkerError("native artifact does not match its response")
                final_path = components_root / filename
                staged.append((output_path, final_path))
                artifacts.append(
                    {
                        "component_id": component_id,
                        "epoch": revision["epoch"],
                        "revision": revision["revision"],
                        "geometry_revision": manifest["geometry_revision"],
                        "manifest_sha256": manifest_sha,
                        "geometry_fingerprint": geometry_fingerprint,
                        "planner_rebuild_pending": response.get(
                            "planner_rebuild_pending"
                        )
                        is True,
                        "metric_resolution_m": response.get(
                            "metric_resolution_m", 0.05
                        ),
                        "path": f"components/{filename}",
                        "size_bytes": size,
                        "sha256": digest,
                    }
                )
                if planner_path is not None:
                    # `_validate_runtime_response` does not cover the planner
                    # fields (only sent when planner_maps is on), so their
                    # shape is checked here before trusting them the same way.
                    planner_size = response.get("planner_output_size_bytes")
                    planner_sha = response.get("planner_output_sha256")
                    if (
                        not isinstance(planner_sha, str)
                        or len(planner_sha) != 64
                        or any(c not in "0123456789abcdef" for c in planner_sha)
                        or not _stat_matches(
                            planner_path, planner_size, self.max_output_bytes
                        )
                    ):
                        self._invalidate_runtime(peer_root)
                        raise WorkerError(
                            "native planner artifact does not match its response"
                        )
                    if (
                        self.planner_only
                        and prior is not None
                        and prior.get("manifest_sha256") == manifest_sha
                        and prior.get("planner", {}).get("sha256") == planner_sha
                        and self._artifact_matches(mola_root, prior)
                        and self._planner_matches(mola_root, prior)
                    ):
                        # Polling a pending rebuild must not mint generations
                        # for identical bytes (MGG hashes/decodes every new index).
                        staged.pop()
                        artifacts[-1] = {
                            **prior,
                            "planner_rebuild_pending": response.get(
                                "planner_rebuild_pending"
                            )
                            is True,
                        }
                        continue
                    planner_final = components_root / planner_path.name
                    if not self.planner_only:
                        staged.append((planner_path, planner_final))
                    artifacts[-1]["planner"] = {
                        "path": f"components/{planner_path.name}",
                        "size_bytes": planner_size,
                        "sha256": planner_sha,
                        "source_sha256": input_sha,
                        "source_snapshot_id": snapshot_id,
                    }

            if published and artifacts == list(published.values()):
                prior_index = json.loads(
                    _bounded_file_bytes(
                        mola_root / "index.json", MAX_SNAPSHOT_BYTES, "MOLA index"
                    )
                )
                if prior_index.get("source_sha256") == source_sha:
                    with map_epoch_lock(peer_root):
                        if read_map_epoch(peer_root) != lifetime:
                            raise WorkerError(
                                "robot map epoch advanced during native build"
                            )
                        assert_map_epoch_dependencies(peer_root, dependencies)
                    return ProcessResult(
                        False,
                        snapshot_id,
                        len(manifests),
                        source_sha,
                        any(a.get("planner_rebuild_pending", False) for a in artifacts),
                    )

            # source.json and index.json are written and fsynced into the
            # staging directory first; under map_epoch_lock only renames and
            # one directory fsync remain.
            _write_fsynced(staging / "source.json", raw)
            index = {
                "version": 1,
                "source_snapshot_id": snapshot_id,
                "source_sha256": source_sha,
                "generated_at_ns": time.time_ns(),
                "artifacts": artifacts,
            }
            _write_fsynced(staging / "index.json", _json_bytes(index))
            refused = None
            with map_epoch_lock(peer_root):
                if read_map_epoch(peer_root) != lifetime:
                    refused = "robot map epoch advanced during native build"
                else:
                    try:
                        assert_map_epoch_dependencies(peer_root, dependencies)
                    except (OSError, ValueError):
                        refused = "peer map epoch advanced during native build"
                if refused is None:
                    for staged_path, final_path in staged:
                        os.replace(staged_path, final_path)
                    # A newer graph revision may supersede this build, but a
                    # new robot lifetime may never receive an old build's
                    # geometry.
                    os.replace(staging / "source.json", mola_root / "source.json")
                    # source.json is durable before index.json names it.
                    _fsync_directory(mola_root)
                    os.replace(staging / "index.json", mola_root / "index.json")
            if refused is not None:
                # Decided under the lock, torn down after it: runtime.close()
                # may wait on the native process, and the bridge's heartbeat
                # needs map_epoch_lock.
                self._invalidate_runtime(peer_root)
                raise WorkerError(refused)
            _fsync_directory(mola_root)
            self._prune(
                components_root,
                {mola_root / str(item["path"]) for item in artifacts},
            )
            active_map_ids = {
                self._map_id(peer_root, str(manifest["graph_revision"]["component_id"]))
                for manifest in manifests
            }
            self._release_inactive_maps(peer_root, active_map_ids)
            return ProcessResult(
                True,
                snapshot_id,
                len(manifests),
                source_sha,
                any(a.get("planner_rebuild_pending", False) for a in artifacts),
            )
        except FileNotFoundError as exc:
            self._invalidate_runtime(peer_root)
            raise WorkerError("snapshot or native artifact disappeared") from exc
        except OSError:
            self._invalidate_runtime(peer_root)
            raise
        finally:
            shutil.rmtree(staging, ignore_errors=True)

    def _prune(self, directory: Path, current: set[Path]) -> None:
        suffix = "*.sdpg" if self.planner_only else "*.metricmap"
        previous = sorted(
            (path for path in directory.glob(suffix) if path not in current),
            key=lambda path: path.stat().st_mtime_ns,
            reverse=True,
        )
        keep_previous = max(0, self.keep_generations - 1) * max(1, len(current))
        for path in previous[keep_previous:]:
            path.unlink(missing_ok=True)
            path.with_suffix(".sdpg").unlink(missing_ok=True)
        if self.planner_only:
            return
        for path in directory.glob("*.sdpg"):
            if not path.with_suffix(".metricmap").exists():
                path.unlink(missing_ok=True)

    def _attempt(self, peer: Path) -> ProcessResult | str:
        """Build one peer on the calling thread; a handled failure is its message."""

        try:
            return self.process_peer(peer)
        except (WorkerError, OSError, KeyError, TypeError, ValueError) as exc:
            return f"{type(exc).__name__}: {exc}"

    def _timed_attempt(self, peer: Path) -> tuple[float, ProcessResult | str]:
        """``_attempt`` with the monotonic time it actually started: with
        queued or serial builds, later peers start well after the poll."""
        started = time.monotonic()
        return started, self._attempt(peer)

    @staticmethod
    def _write_worker_status(
        peer: Path, source_sha: str, error: str, *, depth_contract=0, run_id=None
    ) -> None:
        """Record the last attempt's outcome in ``<peer>/mola/worker.json``.

        The bridge reports ``error`` as ``product_error`` in the peer's
        ``status.json``, so a component that outgrows the point budget (its
        product frozen at the last revision that fit) is visible to the
        operator rather than only in this process's log. A peer whose
        directory is gone is not worth a failure of its own.
        """

        mola_root = peer / "mola"
        status = {
            "version": WORKER_STATUS_VERSION,
            "updated_at_ns": time.time_ns(),
            "source_sha256": source_sha,
            "error": error[:WORKER_STATUS_MAX_ERROR_CHARS],
        }
        if depth_contract == 1 and run_id is not None and not error:
            status.update(depth_observation_contract=1, run_id=run_id)
        try:
            mola_root.mkdir(parents=True, exist_ok=True)
            _atomic_json(mola_root / "worker.json", status)
        except OSError:
            pass

    def _log_outcome(self, peer: Path, error: str | None) -> None:
        """Log a peer's failure when it appears or changes, and its recovery."""

        previous = self._logged_errors.get(peer)
        if error is None:
            if previous is not None:
                self._logged_errors.pop(peer, None)
                print(f"swarmdeck-mola-worker: {peer}: published again", flush=True)
            return
        if error != previous:
            self._logged_errors[peer] = error
            print(f"swarmdeck-mola-worker: {peer}: {error}", flush=True)

    def run_once(self) -> dict[Path, str]:
        """Process changed peers once; errors are retained for status/logging.

        Which peers need a build is decided here, on the calling thread. The
        builds then run concurrently, up to ``parallel_peers`` at a time, each
        confined to its own peer's directories and native runtime; their
        outcomes update ``_completed``, ``_retry_after``, ``mola/worker.json``
        and the returned errors back on the calling thread. With
        ``parallel_peers == 1`` (or a single due peer) the builds run in peer
        order on the calling thread. Every failure is returned; it is logged
        only when it differs from what was last logged for that peer.
        """

        errors: dict[Path, str] = {}
        now = time.monotonic()
        peers = self.discover()
        known = (
            self._runtimes.keys()
            | self._resident_by_peer.keys()
            | self._completed.keys()
            | self._retry_after.keys()
            | self._logged_errors.keys()
            | self._published_build_started.keys()
        )
        for missing_peer in known - set(peers):
            self._invalidate_runtime(missing_peer)
            self._completed.pop(missing_peer, None)
            self._retry_after.pop(missing_peer, None)
            self._logged_errors.pop(missing_peer, None)
            self._peer_runs.pop(missing_peer, None)
            self._snapshot_identity.pop(missing_peer, None)
            self._published_build_started.pop(missing_peer, None)
            self._honoured_request.pop(missing_peer, None)
        due: list[tuple[Path, str, tuple[int, int, int, int] | None]] = []
        requests: dict[Path, tuple[int, int, int, int] | None] = {}
        for peer in peers:
            if self.min_build_interval_s > 0:
                request = self._archive_request_identity(peer)
                if self._build_throttled(peer, now, request):
                    continue
                requests[peer] = request
            source = peer / "snapshot.json"
            identity = _file_identity(source)
            if (
                identity is not None
                and identity == self._snapshot_identity.get(peer)
                and peer in self._completed
            ):
                # snapshot.json's size, inode and mtime have not changed
                # since the last completed build read it: a parked peer's
                # common case. `os.replace` (the only way this file is
                # written) always changes its identity, so this is exact,
                # not a heuristic, and skips reading and hashing the whole
                # file for nothing.
                self._honour_request(peer, requests)
                continue
            try:
                raw = _bounded_file_bytes(source, MAX_SNAPSHOT_BYTES, "snapshot")
                source_sha = hashlib.sha256(raw).hexdigest()
            except (OSError, WorkerError) as exc:
                errors[peer] = str(exc)
                self._write_worker_status(self._product_peer(peer), "", errors[peer])
                self._log_outcome(peer, errors[peer])
                continue
            if self._completed.get(peer) == source_sha:
                # Confirmed by actually reading it, not merely by `stat`: safe
                # to trust `stat` alone the next time this exact identity
                # recurs.
                if identity is not None:
                    self._snapshot_identity[peer] = identity
                self._honour_request(peer, requests)
                continue
            if now < self._retry_after.get(peer, 0):
                continue
            due.append((peer, source_sha, identity))

        def record(
            peer: Path,
            source_sha: str,
            identity: tuple[int, int, int, int] | None,
            timed: tuple[float, ProcessResult | str],
        ) -> None:
            started, outcome = timed
            if isinstance(outcome, ProcessResult):
                # Record the bytes the product was built from, which process_peer
                # read itself. If snapshot.json moved on meanwhile, the next poll
                # sees a digest that differs from this one and builds it.
                if outcome.planner_rebuild_pending:
                    self._completed.pop(peer, None)
                else:
                    self._completed[peer] = outcome.source_sha256
                self._retry_after.pop(peer, None)
                if self.min_build_interval_s > 0:
                    # This peer's own build start, so the interval is never
                    # shortened by time it spent queued behind other peers.
                    self._published_build_started[peer] = started
                    self._honoured_request[peer] = requests.get(peer)
                self._write_worker_status(
                    self._product_peer(peer),
                    outcome.source_sha256,
                    "",
                    depth_contract=getattr(
                        self._runtimes.get(peer), "depth_observation_contract", 0
                    ),
                    run_id=self._peer_runs.get(peer),
                )
                self._log_outcome(peer, None)
                if (
                    identity is not None
                    and outcome.source_sha256 == source_sha
                    and not outcome.planner_rebuild_pending
                ):
                    # This poll's `stat` and content agreed with what was
                    # just published: the next poll may trust that identity
                    # alone. A snapshot that moved on between this read and
                    # process_peer's own leaves no identity cached, so the
                    # next poll reads and hashes for real.
                    self._snapshot_identity[peer] = identity
                else:
                    self._snapshot_identity.pop(peer, None)
            else:
                errors[peer] = outcome
                self._retry_after[peer] = now + self.retry_s
                self._write_worker_status(self._product_peer(peer), source_sha, outcome)
                self._log_outcome(peer, outcome)
                self._snapshot_identity.pop(peer, None)

        if self.parallel_peers == 1 or len(due) < 2:
            for peer, source_sha, identity in due:
                record(peer, source_sha, identity, self._timed_attempt(peer))
            return errors
        with concurrent.futures.ThreadPoolExecutor(
            max_workers=min(self.parallel_peers, len(due)),
            thread_name_prefix="swarmdeck-mola-build",
        ) as pool:
            futures = [
                (peer, source_sha, identity, pool.submit(self._timed_attempt, peer))
                for peer, source_sha, identity in due
            ]
            for peer, source_sha, identity, future in futures:
                record(peer, source_sha, identity, future.result())
        return errors

    def _archive_request_identity(self, peer: Path) -> tuple[int, int, int, int] | None:
        return _file_identity(self._product_peer(peer) / "mola" / ARCHIVE_REQUEST_NAME)

    def _honour_request(
        self, peer: Path, requests: dict[Path, tuple[int, int, int, int] | None]
    ) -> None:
        # The product already matches the snapshot: a pending request is met.
        if peer in requests:
            self._honoured_request[peer] = requests[peer]

    def _build_throttled(
        self,
        peer: Path,
        now: float,
        request: tuple[int, int, int, int] | None,
    ) -> bool:
        """True while ``peer``'s last published build is under the interval.

        A request file that appeared or changed since that build lifts the
        throttle for one build.
        """

        started = self._published_build_started.get(peer)
        if started is None or now >= started + self.min_build_interval_s:
            return False
        return request is None or request == self._honoured_request.get(peer)

    def run_forever(self, health_check=None) -> None:
        try:
            while True:
                if health_check is not None:
                    health_check()
                self.run_once()
                time.sleep(self.poll_s)
        finally:
            self.close()

    def close(self) -> None:
        """Close every peer's native runtime."""

        for peer_root in tuple(self._runtimes):
            self._invalidate_runtime(peer_root)
        self._resident_by_peer.clear()


def _terminate_worker(_signal, _frame):
    # Let run_forever's finally close its native child processes.
    raise SystemExit(0)


def _run_archival_worker(options, archive_interval_s=DEFAULT_ARCHIVE_INTERVAL_S):
    signal.signal(signal.SIGTERM, _terminate_worker)
    os.nice(10)  # Fast planner subprocesses stay at the normal CPU priority.
    MolaWorker(
        **{
            **options,
            "planner_maps": False,
            "min_build_interval_s": archive_interval_s,
        }
    ).run_forever()


def run_product_workers(options):
    """Independent fast/archival processes, supervised as one service lifetime.

    ``options["archive_interval_s"]`` throttles only the archival process. With
    planner maps disabled the single product is the bridge's authority, so it
    is never throttled.
    """
    options = dict(options)
    archive_interval_s = options.pop("archive_interval_s", DEFAULT_ARCHIVE_INTERVAL_S)
    if not options["planner_maps"]:
        MolaWorker(**options).run_forever()
        return
    archive = multiprocessing.get_context("spawn").Process(
        target=_run_archival_worker,
        args=(options, archive_interval_s),
        name="mola-archival",
    )
    archive.start()

    def check_archive():
        if archive.exitcode is not None:
            raise WorkerError(f"archival worker exited ({archive.exitcode})")

    try:
        MolaWorker(**options, planner_only=True).run_forever(health_check=check_archive)
    finally:
        archive.terminate()
        archive.join(timeout=5)
        if archive.is_alive():
            archive.kill()
            archive.join(timeout=5)


def _positive_int(value: str) -> int:
    try:
        parsed = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{value!r} is not an integer") from exc
    if parsed < 1:
        raise argparse.ArgumentTypeError("must be at least 1")
    return parsed


def _nonnegative_float(value: str) -> float:
    try:
        parsed = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{value!r} is not a number") from exc
    if not parsed >= 0 or parsed == float("inf"):
        raise argparse.ArgumentTypeError("must be a finite number of at least 0")
    return parsed


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--maps-root",
        type=Path,
        default=Path(os.getenv("SWARMDECK_MAPS_ROOT", "/maps")),
    )
    parser.add_argument(
        "--importer",
        type=Path,
        default=Path(
            os.getenv(
                "SWARMDECK_MOLA_IMPORTER",
                "/mapping_ws/install/swarmdeck_mapping/bin/swarmdeck-mola-import",
            )
        ),
    )
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--poll", type=float, default=0.2)
    parser.add_argument("--retry", type=float, default=5.0)
    parser.add_argument(
        "--archive-interval",
        type=_nonnegative_float,
        default=os.getenv(
            "SWARMDECK_MOLA_ARCHIVE_INTERVAL_S", str(DEFAULT_ARCHIVE_INTERVAL_S)
        ),
        help=(
            "with planner maps, start each robot's archival metric build at "
            "most this often in seconds; touching <peer>/mola/archive.request "
            "asks for one now (defaults to SWARMDECK_MOLA_ARCHIVE_INTERVAL_S or "
            f"{DEFAULT_ARCHIVE_INTERVAL_S:g}; 0 builds on every change)"
        ),
    )
    parser.add_argument("--keep-generations", type=int, default=2)
    parser.add_argument(
        "--planner-maps",
        action="store_true",
        default=os.getenv("SWARMDECK_MOLA_PLANNER_MAPS", "true").lower() == "true",
        help="publish native planner grids alongside MOLA metric maps",
    )
    parser.add_argument(
        "--max-output-bytes",
        type=int,
        default=int(
            os.getenv("SWARMDECK_MOLA_MAX_OUTPUT_BYTES", DEFAULT_MAX_OUTPUT_BYTES)
        ),
    )
    parser.add_argument(
        "--max-points-per-map",
        type=int,
        default=int(
            os.getenv("SWARMDECK_MOLA_MAX_POINTS_PER_MAP", DEFAULT_MAX_POINTS_PER_MAP)
        ),
    )
    parser.add_argument(
        "--max-resident-points",
        type=int,
        default=int(
            os.getenv(
                "SWARMDECK_MOLA_MAX_RESIDENT_POINTS",
                DEFAULT_MAX_RESIDENT_POINTS,
            )
        ),
    )
    parser.add_argument(
        "--max-maps",
        type=int,
        default=int(os.getenv("SWARMDECK_MOLA_MAX_MAPS", DEFAULT_MAX_MAPS)),
    )
    # Deprecated: the native runtime is always persistent. `--mode persistent`
    # is still accepted so compose files written for older images keep working.
    parser.add_argument("--mode", choices=("persistent",), help=argparse.SUPPRESS)
    parser.add_argument(
        "--parallel-peers",
        type=_positive_int,
        # A string default goes through the type conversion, so an invalid
        # environment value is rejected like an invalid flag.
        default=os.getenv("SWARMDECK_MOLA_PARALLEL_PEERS", str(DEFAULT_PARALLEL_PEERS)),
        help=(
            "build up to this many peers' products at the same time, one native "
            "runtime per peer (defaults to SWARMDECK_MOLA_PARALLEL_PEERS or "
            f"{DEFAULT_PARALLEL_PEERS}; minimum 1)"
        ),
    )
    parser.add_argument(
        "--mission-id",
        default=os.getenv("SWARMDECK_MISSION_ID"),
        help="canonical mission UUID to process (defaults to SWARMDECK_MISSION_ID)",
    )
    args = parser.parse_args()
    if args.mode is not None:
        print(
            "swarmdeck-mola-worker: --mode is deprecated; the runtime is always "
            "persistent",
            file=sys.stderr,
            flush=True,
        )
    if args.mission_id is None:
        parser.error("--mission-id or SWARMDECK_MISSION_ID is required")
    signal.signal(signal.SIGTERM, _terminate_worker)
    run_product_workers(
        dict(
            maps_root=args.maps_root,
            importer=args.importer,
            timeout_s=args.timeout,
            poll_s=args.poll,
            retry_s=args.retry,
            keep_generations=args.keep_generations,
            max_output_bytes=args.max_output_bytes,
            max_points_per_map=args.max_points_per_map,
            max_resident_points=args.max_resident_points,
            max_maps=args.max_maps,
            planner_maps=args.planner_maps,
            mission_id=args.mission_id,
            parallel_peers=args.parallel_peers,
            archive_interval_s=args.archive_interval,
        )
    )


if __name__ == "__main__":
    main()
