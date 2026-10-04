"""Attributed map measurements from existing peer-map archives and snapshots.

Never treat fused planner products as independent observations. Chunk ownership
comes from source.json's submap_id.robot_id; ground endpoints must also belong
to a floor column certified by the SDPG surface/free-space product. All placement
uses the recorder's surveyed world calibration and snapshot mapping authority.
Tar contents are streamed to anonymous numbered temporary files, never extracted
under member-controlled paths. Missing evidence is unknown; corrupt evidence fails.
"""

from __future__ import annotations

from collections import Counter
from contextlib import contextmanager
import gzip
import hashlib
import json
import posixpath
from pathlib import Path, PurePosixPath
import shutil
import tarfile
import tempfile

from tools import sim_trial_metrics as grids


def metric(
    value, unit, *, source="measured", reason=None, sample_count=0, complete=None
):
    return dict(
        value=value,
        unit=unit,
        source=source,
        complete=value is not None if complete is None else complete,
        reason=reason if reason else (None if value is not None else "no_evidence"),
        sample_count=sample_count,
    )


def safe_name(name):
    path = PurePosixPath(name)
    if path.is_absolute() or ".." in path.parts or "\\" in name:
        raise ValueError(f"unsafe archive path: {name}")
    return str(path)


def read_json(path):
    return json.loads(path.read_text())


def check_hash(path, digest):
    actual = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            actual.update(chunk)
    if actual.hexdigest() != digest:
        raise ValueError(f"hash mismatch: {path.name}")


def checked_bytes(path, digest):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError(f"hash mismatch: {path.name}")
    return raw


class ArchiveFiles(dict):
    """Resolve only validated same-peer tar symlinks, in memory."""

    def __init__(self):
        super().__init__()
        self.links = {}

    def resolve(self, name):
        visited = set()
        while True:
            link = next(
                (
                    p
                    for p in sorted(self.links, key=len, reverse=True)
                    if name == p or name.startswith(p + "/")
                ),
                None,
            )
            if link is None:
                return name
            if link in visited:
                raise ValueError(f"cyclic archive link: {link}")
            visited.add(link)
            name = self.links[link] + name[len(link) :]

    def __getitem__(self, name):
        return super().__getitem__(self.resolve(name))


@contextmanager
def archive_files(run):
    """A member-name → private-spool-file index; constant RAM per tar member."""
    with tempfile.TemporaryDirectory(prefix="exploration-score-") as temporary:
        files = ArchiveFiles()
        members = set()
        try:
            for archive in sorted(run.glob("peer_maps-*.tgz")):
                with gzip.open(archive, "rb") as compressed:
                    with tarfile.open(fileobj=compressed, mode="r|") as tar:
                        for member in tar:
                            name = safe_name(member.name)
                            if name in members:
                                raise ValueError(f"duplicate archive member: {name}")
                            members.add(name)
                            if member.isdir():
                                continue
                            if member.issym():
                                parts = PurePosixPath(name).parts
                                target = member.linkname
                                if (
                                    len(parts) < 3
                                    or PurePosixPath(target).is_absolute()
                                    or "\\" in target
                                ):
                                    raise ValueError(f"unsafe archive link: {name}")
                                target = posixpath.normpath(
                                    posixpath.join(posixpath.dirname(name), target)
                                )
                                if PurePosixPath(target).parts[:2] != parts[:2]:
                                    raise ValueError(f"cross-peer archive link: {name}")
                                files.links[name] = target
                                continue
                            if not member.isfile() or member.islnk():
                                raise ValueError(f"non-regular archive member: {name}")
                            path = Path(temporary) / str(len(files))
                            with (
                                tar.extractfile(member) as source,
                                path.open("wb") as sink,
                            ):
                                shutil.copyfileobj(source, sink, 1 << 20)
                            files[name] = path
                    # Force gzip trailer/CRC validation even after tar's end marker.
                    while compressed.read(1 << 20):
                        pass
            for link, target in files.links.items():
                if target not in members or files.resolve(link) not in members:
                    raise ValueError(f"dangling archive link: {link}")
            # Authenticate every product, including products not used for metrics.
            for name, path in files.items():
                if not name.endswith("/mola/index.json"):
                    continue
                root = str(PurePosixPath(name).parent)
                index = read_json(path)
                source = json.loads(
                    checked_bytes(files[f"{root}/source.json"], index["source_sha256"])
                )
                if source["snapshot_id"] != index["source_snapshot_id"]:
                    raise ValueError("source snapshot identity mismatch")
                for artifact in index["artifacts"]:
                    for reference in (artifact, artifact.get("planner", {})):
                        if "path" in reference:
                            target = files[f"{root}/{safe_name(reference['path'])}"]
                            if "sha256" in reference:
                                check_hash(target, reference["sha256"])
            yield files
        except (tarfile.TarError, OSError, EOFError, KeyError, TypeError) as exc:
            raise ValueError(f"incomplete map archive: {exc}") from exc


def _placed_points(points, transform):
    import numpy as np

    T = np.asarray(transform, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError("invalid map transform")
    return points @ T[:3, :3].T + T[:3, 3]


def _cells(points, size, dimensions=2):
    import numpy as np

    return set(map(tuple, np.floor(points[:, :dimensions] / size).astype(int).tolist()))


def _own_points(source, robot, peer, files, component):
    import numpy as np
    from autonomy.mapping import decode_chunk_points

    points = []
    manifests = [
        m
        for m in source.get("manifests", [])
        if m["graph_revision"]["component_id"] == component
    ]
    if not manifests:
        return None
    for manifest in manifests:
        if "submaps" not in manifest:
            return None
        for submap in manifest["submaps"]:
            if submap["submap_id"]["robot_id"] != robot:
                continue
            for chunk in submap["chunks"]:
                digest = safe_name(chunk["sha256"])
                raw = checked_bytes(files[f"{peer}/geometry/chunks/{digest}"], digest)
                cloud = decode_chunk_points(raw, chunk["encoding"])
                if (
                    len(raw) != chunk["size_bytes"]
                    or len(cloud) != chunk["point_count"]
                    or not np.isfinite(cloud).all()
                ):
                    raise ValueError("invalid attributed geometry chunk")
                points.append(_placed_points(cloud, submap["T_component_submap"]))
    return np.concatenate(points) if points else np.empty((0, 3))


def _floor_height_mask(points, floor, resolution):
    """Match XY columns and heights in arrays, without a per-endpoint loop."""
    import numpy as np

    if not len(floor):
        return np.zeros(len(points), dtype=bool)
    key_type = np.dtype([("x", np.int64), ("y", np.int64)])

    def keys(cloud):
        xy = np.ascontiguousarray(np.floor(cloud[:, :2] / resolution), dtype=np.int64)
        return xy.view(key_type).reshape(-1)

    floor_keys, point_keys = keys(floor), keys(points)
    order = np.argsort(floor_keys, kind="stable")
    sorted_keys = floor_keys[order]
    positions = np.searchsorted(sorted_keys, point_keys, side="right") - 1
    indices = positions.clip(0)
    return (
        (positions >= 0)
        & (sorted_keys[indices] == point_keys)
        & (np.abs(points[:, 2] - floor[order[indices], 2]) <= resolution)
    )


def _snapshot_cells(directory, start, robot, peer, files, planner):
    from tools.sim_trial import world_from_component
    import numpy as np

    fleet = read_json(directory / "fleet.json")
    state = next((r for r in fleet.get("robots", []) if r["robot_id"] == robot), {})
    live = state.get("live_mapping") or {}
    if not live.get("component_id") or live.get("T_component_navigation") is None:
        return None
    calibration = start.get("world_from_navigation", {}).get(robot)
    if calibration is None:
        return None
    root = directory / robot
    if not (root / "source.json.gz").exists() or not (root / "index.json").exists():
        return None
    index = read_json(root / "index.json")
    with gzip.open(root / "source.json.gz", "rb") as stream:
        raw = stream.read()
    if hashlib.sha256(raw).hexdigest() != index["source_sha256"]:
        raise ValueError("snapshot source hash mismatch")
    source = json.loads(raw)
    if source["snapshot_id"] != index["source_snapshot_id"]:
        raise ValueError("snapshot identity mismatch")
    component = live["component_id"]
    points = _own_points(source, robot, peer, files, component)
    if points is None:
        return None
    transform = grids.se2_matrix(
        *world_from_component(calibration, live["T_component_navigation"])
    )
    aerial = robot in start.get("drones", [])
    if not aerial and len(points):
        # Use the matching generation's archived grid, not a grid from another
        # revision. Empty baseline sources need no grid to prove empty coverage.
        artifact = next(
            (a for a in index["artifacts"] if a["component_id"] == component), None
        )
        if artifact is None or "planner" not in artifact:
            return None
        wanted = artifact["planner"]["sha256"]
        archived_grid = planner.get(wanted)
        raw_grid = checked_bytes(archived_grid, wanted) if archived_grid else None
        digest = hashlib.sha256(component.encode()).hexdigest()[:16]
        saved = root / f"{digest}.sdpg.gz"
        if raw_grid is None and saved.exists():
            with gzip.open(saved, "rb") as stream:
                raw_grid = stream.read()
        if raw_grid is not None:
            if hashlib.sha256(raw_grid).hexdigest() != wanted:
                raise ValueError("snapshot planner hash mismatch")
            metadata, _, free, surfaces = grids.parse_sdpg(raw_grid)
            resolution = float(metadata["resolution_m"])
            floor = grids.floor_points(surfaces, free, resolution)
        else:
            # Ordinary recorder snapshots retain the index-coherent floor
            # points, but only --keep-grids snapshots retain the SDPG itself.
            # Their XY columns use the recorder's 20 cm measurement resolution.
            saved_floor = root / f"{digest}.npy"
            if not saved_floor.exists():
                return None
            floor = np.load(saved_floor, allow_pickle=False)
            if floor.ndim != 2 or floor.shape[1] != 3 or not np.isfinite(floor).all():
                raise ValueError("invalid snapshot floor points")
            resolution = grids.RESOLUTION_M
        # Height matching prevents a wall return in a floor XY column from
        # falsely attributing that floor to the wall's observer.
        points = points[_floor_height_mask(points, floor, resolution)]
    world = _placed_points(points, transform)
    return {
        "fine": _cells(world, 0.2),
        "coarse": _cells(world, 4),
        "voxels": _cells(world, 0.2, 3),
    }


def map_metrics(run: Path) -> dict:
    """Per-robot attributed area gain/min and separate ground/aerial overlap.

    Baseline and final coherent recorder snapshots are required for gain. No
    source provenance, absent calibration or absent floor reference yields null.
    Aerial footprint/volume describe observed endpoint cells, not ground area.
    """
    run = Path(run)
    result = {"robots": {}, "ground": {}, "aerial": {}}
    with archive_files(run) as files:
        if not (run / "start.json").exists():
            return result
        start = read_json(run / "start.json")
        snapshots = sorted((run / "snapshots").glob("[0-9]*"))
        planner, peers = {}, {}
        for name, path in files.items():
            if name.endswith("/planning/mola/index.json"):
                peer = name.removesuffix("/planning/mola/index.json")
                peers[PurePosixPath(peer).name] = peer
                for artifact in read_json(path)["artifacts"]:
                    if "planner" in artifact:
                        ref = artifact["planner"]
                        planner[ref["sha256"]] = files[
                            f"{peer}/planning/mola/{safe_name(ref['path'])}"
                        ]
        groups = {"ground": [], "aerial": []}
        for robot in start.get("robots", []):
            group = "aerial" if robot in start.get("drones", []) else "ground"
            samples = []
            for directory in snapshots:
                if robot not in peers:
                    break
                if (
                    not (directory / "clock.json").exists()
                    or not (directory / "fleet.json").exists()
                ):
                    samples.append((None, None))
                    continue
                cells = _snapshot_cells(
                    directory, start, robot, peers[robot], files, planner
                )
                samples.append((read_json(directory / "clock.json")["sim_s"], cells))
            valid = (
                len(samples) >= 2
                and samples[0][1] is not None
                and samples[-1][1] is not None
                and samples[-1][0] > samples[0][0]
            )
            last = samples[-1][1] if samples else None
            groups[group].append(last["coarse"] if last is not None else None)
            reason = "missing_own_map_provenance_or_placement"
            area = None
            if valid:
                t0, first = samples[0]
                t1, last = samples[-1]
                area = round(
                    len(last["fine"] - first["fine"]) * 0.04 * 60 / (t1 - t0), 10
                )
            result["robots"][robot] = {
                "area_m2_per_min": metric(
                    area if group == "ground" else None,
                    "m2/min",
                    reason=(
                        None
                        if valid and group == "ground"
                        else ("aerial_not_ground" if group == "aerial" else reason)
                    ),
                    sample_count=len(samples),
                ),
                "aerial_footprint_m2": metric(
                    (
                        round(len(samples[-1][1]["fine"]) * 0.04, 10)
                        if last is not None and group == "aerial"
                        else None
                    ),
                    "m2",
                    reason=(
                        None
                        if last is not None and group == "aerial"
                        else ("ground_not_aerial" if group == "ground" else reason)
                    ),
                    sample_count=len(last["fine"]) if last is not None else 0,
                ),
                "aerial_volume_m3": metric(
                    (
                        round(len(samples[-1][1]["voxels"]) * 0.008, 10)
                        if last is not None and group == "aerial"
                        else None
                    ),
                    "m3",
                    reason=(
                        None
                        if last is not None and group == "aerial"
                        else ("ground_not_aerial" if group == "ground" else reason)
                    ),
                    sample_count=len(last["voxels"]) if last is not None else 0,
                ),
            }
        for group, sets in groups.items():
            counts = Counter(
                cell for cells in sets if cells is not None for cell in cells
            )
            known = bool(sets) and all(s is not None for s in sets) and bool(counts)
            result[group]["cell_overlap"] = metric(
                sum(n >= 2 for n in counts.values()) / len(counts) if known else None,
                "fraction",
                reason=None if known else "missing_independent_maps_or_empty_union",
                sample_count=len(counts),
            )
    return result
