#!/usr/bin/env python3
"""CPU-based live Gaussian Splat (SWGS v1) publisher for SwarmDeck.

Polls the SwarmDeck server's active replica component, fetches immutable
colored point-cloud submap chunks over HTTP, voxel-downsamples and fits local
oriented Gaussian surfels (tangent/normal covariance + quaternion + linear RGB),
and atomically publishes ``global.swgs`` + ``global.swgs.manifest.json``
conforming to ``reconstruction_routes.py`` schema v2.

Designed to run without a GPU (e.g. inside ``swarmdeck-server-1`` where numpy
is installed and ``/app/sessions/reconstruction`` is mounted).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import logging
import os
import re
import struct
import sys
import time
import urllib.parse
import urllib.request
from collections import OrderedDict
from pathlib import Path
from uuid import uuid4

import numpy as np

log = logging.getLogger("live_splats")

_SHA256_RE = re.compile(r"^[a-f0-9]{64}$")
_XYZ_MAGIC = b"SDXYZ1\x00\x00"
_XYZRGBA_MAGIC = b"SDRGB1\x00\x00"
_SWGS_MAGIC = b"SWGS"
_SWGS_VERSION = 1


def _http_get(url: str, timeout: float = 15.0) -> bytes:
    req = urllib.request.Request(url)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.read()


def _http_get_json(url: str, timeout: float = 10.0) -> dict:
    return json.loads(_http_get(url, timeout=timeout).decode("utf-8"))


def _decode_chunk(raw: bytes) -> tuple[np.ndarray, np.ndarray]:
    """Decode SDXYZ1 or SDRGB1 chunk into (N, 3) float32 xyz and (N, 3) float32 sRGB [0,1].

    Matches ``autonomy.mapping.decode_xyz_f32`` / ``decode_xyzrgba_f32_u8``:
    8-byte magic + uint64 count, followed by planar float32 XYZ (12*N bytes)
    and, for SDRGB1, uint8 RGBA (4*N bytes).
    """
    if len(raw) < 16:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.float32)
    magic = raw[:8]
    count = struct.unpack("<Q", raw[8:16])[0]
    if count == 0:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.float32)
    if magic == _XYZRGBA_MAGIC:
        if len(raw) != 16 + count * 16:
            raise ValueError(
                f"XYZRGBA chunk length mismatch: {len(raw)} != {16 + count * 16}"
            )
        xyz_end = 16 + count * 12
        xyz = (
            np.frombuffer(raw, dtype="<f4", count=count * 3, offset=16)
            .reshape((-1, 3))
            .copy()
        )
        rgba = (
            np.frombuffer(raw, dtype=np.uint8, count=count * 4, offset=xyz_end)
            .reshape((-1, 4))
            .copy()
        )
        rgb = rgba[:, :3].astype(np.float32) / 255.0
        uncolored = rgba[:, 3] == 0
        if np.any(uncolored):
            z = xyz[uncolored, 2]
            t = np.clip((z + 0.5) / 3.0, 0.0, 1.0)
            rgb[uncolored, 0] = 0.45 + 0.35 * t
            rgb[uncolored, 1] = 0.52 + 0.28 * t
            rgb[uncolored, 2] = 0.60 + 0.22 * t
        return xyz, rgb
    if magic == _XYZ_MAGIC:
        if len(raw) != 16 + count * 12:
            raise ValueError(
                f"XYZ chunk length mismatch: {len(raw)} != {16 + count * 12}"
            )
        xyz = (
            np.frombuffer(raw, dtype="<f4", count=count * 3, offset=16)
            .reshape((-1, 3))
            .copy()
        )
        z = xyz[:, 2]
        t = np.clip((z + 0.5) / 3.0, 0.0, 1.0)
        rgb = np.column_stack(
            (0.45 + 0.35 * t, 0.52 + 0.28 * t, 0.60 + 0.22 * t)
        ).astype(np.float32)
        return xyz, rgb
    raise ValueError(f"Unknown chunk magic: {magic!r}")


def _rotmats_to_quats_xyzw(R: np.ndarray) -> np.ndarray:
    """Vectorized (N, 3, 3) proper rotation matrices -> (N, 4) unit quaternions (x, y, z, w)."""
    n = R.shape[0]
    q = np.zeros((n, 4), dtype=np.float32)
    r00, r01, r02 = R[:, 0, 0], R[:, 0, 1], R[:, 0, 2]
    r10, r11, r12 = R[:, 1, 0], R[:, 1, 1], R[:, 1, 2]
    r20, r21, r22 = R[:, 2, 0], R[:, 2, 1], R[:, 2, 2]
    trace = r00 + r11 + r22

    m0 = trace > 0.0
    m1 = (~m0) & (r00 >= r11) & (r00 >= r22)
    m2 = (~m0) & (~m1) & (r11 >= r22)
    m3 = (~m0) & (~m1) & (~m2)

    if np.any(m0):
        s = np.sqrt(np.maximum(1.0 + trace[m0], 1e-12)) * 2.0
        q[m0, 3] = 0.25 * s
        q[m0, 0] = (r21[m0] - r12[m0]) / s
        q[m0, 1] = (r02[m0] - r20[m0]) / s
        q[m0, 2] = (r10[m0] - r01[m0]) / s
    if np.any(m1):
        s = np.sqrt(np.maximum(1.0 + r00[m1] - r11[m1] - r22[m1], 1e-12)) * 2.0
        q[m1, 3] = (r21[m1] - r12[m1]) / s
        q[m1, 0] = 0.25 * s
        q[m1, 1] = (r01[m1] + r10[m1]) / s
        q[m1, 2] = (r02[m1] + r20[m1]) / s
    if np.any(m2):
        s = np.sqrt(np.maximum(1.0 + r11[m2] - r00[m2] - r22[m2], 1e-12)) * 2.0
        q[m2, 3] = (r02[m2] - r20[m2]) / s
        q[m2, 0] = (r01[m2] + r10[m2]) / s
        q[m2, 1] = 0.25 * s
        q[m2, 2] = (r12[m2] + r21[m2]) / s
    if np.any(m3):
        s = np.sqrt(np.maximum(1.0 + r22[m3] - r00[m3] - r11[m3], 1e-12)) * 2.0
        q[m3, 3] = (r10[m3] - r01[m3]) / s
        q[m3, 0] = (r02[m3] + r20[m3]) / s
        q[m3, 1] = (r12[m3] + r21[m3]) / s
        q[m3, 2] = 0.25 * s

    norms = np.linalg.norm(q, axis=1, keepdims=True)
    norms = np.where(norms > 1e-8, norms, 1.0)
    return (q / norms).astype(np.float32)


def _voxel_surfels(
    xyz: np.ndarray,
    rgb: np.ndarray,
    voxel_size: float,
    max_splats: int,
) -> np.ndarray:
    """Voxel-aggregate points into oriented Gaussian surfels, returning (M, 14) float32 array.

    Layout per splat (14 float32 = 56 bytes):
      xyz[3], scale[3], q_xyzw[4], linear_rgb[3], opacity[1]
    """
    finite = np.all(np.isfinite(xyz), axis=1)
    xyz = xyz[finite]
    rgb = rgb[finite]
    if xyz.shape[0] == 0:
        return np.empty((0, 14), dtype=np.float32)

    vs = float(voxel_size)
    while True:
        coords = np.floor(xyz / vs).astype(np.int64)
        mins = coords.min(axis=0)
        shifted = coords - mins
        dims = shifted.max(axis=0) + 1
        # Pack into unique 1D keys (fall back to structured bytes if extent is huge).
        if int(dims[0]) * int(dims[1]) * int(dims[2]) < (1 << 62):
            keys = (
                shifted[:, 0] * (int(dims[1]) * int(dims[2]))
                + shifted[:, 1] * int(dims[2])
                + shifted[:, 2]
            )
            uniq, inv, counts = np.unique(keys, return_inverse=True, return_counts=True)
        else:
            uniq, inv, counts = np.unique(
                shifted, axis=0, return_inverse=True, return_counts=True
            )
        m = counts.shape[0]
        if m <= max_splats or vs >= 0.5:
            break
        vs *= 1.25

    counts_f = counts.astype(np.float64)[:, None]
    mean_xyz = np.zeros((m, 3), dtype=np.float64)
    mean_rgb = np.zeros((m, 3), dtype=np.float64)
    for ax in range(3):
        mean_xyz[:, ax] = np.bincount(inv, weights=xyz[:, ax], minlength=m)
        mean_rgb[:, ax] = np.bincount(inv, weights=rgb[:, ax], minlength=m)
    mean_xyz /= counts_f
    mean_rgb /= counts_f

    # Compute per-voxel covariance for oriented surfels (vectorized via bincount).
    diff = xyz.astype(np.float64) - mean_xyz[inv]
    cov = np.zeros((m, 3, 3), dtype=np.float64)
    for i in range(3):
        for j in range(i, 3):
            c_ij = np.bincount(
                inv, weights=diff[:, i] * diff[:, j], minlength=m
            ) / np.maximum(counts - 1, 1)
            cov[:, i, j] = c_ij
            if i != j:
                cov[:, j, i] = c_ij

    # For single-point or nearly-degenerate voxels, use isotropic small spheres.
    reg = (0.35 * vs) ** 2
    sparse = counts < 3
    cov[sparse] = np.eye(3, dtype=np.float64) * reg
    cov[~sparse] += np.eye(3, dtype=np.float64) * ((0.12 * vs) ** 2)

    eigvals, eigvecs = np.linalg.eigh(
        cov
    )  # ascending eigenvalues: [normal, tang2, tang1]
    # Reorder columns to [tang1, tang2, normal] and enforce right-handed rotation (det = +1).
    eigvals = eigvals[:, ::-1]
    eigvecs = eigvecs[:, :, ::-1]
    dets = np.linalg.det(eigvecs)
    flip = dets < 0.0
    if np.any(flip):
        eigvecs[flip, :, 2] *= -1.0

    scales = np.sqrt(np.maximum(eigvals, 1e-8))
    # Scale surfels so adjacent voxels overlap smoothly without gaps.
    scales[:, 0] = np.clip(scales[:, 0] * 1.45, 0.45 * vs, 1.8 * vs)
    scales[:, 1] = np.clip(scales[:, 1] * 1.45, 0.45 * vs, 1.8 * vs)
    scales[:, 2] = np.clip(scales[:, 2] * 0.90, 0.15 * vs, 0.75 * vs)
    scales[sparse] = 0.55 * vs

    quats = _rotmats_to_quats_xyzw(eigvecs)
    linear_rgb = np.power(np.clip(mean_rgb, 0.0, 1.0), 2.2).astype(np.float32)
    opacity = np.full((m, 1), 0.85, dtype=np.float32)

    out = np.hstack(
        (
            mean_xyz.astype(np.float32),
            scales.astype(np.float32),
            quats.astype(np.float32),
            linear_rgb,
            opacity,
        )
    )
    return np.ascontiguousarray(out, dtype="<f4")


def _write_swgs_and_manifest(
    out_dir: Path,
    container_artifact_path: str,
    splats: np.ndarray,
    session_id: str,
    component_id: str,
    snapshot_id: str,
) -> tuple[int, str]:
    out_dir.mkdir(parents=True, exist_ok=True)
    count = int(splats.shape[0])
    header = struct.pack("<4sIII", _SWGS_MAGIC, _SWGS_VERSION, count, 0)
    body = splats.tobytes()
    total_bytes = len(header) + len(body)
    digest = hashlib.sha256(header)
    digest.update(body)
    sha256_hex = digest.hexdigest()

    swgs_path = out_dir / "global.swgs"
    tmp_swgs = out_dir / f".global.swgs.{os.getpid()}.{uuid4().hex}.tmp"
    with tmp_swgs.open("wb") as handle:
        handle.write(header)
        handle.write(body)
    try:
        tmp_swgs.chmod(0o644)
    except OSError:
        pass
    os.replace(tmp_swgs, swgs_path)

    pose_rev: dict[str, str] = {"component_id": component_id}
    if _SHA256_RE.match(snapshot_id):
        pose_rev["snapshot_digest"] = snapshot_id

    manifest = {
        "schema_version": 2,
        "state": "ready",
        "version": snapshot_id[:16] if snapshot_id else str(int(time.time())),
        "job_id": f"live-splats-{(snapshot_id[:12] if snapshot_id else 'live')}",
        "artifact": container_artifact_path,
        "artifact_size_bytes": total_bytes,
        "artifact_sha256": sha256_hex,
        "source": {
            "frame": "component",
            "frame_id": component_id,
            "session_id": session_id,
            "pose_revision": pose_rev,
        },
        "pose_revision": pose_rev,
    }

    manifest_path = out_dir / "global.swgs.manifest.json"
    tmp_manifest = (
        out_dir / f".global.swgs.manifest.json.{os.getpid()}.{uuid4().hex}.tmp"
    )
    tmp_manifest.write_text(json.dumps(manifest, sort_keys=True, indent=2))
    try:
        tmp_manifest.chmod(0o644)
    except OSError:
        pass
    os.replace(tmp_manifest, manifest_path)
    return count, sha256_hex


def _select_component(components_payload: dict) -> tuple[str, str, str] | None:
    active_session = components_payload.get("active_session_id")
    components = components_payload.get("components") or []
    candidates = [
        c
        for c in components
        if isinstance(c, dict)
        and c.get("available")
        and int(c.get("point_count") or 0) > 0
        and (not active_session or c.get("session_id") == active_session)
    ]
    if not candidates:
        return None
    # Prefer deployment composite if present, otherwise largest point count.
    deployment = [
        c
        for c in candidates
        if str(c.get("component_id", "")).startswith("deployment:")
    ]
    chosen = (
        max(deployment, key=lambda c: int(c.get("point_count") or 0))
        if deployment
        else max(candidates, key=lambda c: int(c.get("point_count") or 0))
    )
    session_id = str(chosen["session_id"])
    component_id = str(chosen["component_id"])
    sources = chosen.get("sources") or []
    snap_hint = "|".join(
        f"{s.get('robot_id')}:{s.get('revision')}:{s.get('snapshot_id')}"
        for s in sources
        if isinstance(s, dict)
    )
    return session_id, component_id, snap_hint


def _run_once(
    server_url: str,
    out_dir: Path,
    container_artifact_path: str,
    voxel_size: float,
    max_splats: int,
    chunk_cache: OrderedDict[str, tuple[np.ndarray, np.ndarray]],
    last_key: tuple[str, str, str] | None,
) -> tuple[str, str, str] | None:
    comps = _http_get_json(f"{server_url}/api/autonomy/replicas/components")
    selected = _select_component(comps)
    if selected is None:
        return last_key
    session_id, component_id, _ = selected

    view_url = (
        f"{server_url}/api/autonomy/replicas/components/view/"
        f"{urllib.parse.quote(session_id, safe='')}"
        f"?component_id={urllib.parse.quote(component_id, safe='')}"
    )
    view = _http_get_json(view_url, timeout=15.0)
    snapshot_id = str(view.get("snapshot_id") or "")
    key = (session_id, component_id, snapshot_id)
    if key == last_key:
        return last_key

    selected_view = view.get("selected") or {}
    submaps = selected_view.get("submaps") or view.get("submaps") or []
    if not submaps:
        return last_key

    all_xyz: list[np.ndarray] = []
    all_rgb: list[np.ndarray] = []
    t0 = time.monotonic()
    for submap in submaps:
        T_raw = submap.get("T_component_submap")
        if T_raw is None:
            T = np.eye(4, dtype=np.float32)
        else:
            T = np.asarray(T_raw, dtype=np.float32).reshape(4, 4)
        R = T[:3, :3]
        t = T[:3, 3]
        for chunk in submap.get("chunks") or []:
            sha = chunk.get("sha256")
            if not isinstance(sha, str) or not _SHA256_RE.match(sha):
                continue
            cached = chunk_cache.get(sha)
            if cached is None:
                raw = _http_get(f"{server_url}/api/autonomy/chunks/{sha}", timeout=15.0)
                cached = _decode_chunk(raw)
                chunk_cache[sha] = cached
                while len(chunk_cache) > 2048:
                    chunk_cache.popitem(last=False)
            else:
                chunk_cache.move_to_end(sha)
            pts, cols = cached
            if pts.shape[0] == 0:
                continue
            world_pts = pts @ R.T + t
            all_xyz.append(world_pts)
            all_rgb.append(cols)

    if not all_xyz:
        return last_key

    xyz = np.concatenate(all_xyz, axis=0)
    rgb = np.concatenate(all_rgb, axis=0)
    splats = _voxel_surfels(xyz, rgb, voxel_size=voxel_size, max_splats=max_splats)
    if splats.shape[0] == 0:
        return last_key

    count, sha256_hex = _write_swgs_and_manifest(
        out_dir=out_dir,
        container_artifact_path=container_artifact_path,
        splats=splats,
        session_id=session_id,
        component_id=component_id,
        snapshot_id=snapshot_id,
    )
    dt_ms = (time.monotonic() - t0) * 1000.0
    log.info(
        "Published %d splats (%d raw pts) for %s/%s in %.0f ms (sha256=%s)",
        count,
        xyz.shape[0],
        session_id[:8],
        component_id,
        dt_ms,
        sha256_hex[:12],
    )
    return key


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server-url", default="http://127.0.0.1:8080")
    parser.add_argument("--out-dir", default="/app/sessions/reconstruction")
    parser.add_argument(
        "--container-artifact-path",
        default="/app/sessions/reconstruction/global.swgs",
    )
    parser.add_argument("--interval", type=float, default=5.0)
    parser.add_argument("--voxel-size", type=float, default=0.06)
    parser.add_argument("--max-splats", type=int, default=60000)
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    out_dir = Path(args.out_dir)
    chunk_cache: OrderedDict[str, tuple[np.ndarray, np.ndarray]] = OrderedDict()
    last_key: tuple[str, str, str] | None = None
    log.info(
        "Starting live_splats publisher: server=%s out_dir=%s voxel=%.3fm max_splats=%d",
        args.server_url,
        out_dir,
        args.voxel_size,
        args.max_splats,
    )

    while True:
        try:
            last_key = _run_once(
                server_url=args.server_url,
                out_dir=out_dir,
                container_artifact_path=args.container_artifact_path,
                voxel_size=args.voxel_size,
                max_splats=args.max_splats,
                chunk_cache=chunk_cache,
                last_key=last_key,
            )
        except KeyboardInterrupt:
            log.info("Shutting down live_splats publisher")
            return 0
        except Exception:
            log.exception("live_splats update error")
        if args.once:
            return 0
        time.sleep(args.interval)


if __name__ == "__main__":
    sys.exit(main())
