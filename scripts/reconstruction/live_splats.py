#!/usr/bin/env python3
"""CPU-based live Gaussian Splat (SWGS v1) publisher for SwarmDeck.

Polls the SwarmDeck server's active replica component, fetches immutable
colored point-cloud submap chunks over HTTP, voxel-downsamples and fits
oriented 2DGS-style flat Gaussian surfels using 3x3x3 spatial neighborhood PCA,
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
_LIGHT_DIR = np.array([0.35, 0.55, 0.76], dtype=np.float64)
_LIGHT_DIR /= np.linalg.norm(_LIGHT_DIR)


def _http_get(url: str, timeout: float = 15.0) -> bytes:
    req = urllib.request.Request(url)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.read()


def _http_get_json(url: str, timeout: float = 10.0) -> dict:
    return json.loads(_http_get(url, timeout=timeout).decode("utf-8"))


def _srgb_to_linear(rgb: np.ndarray) -> np.ndarray:
    c = np.clip(rgb, 0.0, 1.0)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).astype(
        np.float32
    )


def _decode_chunk(raw: bytes) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Decode SDXYZ1 or SDRGB1 chunk into (xyz, srgb, colored_mask).

    Matches ``autonomy.mapping.decode_xyz_f32`` / ``decode_xyzrgba_f32_u8``:
    8-byte magic + uint64 count, followed by planar float32 XYZ (12*N bytes)
    and, for SDRGB1, uint8 RGBA (4*N bytes).
    """
    empty_xyz = np.empty((0, 3), dtype=np.float32)
    empty_col = np.empty((0,), dtype=bool)
    if len(raw) < 16:
        return empty_xyz, empty_xyz, empty_col
    magic = raw[:8]
    count = struct.unpack("<Q", raw[8:16])[0]
    if count == 0:
        return empty_xyz, empty_xyz, empty_col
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
        colored = rgba[:, 3] > 0
        return xyz, rgb, colored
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
        rgb = np.zeros_like(xyz, dtype=np.float32)
        colored = np.zeros((count,), dtype=bool)
        return xyz, rgb, colored
    raise ValueError(f"Unknown chunk magic: {magic!r}")


def _rotmats_to_quats_xyzw(R: np.ndarray) -> np.ndarray:
    """Vectorized (N, 3, 3) proper rotation matrices -> (N, 4) unit quaternions (x, y, z, w)."""
    n = R.shape[0]
    q = np.zeros((n, 4), dtype=np.float64)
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
    bad = (~np.isfinite(norms[:, 0])) | (norms[:, 0] < 1e-8)
    if np.any(bad):
        q[bad] = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        norms[bad] = 1.0
    return (q / norms).astype(np.float32)


def _voxel_surfels(
    xyz: np.ndarray,
    rgb: np.ndarray,
    colored: np.ndarray,
    voxel_size: float,
    max_splats: int,
) -> np.ndarray:
    """Voxel-aggregate points into crisp oriented 2DGS-style flat surfels.

    Uses vectorized 3x3x3 spatial neighborhood PCA over padded 1D int64 voxel
    keys so sparse LiDAR rings still produce accurate surface normals and
    paper-thin oriented discs instead of thick isotropic spheres.

    Layout per splat (14 float32 = 56 bytes):
      xyz[3], scale[3], q_xyzw[4], linear_rgb[3], opacity[1]
    """
    finite = np.all(np.isfinite(xyz), axis=1)
    xyz = xyz[finite]
    rgb = rgb[finite]
    colored = colored[finite]
    if xyz.shape[0] == 0:
        return np.empty((0, 14), dtype=np.float32)

    vs = float(voxel_size)
    while True:
        coords = np.floor(xyz / vs).astype(np.int64)
        mins = coords.min(axis=0)
        # Shift by +1 so dx, dy, dz in {-1, 0, +1} stays >= 0 and never wraps.
        shifted = (coords - mins) + 1
        dims = shifted.max(axis=0) + 2
        sy = int(dims[1])
        sz = int(dims[2])
        stride_x = sy * sz
        if int(dims[0]) * stride_x < (1 << 62):
            keys = shifted[:, 0] * stride_x + shifted[:, 1] * sz + shifted[:, 2]
            uniq_keys, inv, counts = np.unique(
                keys, return_inverse=True, return_counts=True
            )
            use_1d_grid = True
        else:
            uniq_keys, inv, counts = np.unique(
                shifted, axis=0, return_inverse=True, return_counts=True
            )
            use_1d_grid = False
        m = counts.shape[0]
        if m <= max_splats or vs >= 0.5:
            break
        vs *= 1.25

    xyz64 = xyz.astype(np.float64, copy=False)
    # Shift coordinates by global centroid for numerical stability in second moments.
    origin = xyz64.mean(axis=0)
    rel = xyz64 - origin

    sum_rel = np.zeros((m, 3), dtype=np.float64)
    for ax in range(3):
        sum_rel[:, ax] = np.bincount(inv, weights=rel[:, ax], minlength=m)
    mean_xyz = sum_rel / counts[:, None] + origin

    # 6 unique outer-product sums per voxel: xx, xy, xz, yy, yz, zz
    q_pairs = ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))
    outer_vox = np.zeros((m, 6), dtype=np.float64)
    for idx_q, (i, j) in enumerate(q_pairs):
        outer_vox[:, idx_q] = np.bincount(
            inv, weights=rel[:, i] * rel[:, j], minlength=m
        )

    # Color accumulation: prefer camera-colored samples so uncolored LiDAR points
    # in the same voxel do not wash out OAK-D RGB.
    col_f = colored.astype(np.float64)
    colored_counts = np.bincount(inv, weights=col_f, minlength=m)
    sum_colored_rgb = np.zeros((m, 3), dtype=np.float64)
    for ax in range(3):
        sum_colored_rgb[:, ax] = np.bincount(
            inv, weights=rgb[:, ax] * col_f, minlength=m
        )

    # 3x3x3 neighborhood accumulation via 27-offset sorted key lookup.
    nbr_count = counts.astype(np.float64).copy()
    nbr_voxels = np.ones((m,), dtype=np.int32)
    nbr_sum = sum_rel.copy()
    nbr_outer = outer_vox.copy()

    if use_1d_grid:
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    if dx == 0 and dy == 0 and dz == 0:
                        continue
                    offset = dx * stride_x + dy * sz + dz
                    target = uniq_keys + offset
                    pos = np.searchsorted(uniq_keys, target)
                    pos_clamped = np.minimum(pos, m - 1)
                    hit = (pos < m) & (uniq_keys[pos_clamped] == target)
                    if not np.any(hit):
                        continue
                    src = pos_clamped[hit]
                    nbr_count[hit] += counts[src]
                    nbr_voxels[hit] += 1
                    nbr_sum[hit] += sum_rel[src]
                    nbr_outer[hit] += outer_vox[src]

    # Filter isolated 1-point noise floaters (0 neighbors and single raw point).
    keep = (nbr_voxels > 1) | (counts > 1)
    if np.any(keep):
        mean_xyz = mean_xyz[keep]
        nbr_count = nbr_count[keep]
        nbr_voxels = nbr_voxels[keep]
        nbr_sum = nbr_sum[keep]
        nbr_outer = nbr_outer[keep]
        colored_counts = colored_counts[keep]
        sum_colored_rgb = sum_colored_rgb[keep]
        m = mean_xyz.shape[0]

    # Exact raw-point covariance in each voxel's 3x3x3 neighborhood.
    mu = nbr_sum / nbr_count[:, None]
    cov = np.zeros((m, 3, 3), dtype=np.float64)
    for idx_q, (i, j) in enumerate(q_pairs):
        c_ij = nbr_outer[:, idx_q] / nbr_count - mu[:, i] * mu[:, j]
        cov[:, i, j] = c_ij
        if i != j:
            cov[:, j, i] = c_ij

    sparse = nbr_count < 3
    eps_cov = (0.05 * vs) ** 2
    cov[sparse] = np.eye(3, dtype=np.float64) * ((0.35 * vs) ** 2)
    cov[~sparse] += np.eye(3, dtype=np.float64) * eps_cov

    eigvals, eigvecs = np.linalg.eigh(cov)  # ascending: [normal, tang2, tang1]
    eigvals = np.maximum(eigvals[:, ::-1], 1e-10)
    eigvecs = eigvecs[:, :, ::-1]  # columns: [tang1, tang2, normal]
    dets = np.linalg.det(eigvecs)
    flip = dets < 0.0
    if np.any(flip):
        eigvecs[flip, :, 2] *= -1.0

    # Paper-thin flat surfels (2DGS-style discs): tangent scales track local
    # voxel density without blurry overspill; normal scale is very thin.
    dense_t = np.clip((nbr_voxels.astype(np.float64) - 2.0) / 8.0, 0.0, 1.0)
    base_t = (0.90 - 0.28 * dense_t) * vs  # 0.62*vs dense -> 0.90*vs sparse
    s0 = np.sqrt(eigvals[:, 0])
    s1 = np.sqrt(eigvals[:, 1])
    s_ref = np.maximum(np.sqrt(s0 * s1), 1e-6)
    ratio0 = np.clip(s0 / s_ref, 0.72, 1.35)
    ratio1 = np.clip(s1 / s_ref, 0.72, 1.35)

    scales = np.empty((m, 3), dtype=np.float64)
    scales[:, 0] = np.clip(base_t * ratio0, 0.42 * vs, 1.15 * vs)
    scales[:, 1] = np.clip(base_t * ratio1, 0.42 * vs, 1.15 * vs)
    scales[:, 2] = np.clip(0.08 * vs, 0.002, 0.012)
    if np.any(sparse):
        scales[sparse] = 0.40 * vs

    quats = _rotmats_to_quats_xyzw(eigvecs)

    # Normal-shaded neutral height tint for uncolored LiDAR voxels; true OAK-D RGB
    # for camera-colored voxels.
    normals = eigvecs[:, :, 2]
    shade = 0.58 + 0.42 * np.abs(normals @ _LIGHT_DIR)
    z = mean_xyz[:, 2]
    zt = np.clip((z + 0.5) / 3.0, 0.0, 1.0)
    srgb = np.column_stack(
        (
            (0.46 + 0.30 * zt) * shade,
            (0.53 + 0.26 * zt) * shade,
            (0.62 + 0.20 * zt) * shade,
        )
    )
    has_color = colored_counts > 0
    if np.any(has_color):
        srgb[has_color] = sum_colored_rgb[has_color] / colored_counts[has_color, None]

    linear_rgb = _srgb_to_linear(srgb)
    opacity = np.where(nbr_voxels >= 3, 0.98, 0.85).astype(np.float32)[:, None]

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
    chunk_cache: OrderedDict[str, tuple[np.ndarray, np.ndarray, np.ndarray]],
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
    all_colored: list[np.ndarray] = []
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
            pts, cols, col_mask = cached
            if pts.shape[0] == 0:
                continue
            world_pts = pts @ R.T + t
            all_xyz.append(world_pts)
            all_rgb.append(cols)
            all_colored.append(col_mask)

    if not all_xyz:
        return last_key

    xyz = np.concatenate(all_xyz, axis=0)
    rgb = np.concatenate(all_rgb, axis=0)
    colored = np.concatenate(all_colored, axis=0)
    splats = _voxel_surfels(
        xyz, rgb, colored, voxel_size=voxel_size, max_splats=max_splats
    )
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
    parser.add_argument("--voxel-size", type=float, default=0.04)
    parser.add_argument("--max-splats", type=int, default=80000)
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    out_dir = Path(args.out_dir)
    chunk_cache: OrderedDict[str, tuple[np.ndarray, np.ndarray, np.ndarray]] = (
        OrderedDict()
    )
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
