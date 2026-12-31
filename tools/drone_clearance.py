#!/usr/bin/env python3
"""Ground-truth wall clearance of a drone in a SubT Finals run.

The distance from the drone's body centre (the recorder's world pose in
``RUN_DIR/trajectory.csv``) to the nearest point of the world's collision
mesh, exploring and in the Home phase apart (``home.json``'s command), with
the seconds spent within the rotor circle (``FOOTPRINT_RADIUS_M``). The
take-off and landing column, within 1.5 m of the pad and under 0.8 m above
it, is left out.

The adapter's ``flight.min_wall_clearance_m`` (judged by
``scripts/drone_run_report.py``) is another measure: its believed pose to the
centres of the 0.2 m wall cells its lidar has seen. It reads low by up to a
cell and the odometry error: fleet6-integ6-r1 flagged 0.11 m where the truth
was 0.26 m. A trial on the simulator reports this one.

The mesh surface is sampled at SAMPLES_PER_M2 (about 0.05 m apart) within
MARGIN_M of the track; the nearest sample is at most about 0.04 m beyond the
surface. The triangles are cached in ``~/.cache/swarmdeck/`` under the mesh's
content hash; building the cache needs trimesh once, then numpy and scipy.

usage: python3 tools/drone_clearance.py RUN_DIR [--robot robot_5] [--mesh PATH]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from adapters.drone_config import FOOTPRINT_RADIUS_M  # noqa: E402
from tools.subt_ground_score import (  # noqa: E402
    CACHE_DIR,
    load_triangles,
    resolve_mesh,
)

SAMPLES_PER_M2 = 400
MARGIN_M = 3.0
PAD_RADIUS_M, PAD_HEIGHT_M = 1.5, 0.8


def triangles(mesh: Path, cache_dir: Path = CACHE_DIR) -> np.ndarray:
    """The mesh's triangles in the world frame, (F, 3, 3) float32, cached."""
    digest = hashlib.sha256(mesh.read_bytes()).hexdigest()[:16]
    cached = cache_dir / f"subt_triangles-{digest}.npy"
    if cached.exists():
        return np.load(cached)
    tri = load_triangles(mesh).astype(np.float32)
    cache_dir.mkdir(parents=True, exist_ok=True)
    np.save(cached, tri)
    return tri


def nearest_surface(points: np.ndarray, tri: np.ndarray) -> np.ndarray:
    """Distance from each of ``points`` (N, 3) to the sampled mesh surface."""
    from scipy.spatial import cKDTree

    lo, hi = points.min(0) - MARGIN_M, points.max(0) + MARGIN_M
    tri = tri[((tri.max(1) >= lo) & (tri.min(1) <= hi)).all(1)].astype(np.float64)
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    area = 0.5 * np.linalg.norm(np.cross(e1, e2), axis=1)
    count = np.maximum(1, np.ceil(area * SAMPLES_PER_M2).astype(int))
    index = np.repeat(np.arange(len(tri)), count)
    rng = np.random.default_rng(0)
    u, v = rng.random(len(index)), rng.random(len(index))
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    samples = tri[index, 0] + u[:, None] * e1[index] + v[:, None] * e2[index]
    return cKDTree(samples).query(points)[0]


def clearance(track: np.ndarray, tri: np.ndarray, start_s: float, home_s=None) -> dict:
    """``track`` (N, 4): sim_s, x, y, z of one drone, its first row on the
    pad. Per phase (``exploring``, ``home``): the minimum, when (seconds
    from ``start_s``) and where, and the seconds within the rotor circle."""
    pad = track[0, 1:4]
    airborne = (track[:, 0] >= start_s) & (
        (np.hypot(track[:, 1] - pad[0], track[:, 2] - pad[1]) > PAD_RADIUS_M)
        | (track[:, 3] - pad[2] > PAD_HEIGHT_M)
    )
    track = track[airborne]
    if not len(track):
        return {}
    distance = nearest_surface(track[:, 1:4], tri)
    step = np.diff(track[:, 0], append=track[-1, 0])
    step[step > 1.0] = 0.0  # a recording gap carries no time
    home_s = np.inf if home_s is None else home_s
    result = {}
    for phase, keep in (
        ("exploring", track[:, 0] < home_s),
        ("home", track[:, 0] >= home_s),
    ):
        if not keep.any():
            continue
        d, rows = distance[keep], track[keep]
        i = int(d.argmin())
        result[phase] = {
            "min_m": round(float(d[i]), 2),
            "t_s": round(float(rows[i, 0] - start_s), 1),
            "at": [round(float(c), 2) for c in rows[i, 1:4]],
            "within_rotor_s": round(float(step[keep][d < FOOTPRINT_RADIUS_M].sum()), 1),
        }
    return result


def run_clearance(run: Path, drones, rows, mesh: Path | None = None) -> dict:
    """Per drone of a run: ``clearance`` from the trial's trajectory rows
    ``(sim_s, robot, x, y, z, ...)``."""
    start = json.loads((run / "start.json").read_text())
    home = run / "home.json"
    home_s = json.loads(home.read_text())["command_sim_s"] if home.exists() else None
    tri = triangles(mesh or resolve_mesh(None))
    result = {}
    for drone in drones:
        track = np.array([row[0:1] + row[2:5] for row in rows if row[1] == drone])
        if len(track):
            result[drone] = clearance(
                track, tri, start.get("exploration_start_sim_s", start["sim_s"]), home_s
            )
    return result


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("run", type=Path)
    parser.add_argument("--robot", action="append")
    parser.add_argument("--mesh")
    args = parser.parse_args(argv)
    from tools.sim_trial import read_trajectory

    rows, _ = read_trajectory(args.run / "trajectory.csv")
    drones = args.robot or json.loads((args.run / "start.json").read_text()).get(
        "drones", []
    )
    mesh = resolve_mesh(args.mesh)
    print(json.dumps(run_clearance(args.run, drones, rows, mesh), indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
