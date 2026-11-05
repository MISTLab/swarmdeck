#!/usr/bin/env python3
"""Ground-truth exploration score of DARPA SubT Finals prize-round world 01 runs.

usage: python3 tools/subt_ground_score.py RUN_DIR... [--mesh PATH] [--range 10]
       [--minutes N] [--json OUT]

Each run is read from ``RUN_DIR/recorder/trajectory.csv`` (or the copy
``tools/sim_trial.py`` leaves in ``RUN_DIR/trajectory.csv``): world ground
truth of every robot on the simulated clock, which needs ``RUN_DIR/start.json``:
time starts at its exploration start (``exploration_start_sim_s``, else
``sim_s``) and its ``drones`` are left out; this scores ground robots. A
legacy single-robot run without a trajectory is read from the ``gt`` rows of
``RUN_DIR/cmd.jsonl`` (robot_0, about 1.7 Hz, on the **wall** clock ``w``),
starting at its first row. ``--minutes N`` keeps the first N minutes, so runs
of different lengths compare over the same window.

Coverage (fleet union): the fraction of the world's reachable floor seen
within ``--range`` metres line of sight. Ground truth comes from the collision
mesh, rasterised into 0.5 m columns (a vertical ray through every cell centre,
done by binning triangles): floor = upward surface (normal z > 0.7) with >= 1 m
headroom, kept only where 4-connected to the start (-14.5, 0) with <= 0.3 m
steps and not crossed by a steep surface. A pose sees a floor cell when every
cell sampled on the straight segment between their centres, its own included,
is reachable floor. The world has no cell with two reachable levels, so line of
sight is planar; z is not used (as in the earlier scratch scoring).

Motion (per robot, from ground-truth differencing): distance, moving share
(speed >= 0.1 m/s), mean speed while moving, share of moving time at >= 1.4
m/s, reverse share (velocity against the yaw heading), direction flips per
minute, share of distance driven onto 2 m cells not visited before, the
longest stay within 0.5 m of one spot, and the minimum z.

Requirements: numpy; building the ground truth also needs trimesh and scipy
(``pip install numpy scipy trimesh``). The mesh is ``--mesh`` (the .glb, or the
directory holding it), else ``$SWARMDECK_SUBT_FINALS_DIR``, else the argos3
checkout under ``~/Projects``. The raster (under 10 s to build) is cached in
``~/.cache/swarmdeck/`` under the mesh's content hash and the model
parameters; with a cache hit only numpy is needed.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from tools.sim_trial import read_trajectory  # noqa: E402

MESH_NAME = "finals_prize_round_world_01.collision.glb"
MESH_ENV = "SWARMDECK_SUBT_FINALS_DIR"
DEFAULT_MESH_DIR = (
    Path.home()
    / "Projects/argos3/src/plugins/simulator/photorealism/environments"
    / "finals_prize_round_world_01"
)
CACHE_DIR = Path.home() / ".cache" / "swarmdeck"

# Ground-truth raster model (unchanged from the scratch coverage.py).
RES, K = 0.5, 4  # cell size (m), max floor levels per cell
X0, Y0, NX, NY = -34.0, -96.0, 904, 424  # covers x [-34, 418], y [-96, 116]
START = (-14.5, 0.0)
HEADROOM, STEP, UP = 1.0, 0.3, 0.7
WALL_SAMPLE_M2, WALL_SEED = 0.01, 0  # steep-surface sampling: 100 points/m^2
MODEL = {
    "version": 1,
    "res": RES,
    "levels": K,
    "origin": [X0, Y0],
    "shape": [NX, NY],
    "start": list(START),
    "headroom": HEADROOM,
    "step": STEP,
    "up": UP,
    "wall_sample_m2": WALL_SAMPLE_M2,
    "wall_seed": WALL_SEED,
}

# Motion. Speed is the displacement of the linearly interpolated track over
# VELOCITY_WINDOW_S centred on each sample, the same span for the 10 Hz
# recorder and the ~0.6 s legacy gt rows, so both formats compare. 1 s keeps
# the legacy rows' 2 cm rounding under 0.02 m/s of speed error (well below
# MOVING_MPS) and spans several 10 Hz physics steps, yet is shorter than the
# stops and reversals it has to resolve (each blurs by under 0.5 s). A window
# whose enclosing samples span over MAX_SPAN_S straddles a recording gap and
# gives no speed; intervals over MAX_GAP_S carry no time.
VELOCITY_WINDOW_S = 1.0
MAX_SPAN_S = 2.5
MAX_GAP_S = 2.0
MOVING_MPS = 0.1
FAST_MPS = 1.4
FLIP_MPS = 0.3  # direction flips count only decisive travel, as on Nav2's commands
NEW_CELL_M = 2.0
STUCK_RADIUS_M = 0.5
MINUTE_SLACK_S = 1.0  # a minute mark within a sample spacing of the end counts


def default_mesh() -> Path:
    base = os.environ.get(MESH_ENV)
    return (Path(base) if base else DEFAULT_MESH_DIR) / MESH_NAME


def resolve_mesh(path: str | None) -> Path:
    mesh = Path(path) if path else default_mesh()
    return mesh / MESH_NAME if mesh.is_dir() else mesh


# ---------------------------------------------------------------- ground truth


def load_triangles(mesh: Path) -> np.ndarray:
    import trimesh

    m = trimesh.load(str(mesh), force="mesh")
    v = m.vertices[m.faces]  # (F, 3, 3), glTF y-up
    # glTF y-up -> SDF/world z-up: (x, y, z)_gltf = (X, Z, -Y)_world, the
    # inverse of import_fuel_world.py's Z_UP_TO_Y_UP (-90 deg about x).
    return np.stack([v[..., 0], -v[..., 2], v[..., 1]], axis=-1)


def column_hits(tri):
    """(cell, z, upward) for every triangle crossing a cell-centre vertical."""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    norm = np.linalg.norm(n, axis=1)
    keep = np.abs(n[:, 2]) > 1e-9 * np.maximum(norm, 1e-30)  # drop vertical faces
    tri, up = tri[keep], (n[keep, 2] / norm[keep]) > UP
    u = (tri[..., 0] - X0) / RES - 0.5  # cell centres at integers
    w = (tri[..., 1] - Y0) / RES - 0.5
    i0, i1 = np.ceil(u.min(1)).astype(int), np.floor(u.max(1)).astype(int)
    j0, j1 = np.ceil(w.min(1)).astype(int), np.floor(w.max(1)).astype(int)
    ni, nj = np.maximum(i1 - i0 + 1, 0), np.maximum(j1 - j0 + 1, 0)
    cnt = ni * nj
    cells, zs, ups = [], [], []
    bounds = np.searchsorted(
        np.cumsum(cnt), np.arange(0, cnt.sum() + 1, 20_000_000)[1:]
    )
    for a, b in zip(np.r_[0, bounds], np.r_[bounds, len(tri)]):
        t = np.repeat(np.arange(a, b), cnt[a:b])
        if not len(t):
            continue
        k = np.arange(len(t)) - np.repeat(np.cumsum(cnt[a:b]) - cnt[a:b], cnt[a:b])
        ci, cj = i0[t] + k % ni[t], j0[t] + k // ni[t]
        # barycentric coordinates of the cell centre in the projected triangle
        ax, ay, bx, by, cx, cy = u[t, 0], w[t, 0], u[t, 1], w[t, 1], u[t, 2], w[t, 2]
        det = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        l1 = ((by - cy) * (ci - cx) + (cx - bx) * (cj - cy)) / det
        l2 = ((cy - ay) * (ci - cx) + (ax - cx) * (cj - cy)) / det
        l3 = 1 - l1 - l2
        e = -1e-9
        ok = (l1 >= e) & (l2 >= e) & (l3 >= e)
        ok &= (ci >= 0) & (ci < NX) & (cj >= 0) & (cj < NY)
        z = l1 * tri[t, 0, 2] + l2 * tri[t, 1, 2] + l3 * tri[t, 2, 2]
        cells.append((cj * NX + ci)[ok])
        zs.append(z[ok])
        ups.append(up[t][ok])
    return np.concatenate(cells), np.concatenate(zs), np.concatenate(ups)


def build_ground_truth(mesh: Path):
    """``(h, reach)``: floor heights (NY, NX, K), NaN where none, and the floor
    levels reachable from START."""
    tri = load_triangles(mesh)
    cell, z, up = column_hits(tri)
    o = np.lexsort((z, cell))
    cell, z, up = cell[o], z[o], up[o]
    key = cell * 1000.0 + (z + 100.0)  # z + 100 in (0, 1000): by cell, then z
    # first surface above (skip coplanar duplicates)
    nxt = np.searchsorted(key, key + 0.05, side="right")
    above = np.full(len(z), np.inf)
    has = nxt < len(z)
    same = has.copy()
    same[has] = cell[nxt[has]] == cell[has]
    above[same] = z[nxt[same]] - z[same]
    # a roof is required: tiles ship a full-footprint ground plane that runs
    # under the rock between tunnels, where only the (vertical) walls stop a robot
    f = up & (above >= HEADROOM) & np.isfinite(above)
    fc, fz = cell[f], z[f]
    # merge near-duplicate levels (stacked/coplanar floor triangles), keep K lowest
    newlvl = np.r_[True, (fc[1:] != fc[:-1]) | (fz[1:] - fz[:-1] > 0.1)]
    fc, fz = fc[newlvl], fz[newlvl]
    rank = np.arange(len(fc)) - np.searchsorted(fc, fc)
    if (rank >= K).any():
        print(
            f"warning: {np.unique(fc[rank >= K]).size} cells have > {K} floor levels",
            file=sys.stderr,
        )
    h = np.full((NY * NX, K), np.nan)
    h[fc[rank < K], rank[rank < K]] = fz[rank < K]
    h = h.reshape(NY, NX, K)
    reach = flood(h, wall_blocks(tri, h))
    # frame self-check: the 3.3 m gate at x = -10.5 is open, the hangar wall
    # beside it is not
    gate, wall = cell_of(-10.5, 0), cell_of(-10.5, 2.5)
    assert reach.any(2)[gate[::-1]] and not reach.any(2)[wall[::-1]]
    return h, reach


def wall_blocks(tri, h):
    """blocked[axis][j, i, ka, kb]: a steep surface crosses the segment from cell
    (i, j) level ka to its +x (axis 0) / +y (axis 1) neighbour level kb, between
    the higher floor + 0.1 m and the lower floor + HEADROOM (vertical walls miss
    the column rays)."""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    norm = np.linalg.norm(n, axis=1)
    steep = np.abs(n[:, 2]) < UP * norm
    tri = tri[steep]
    cnt = np.ceil(norm[steep] / 2 / WALL_SAMPLE_M2).astype(int)
    rng = np.random.default_rng(WALL_SEED)
    blocked = [np.zeros((NY, NX - 1, K, K), bool), np.zeros((NY - 1, NX, K, K), bool)]
    bounds = np.searchsorted(np.cumsum(cnt), np.arange(0, cnt.sum() + 1, 5_000_000)[1:])
    for a, b in zip(np.r_[0, bounds], np.r_[bounds, len(tri)]):
        t = np.repeat(np.arange(a, b), cnt[a:b])
        r1 = np.sqrt(rng.random(len(t)))[:, None]
        r2 = rng.random(len(t))[:, None]
        p = (1 - r1) * tri[t, 0] + r1 * (1 - r2) * tri[t, 1] + r1 * r2 * tri[t, 2]
        uv = np.stack([(p[:, 0] - X0) / RES - 0.5, (p[:, 1] - Y0) / RES - 0.5], 1)
        for ax in (0, 1):
            along, across = uv[:, ax], uv[:, 1 - ax]
            ia, ic = np.floor(along).astype(int), np.rint(across).astype(int)
            # within 0.1 m of the centre-to-centre segment
            near = np.abs(across - ic) < 0.2
            i, j = (ia, ic) if ax == 0 else (ic, ia)
            ok = near & (i >= 0) & (j >= 0) & (i < NX - 1 + ax) & (j < NY - ax)
            i, j, z = i[ok], j[ok], p[ok, 2]
            ha, hb = h[j, i], h[j + ax, i + 1 - ax]
            for ka in range(K):
                for kb in range(K):
                    lo = np.fmax(ha[:, ka], hb[:, kb]) + 0.1
                    hi = np.fmin(ha[:, ka], hb[:, kb]) + HEADROOM
                    hit = (z > lo) & (z < hi)
                    blocked[ax][j[hit], i[hit], ka, kb] = True
    return blocked


def flood(h, blocked):
    """Nodes (cell, level) connected to the start with |dz| <= STEP per
    4-neighbour step."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    idx = np.arange(h.size).reshape(h.shape)
    rows, cols = [], []
    pairs = [
        (blocked[0], (slice(None), slice(0, -1)), (slice(None), slice(1, None))),
        (blocked[1], (slice(0, -1), slice(None)), (slice(1, None), slice(None))),
    ]
    for bl, sl_a, sl_b in pairs:
        for ka in range(K):
            for kb in range(K):
                dz = np.abs(h[sl_a][..., ka] - h[sl_b][..., kb])
                ok = (dz <= STEP) & ~bl[..., ka, kb]  # NaN -> False
                rows.append(idx[sl_a][..., ka][ok])
                cols.append(idx[sl_b][..., kb][ok])
    r, c = np.concatenate(rows), np.concatenate(cols)
    graph = coo_matrix((np.ones(len(r)), (r, c)), shape=(h.size,) * 2)
    _, lab = connected_components(graph, directed=False)
    i, j = cell_of(*START)
    starts = [lab[idx[j, i, k]] for k in range(K) if abs(h[j, i, k] - 0.0) < 0.5]
    assert starts, f"no floor at z~0 under the start, levels {h[j, i]}"
    return (lab.reshape(h.shape) == starts[0]) & ~np.isnan(h)


def cell_of(x, y):
    return int((x - X0) // RES), int((y - Y0) // RES)


def cache_path(mesh: Path, cache_dir: Path = CACHE_DIR) -> Path:
    digest = hashlib.sha256()
    with mesh.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    model = hashlib.sha256(json.dumps(MODEL, sort_keys=True).encode()).hexdigest()
    name = f"subt_ground_truth-{digest.hexdigest()[:16]}-{model[:12]}.npz"
    return cache_dir / name


def ground_truth(mesh: Path, cache_dir: Path = CACHE_DIR):
    """``(h, reach)`` of ``mesh``, from the cache or built (then cached)."""
    cache = cache_path(mesh, cache_dir)
    if cache.exists():
        with np.load(cache) as data:
            return data["h"], data["reach"]
    t0 = time.time()
    h, reach = build_ground_truth(mesh)
    print(f"ground truth built in {time.time() - t0:.0f} s -> {cache}", file=sys.stderr)
    cache.parent.mkdir(parents=True, exist_ok=True)
    partial = cache.with_name(cache.name + f".{os.getpid()}.tmp.npz")
    np.savez_compressed(partial, h=h, reach=reach)
    os.replace(partial, cache)
    return h, reach


# -------------------------------------------------------------------- coverage


def view_rays(range_m: float):
    """``(s, di, dj)``: ray sample fractions (column) and the cell offsets of
    every target within ``range_m``; samples are under half a cell apart."""
    r = int(np.ceil(range_m / RES))
    dj, di = np.mgrid[-r : r + 1, -r : r + 1]
    disk = (di**2 + dj**2) * RES**2 <= range_m**2
    s = np.linspace(0, 1, 2 * r + 2)[:, None]
    return s, di[disk], dj[disk]


def visible(floor, i, j, rays):
    """``(rj, ri)`` of the floor cells seen from cell (i, j): every sampled
    cell on the segment, the robot's own included, is floor. Only floor cells
    block, not the flood fill's wall-crossing edges, so a blocker thinner than
    a cell between two floor cells does not stop the view."""
    s, di, dj = rays
    ny, nx = floor.shape
    ri = np.clip(np.rint(i + s * di), 0, nx - 1).astype(int)
    rj = np.clip(np.rint(j + s * dj), 0, ny - 1).astype(int)
    vis = floor[rj, ri].all(0)
    return rj[-1, vis], ri[-1, vis]


def explore(samples, floor, range_m):
    """``(times, counts, explored)``: the explored cell count after each of
    the time-sorted ``(t, x, y)`` samples, and the final explored mask."""
    ny, nx = floor.shape
    rays = view_rays(range_m)
    explored = np.zeros_like(floor, dtype=bool)
    seen = set()
    counts = np.zeros(len(samples), dtype=int)
    total = 0
    for n, (_, x, y) in enumerate(samples):
        i, j = cell_of(x, y)
        if (i, j) not in seen and 0 <= i < nx and 0 <= j < ny:
            seen.add((i, j))
            rj, ri = visible(floor, i, j, rays)
            explored[rj, ri] = True
            total = int(explored.sum())
        counts[n] = total
    return np.asarray(samples)[:, 0], counts, explored


def minute_marks(times, counts, duration_s):
    """Explored cell count at each whole minute from 0 to the end."""
    marks = np.arange(0, math.floor((duration_s + MINUTE_SLACK_S) / 60) + 1) * 60.0
    k = np.searchsorted(times, marks, side="right") - 1
    return [int(counts[i]) if i >= 0 else 0 for i in k]


# ---------------------------------------------------------------------- motion


def window_velocity(t, xy, window=VELOCITY_WINDOW_S, max_span=MAX_SPAN_S):
    """Velocity (N, 2) at every sample: the displacement of the linearly
    interpolated track from ``window``/2 before to ``window``/2 after it
    (clamped to the track ends) over that time. NaN where the clamped window is
    under half ``window`` or the samples enclosing it span over ``max_span``."""
    n = len(t)
    a, b = np.maximum(t - window / 2, t[0]), np.minimum(t + window / 2, t[-1])
    lo = np.clip(np.searchsorted(t, a, side="right") - 1, 0, n - 1)
    hi = np.clip(np.searchsorted(t, b, side="left"), 0, n - 1)
    ok = (b - a >= window / 2) & (t[hi] - t[lo] <= max_span)
    at = [np.c_[np.interp(s, t, xy[:, 0]), np.interp(s, t, xy[:, 1])] for s in (a, b)]
    v = np.full((n, 2), np.nan)
    v[ok] = (at[1] - at[0])[ok] / (b - a)[ok, None]
    return v


def new_ground(xy, cell=NEW_CELL_M):
    """``(distance, onto_new)``: planar path length and the length of the
    steps ending in a ``cell`` m cell (centred on multiples of ``cell``) during
    the robot's first stay in it, from entering it until first leaving it.

    The scratch runstats.py counted only the step that enters an unvisited
    cell, which scales with the sample spacing (about v * dt / cell on fresh
    ground) and so cannot compare the 10 Hz recorder with the 0.6 s gt rows."""
    steps = np.hypot(*np.diff(xy, axis=0).T)
    cells = np.floor(xy / cell + 0.5).astype(np.int64)
    entered = np.r_[True, (cells[1:] != cells[:-1]).any(1)]
    stay = np.cumsum(entered) - 1
    _, first_stay = np.unique(cells[entered], axis=0, return_index=True)
    fresh = np.zeros(int(entered.sum()), bool)
    fresh[first_stay] = True
    return float(steps.sum()), float(steps[fresh[stay[1:]]].sum())


def longest_stay(t, xy, radius=STUCK_RADIUS_M):
    """Longest time between a sample and the last one after it with every
    sample in between within ``radius`` of it."""
    n, best = len(t), 0.0
    for a in range(n - 1):
        if t[-1] - t[a] <= best:
            break
        k, block = a + 1, 32
        while k < n:
            out = np.hypot(*(xy[k : k + block] - xy[a]).T) > radius
            if out.any():
                k += int(out.argmax())
                break
            k, block = k + block, block * 2
        best = max(best, float(t[min(k, n) - 1] - t[a]))
    return best


def direction_flips(forward):
    """Sign changes of the forward speed over the samples where it is at
    least FLIP_MPS."""
    signs = np.sign(forward[np.abs(forward) >= FLIP_MPS])
    return int((signs[1:] != signs[:-1]).sum())


def motion(track):
    """Motion metrics of one robot's time-sorted ``(t, x, y, z, yaw)`` track."""
    t, xy, z, yaw = track[:, 0], track[:, 1:3], track[:, 3], track[:, 4]
    duration = float(t[-1] - t[0]) if len(t) else 0.0
    v = window_velocity(t, xy)
    speed = np.hypot(v[:, 0], v[:, 1])
    forward = v[:, 0] * np.cos(yaw) + v[:, 1] * np.sin(yaw)
    dt = np.r_[np.diff(t), 0.0]
    known = (dt <= MAX_GAP_S) & np.isfinite(speed)
    dt = np.where(known, dt, 0.0)
    speed, forward = np.nan_to_num(speed), np.nan_to_num(forward)
    moving = dt * (speed >= MOVING_MPS)
    travelling = dt * (np.abs(forward) >= MOVING_MPS)
    distance, onto_new = new_ground(xy) if len(t) > 1 else (0.0, 0.0)

    def pct(part, whole):
        return round(100 * part / whole, 1) if whole > 0 else None

    return {
        "samples": int(len(t)),
        "duration_s": round(duration, 1),
        "distance_m": round(distance, 1),
        "moving_pct": pct(moving.sum(), dt.sum()),
        "mean_moving_mps": (
            round(float((moving * speed).sum() / moving.sum()), 2)
            if moving.sum() > 0
            else None
        ),
        "fast_pct": pct((moving * (speed >= FAST_MPS)).sum(), moving.sum()),
        "reverse_pct": pct((travelling * (forward < 0)).sum(), travelling.sum()),
        "flips_per_min": (
            round(direction_flips(forward[known]) / duration * 60, 1)
            if duration > 0
            else None
        ),
        "new_ground_pct": pct(onto_new, distance),
        "longest_stay_s": round(longest_stay(t, xy), 1),
        "min_z": round(float(z.min()), 2) if len(t) else None,
    }


# ----------------------------------------------------------------------- input


def read_tracks(run: Path):
    """``(tracks, source, clock, origin, excluded)``: robot -> time-sorted
    ``(t, x, y, z, yaw)`` array with t from the scoring origin, and that
    origin. A sim_trial run starts at its exploration start in ``start.json``
    (``exploration_start_sim_s``, after drone take-off; runs from before that
    field have only ``sim_s``, the parked fleet's clock just before the GUI
    start), both on the recorder's simulated clock; samples before it are
    dropped. A legacy run starts at its first gt row (cmdrec started right
    after Explore)."""
    tracks, excluded = {}, []
    trajectory = next(
        (
            p
            for p in (run / "recorder" / "trajectory.csv", run / "trajectory.csv")
            if p.exists()
        ),
        None,
    )
    if trajectory is not None:
        source, clock = str(trajectory.relative_to(run)), "sim"
        start_path = run / "start.json"
        if not start_path.exists():
            raise FileNotFoundError(
                f"{run}: {source} without start.json, no exploration start"
            )
        start = json.loads(start_path.read_text())
        origin = next(
            key for key in ("exploration_start_sim_s", "sim_s") if key in start
        )
        t0 = float(start[origin])
        origin = f"start.json {origin}"
        drones = set(start.get("drones") or ())
        rows, _ = read_trajectory(trajectory)
        for sim_s, robot, x, y, z, yaw, _, _ in rows:
            if robot in drones:
                continue
            tracks.setdefault(robot, []).append((sim_s, x, y, z, yaw))
        excluded = sorted(drones & {row[1] for row in rows})
    elif (run / "cmd.jsonl").exists():
        source, clock, origin, t0 = "cmd.jsonl", "wall", "first sample", None
        rows = tracks.setdefault("robot_0", [])
        with (run / "cmd.jsonl").open() as stream:
            for line in stream:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if isinstance(r, dict) and r.get("k") == "gt":
                    rows.append((r["w"], r["x"], r["y"], r["z"], r["yaw"]))
    else:
        raise FileNotFoundError(f"{run}: no recorder/trajectory.csv or cmd.jsonl")
    arrays = {
        robot: np.array(sorted(rows), dtype=float).reshape(-1, 5)
        for robot, rows in sorted(tracks.items())
        if rows
    }
    if t0 is None and arrays:
        t0 = min(a[0, 0] for a in arrays.values())
    for a in arrays.values():
        a[:, 0] -= t0
    arrays = {r: a[a[:, 0] >= 0] for r, a in arrays.items()}
    arrays = {r: a for r, a in arrays.items() if len(a)}
    if not arrays:
        raise ValueError(f"{run}: no ground-robot samples in {source} from {origin}")
    return arrays, source, clock, origin, excluded


def first_minutes(tracks, minutes):
    """The samples of the first ``minutes`` minutes from the origin (all when
    None)."""
    if minutes is None:
        return tracks
    kept = {r: a[a[:, 0] <= minutes * 60.0] for r, a in tracks.items()}
    return {r: a for r, a in kept.items() if len(a)}


# ---------------------------------------------------------------------- report


def score_run(run: Path, floor, range_m, minutes=None):
    tracks, source, clock, origin, excluded = read_tracks(run)
    tracks = first_minutes(tracks, minutes)
    samples = np.concatenate([a[:, :3] for a in tracks.values()])
    samples = samples[np.argsort(samples[:, 0], kind="stable")]
    duration = float(samples[-1, 0])
    times, counts, _ = explore(samples, floor, range_m)
    total = int(floor.sum())
    return {
        "run": str(run),
        "source": source,
        "clock": clock,
        "origin": origin,
        "excluded_drones": excluded,
        "duration_s": round(duration, 1),
        "coverage_pct": round(100 * counts[-1] / total, 2),
        "coverage_m2": round(counts[-1] * RES**2, 1),
        "coverage_by_minute_pct": [
            round(100 * c / total, 2) for c in minute_marks(times, counts, duration)
        ],
        "robots": {robot: motion(track) for robot, track in tracks.items()},
    }


COLUMNS = [
    ("distance_m", "dist_m", "{:.0f}"),
    ("moving_pct", "moving%", "{:.0f}"),
    ("mean_moving_mps", "v_mov", "{:.2f}"),
    ("fast_pct", ">=1.4%", "{:.0f}"),
    ("reverse_pct", "rev%", "{:.0f}"),
    ("flips_per_min", "flips/min", "{:.1f}"),
    ("new_ground_pct", "new%", "{:.0f}"),
    ("longest_stay_s", "stay_s", "{:.0f}"),
    ("min_z", "min_z", "{:.2f}"),
]


def format_run(result) -> str:
    name = Path(result["run"]).name
    lines = [
        f"{name}: coverage {result['coverage_pct']:.2f} % "
        f"({result['coverage_m2']:.0f} m^2) over {result['duration_s']:.0f} s "
        f"({result['source']}, {result['clock']} clock from {result['origin']})"
        + (
            f", drones excluded: {', '.join(result['excluded_drones'])}"
            if result["excluded_drones"]
            else ""
        ),
        "  by minute %: "
        + " ".join(
            f"{m}:{c:.2f}" for m, c in enumerate(result["coverage_by_minute_pct"])
        ),
        "  " + f"{'robot':<10}" + "".join(f"{h:>10}" for _, h, _ in COLUMNS),
    ]
    for robot, m in result["robots"].items():
        cells = [
            "-" if m[key] is None else fmt.format(m[key]) for key, _, fmt in COLUMNS
        ]
        lines.append("  " + f"{robot:<10}" + "".join(f"{c:>10}" for c in cells))
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("runs", nargs="+", type=Path, metavar="RUN_DIR")
    ap.add_argument("--mesh", help=f"{MESH_NAME} or its directory")
    ap.add_argument("--range", type=float, default=10.0, help="sight range (m)")
    ap.add_argument("--minutes", type=float, help="score only the first N minutes")
    ap.add_argument("--json", type=Path, metavar="OUT", help="write the results")
    a = ap.parse_args(argv)
    mesh = resolve_mesh(a.mesh)
    if not mesh.is_file():
        ap.error(f"no mesh at {mesh}; pass --mesh or set {MESH_ENV}")
    try:
        _, reach = ground_truth(mesh)
    except ImportError as error:
        ap.error(f"building the ground truth needs trimesh and scipy: {error}")
    floor = reach.any(2)
    reachable = float(floor.sum() * RES**2)
    print(f"reachable floor: {reachable:.0f} m^2, range {a.range:g} m")
    results = []
    for run in a.runs:
        result = score_run(run, floor, a.range, a.minutes)
        results.append(result)
        print(format_run(result))
    if a.json:
        report = {
            "mesh": str(mesh),
            "model": MODEL,
            "range_m": a.range,
            "minutes": a.minutes,
            "reachable_m2": round(reachable, 1),
            "runs": results,
        }
        a.json.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
