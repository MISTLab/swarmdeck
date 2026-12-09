#!/usr/bin/env python3
"""Ground-truth exploration score of DARPA SubT Finals prize-round world 01 runs.

usage: python3 tools/subt_ground_score.py RUN_DIR... [--mesh PATH] [--range 10]
       [--minutes N] [--json OUT]

Each run is read from ``RUN_DIR/recorder/trajectory.csv`` (or the copy
``tools/sim_trial.py`` leaves in ``RUN_DIR/trajectory.csv``): world ground
truth of every robot on the simulated clock, which needs ``RUN_DIR/start.json``:
time starts at its exploration start (``exploration_start_sim_s``, else
``sim_s``) and its ``drones`` are the robots that fly. The exploration ends
at ``RUN_DIR/end.json``'s ``sim_s`` (the Home phase after it is scored
apart); ``--minutes N`` keeps the first N minutes, so runs of different
lengths compare over the same window. A legacy single-robot run without a
trajectory is read from the ``gt`` rows of ``RUN_DIR/cmd.jsonl`` (robot_0,
about 1.7 Hz, on the **wall** clock ``w``), starting at its first row.

Coverage (headline: the union of every robot, drones included; the union of
the ground robots is reported too): the fraction of the world's reachable
floor seen within ``--range`` metres line of sight. Ground truth comes from
the collision mesh, rasterised into 0.5 m columns (a vertical ray through
every cell centre, done by binning triangles): floor = upward surface (normal
z > 0.7) with >= 1 m headroom, kept only where 4-connected to the start
(-14.5, 0) with <= 0.3 m steps and not crossed by a steep surface. A pose sees
a floor cell when every cell sampled on the straight segment between their
centres, its own included, is reachable floor. The world has no cell with two
reachable levels, so line of sight is planar and z is not used: a drone sees
the floor from the point on the ground under it, by the same rule.

Per robot:
- coverage: the floor it saw (cover%), the floor it saw before any other
  robot (first%, its contribution: these add up to the union) and the share
  of its own coverage that another robot had seen before it (seen%);
- motion, from ground-truth differencing: distance, moving share (speed >=
  0.1 m/s), mean speed while moving, share of moving time at >= 1.4 m/s,
  reverse share (velocity against the yaw heading), direction flips per
  minute, share of distance driven onto 2 m cells not visited before, the
  longest stay within 0.5 m of one spot, and the minimum z;
- stall seconds: the time covered by stays of at least 30 s within 0.5 m,
  each listed with its place (a ground robot waiting its turn to leave the
  hangar counts: it starts at 0 s at its start pose);
- tips (ground robots): the times its ground-truth tilt, the larger of
  |roll| and |pitch|, reached 25 degrees; samples within 2 s are one tip;
- blocked seconds (ground robots): the time, after it first got 1 m from its
  start, that it stood (< 0.05 m/s) within 3 m of another robot, by robot;
- the adapter's peer stops, when ``RUN_DIR/logs/*-sim-1.log`` is there: the
  routes it cancelled as a peer yield or a departure-priority wait.

Duplicate exploration, for each ordered pair (A, B): the metres A drove
within 3 m of where B had been more than 30 s earlier (A = B: its own path
again). The hangar and the first tunnel, which every robot has to drive, do
not count: SHARED_STEM is the box x < 19.5, -8.5 <= y < 5.5, from the hangar's
back wall to the first junction (the cross tunnel at x = 20).

Home phase (``RUN_DIR/home.json``, written by ``tools/sim_trial.py --home``),
per robot from the Return Home command to the phase's end: whether it ended
within 1.0 m of where the recording first saw it (its start pose; a drone also
within 0.2 m of its pad's height: landed), the time until it got there for
good, against a bound that grows with its trail distance home (30 s to set
off plus the trail at 0.5 m/s, a third of the robots' cruise), the distance
it drove against the straight line and that trail distance (the shortest way
back along its own track at the command, track points within 2 m joined;
the ratio of the two is the path ratio), its blocked seconds (until its
navigation ended: a robot parked in its slot is not blocked) and peer stops,
the navigation status it ended with and when it reported it, and, if it did
not arrive, the navigation failure its adapter last reported
(``RUN_DIR/robot_states.jsonl``). 1.0 m is half the 2 m between hangar
slots: a robot within it is in its own slot, nearer to it than to any
other. The robot's own belief is reported beside the ground truth: how far
it believed it ended from its Home goal (the home keyframe as its map then
placed it), and how far that keyframe lay from the true start pose.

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
import heapq
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import NamedTuple

import numpy as np

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from tools.sim_trial import metrics, read_trajectory  # noqa: E402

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

# Fleet. The operator's target is half the reachable floor in 20 minutes.
TARGET_PCT = 50.0
STALL_S = 30.0  # a stay within STUCK_RADIUS_M at least this long is a stall
TIP_DEG, TIP_GAP_S = 25.0, 2.0  # the tilt safety limit; one tip per burst
NEAR_M = 3.0  # near another robot, or near where it has been
EARLIER_S = 30.0  # ...this long before: following closer is driving together
STOPPED_MPS = 0.05
LEFT_START_M = 1.0
# The hangar and the first tunnel, which every robot has to drive, as
# (x0, x1, y0, y1): from behind the hangar's back wall (x = -20) to just
# short of the first junction (the cross tunnel at x = 20), across the
# hangar (y +-5.5) and the tunnel's bend to y = -8 before the junction.
SHARED_STEM = (-21.0, 19.5, -8.5, 5.5)
# Home phase. HOME_M is half the hangar's 2 m slot pitch.
HOME_M = 1.0
LANDED_M = 0.2
TRAIL_SPACING_M, TRAIL_LINK_M = 1.0, 2.0
# A robot is home in time within HOME_START_S plus its trail distance at
# HOME_SPEED_MPS (the ground robots cruise at 1.5 m/s).
HOME_START_S, HOME_SPEED_MPS = 30.0, 0.5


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


def first_seen(samples, floor, range_m):
    """When each floor cell was first seen from the time-sorted ``(t, x, y)``
    samples (inf: never). A pose off the floor sees nothing."""
    ny, nx = floor.shape
    rays = view_rays(range_m)
    seen = np.full(floor.shape, np.inf)
    visited = set()
    for t, x, y in samples:
        i, j = cell_of(x, y)
        if (i, j) not in visited and 0 <= i < nx and 0 <= j < ny:
            visited.add((i, j))
            rj, ri = visible(floor, i, j, rays)
            seen[rj, ri] = np.minimum(seen[rj, ri], t)
    return seen


def minute_marks(seen, duration_s):
    """The cells seen (``first_seen`` times) by each whole minute from 0 to
    the end."""
    marks = np.arange(0, math.floor((duration_s + MINUTE_SLACK_S) / 60) + 1) * 60.0
    times = np.sort(seen[np.isfinite(seen)])
    return [int(n) for n in np.searchsorted(times, marks, side="right")]


def coverage_shares(seen):
    """Per robot, from every robot's ``first_seen`` times: the cells it saw
    (``cells``), those it saw before every other robot (``first``; a tie goes
    to the first name, so these add up to the union) and those another robot
    had seen before it (``already_seen``)."""
    robots = sorted(seen)
    stack = np.stack([seen[robot] for robot in robots])
    first = stack.argmin(0)
    shares = {}
    for k, robot in enumerate(robots):
        own = np.isfinite(stack[k])
        others = np.delete(stack, k, axis=0)
        earlier = others.min(0) < stack[k] if len(others) else np.zeros_like(own)
        shares[robot] = {
            "cells": int(own.sum()),
            "first": int((own & (first == k)).sum()),
            "already_seen": int((own & earlier).sum()),
        }
    return shares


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


# ----------------------------------------------------------------------- fleet


def stall_intervals(t, xy, radius=STUCK_RADIUS_M, min_s=STALL_S):
    """Merged ``(start, end)`` times covered by stays of at least ``min_s``:
    a sample and the samples after it up to the first one farther than
    ``radius`` from it."""
    n, spans = len(t), []
    for a in range(n):
        if t[-1] - t[a] < min_s:
            break
        k, block = a + 1, 32
        while k < n:
            out = np.hypot(*(xy[k : k + block] - xy[a]).T) > radius
            if out.any():
                k += int(out.argmax())
                break
            k, block = k + block, block * 2
        end = float(t[min(k, n) - 1])
        if end - t[a] >= min_s:
            if spans and t[a] <= spans[-1][1]:
                spans[-1][1] = max(spans[-1][1], end)
            else:
                spans.append([float(t[a]), end])
    return [tuple(s) for s in spans]


def tips(track):
    """``(t, x, y, peak degrees)`` of each time the track's tilt, the larger
    of |roll| and |pitch|, reached TIP_DEG; samples within TIP_GAP_S of the
    last one are the same tip. A track without roll and pitch has none."""
    tilt = np.degrees(np.fmax(np.abs(track[:, 5]), np.abs(track[:, 6])))
    events = []
    for k in np.flatnonzero(np.nan_to_num(tilt) >= TIP_DEG):
        t = float(track[k, 0])
        if events and t - events[-1][4] <= TIP_GAP_S:
            events[-1][3] = max(events[-1][3], float(tilt[k]))
            events[-1][4] = t
        else:
            events.append(
                [t, float(track[k, 1]), float(track[k, 2]), float(tilt[k]), t]
            )
    return [tuple(event[:4]) for event in events]


def cells_of(xy):
    """``(i, j, inside)`` of the raster cells holding the points."""
    i = np.floor((xy[:, 0] - X0) / RES).astype(int)
    j = np.floor((xy[:, 1] - Y0) / RES).astype(int)
    return i, j, (i >= 0) & (i < NX) & (j >= 0) & (j < NY)


def in_stem(xy):
    x0, x1, y0, y1 = SHARED_STEM
    return (xy[:, 0] >= x0) & (xy[:, 0] < x1) & (xy[:, 1] >= y0) & (xy[:, 1] < y1)


def earliest_near(track, radius=NEAR_M):
    """(NY, NX): the earliest time the track was in a cell within ``radius``
    of each raster cell (inf: never)."""
    i, j, inside = cells_of(track[:, 1:3])
    at = np.full((NY, NX), np.inf)
    np.minimum.at(at, (j[inside], i[inside]), track[inside, 0])
    near = np.full_like(at, np.inf)
    r = int(np.ceil(radius / RES))
    for dj in range(-r, r + 1):
        for di in range(-r, r + 1):
            if (di * di + dj * dj) * RES**2 > radius**2:
                continue
            source = at[max(0, -dj) : NY - max(0, dj), max(0, -di) : NX - max(0, di)]
            target = near[max(0, dj) : NY - max(0, -dj), max(0, di) : NX - max(0, -di)]
            np.minimum(target, source, out=target)
    return near


def redriven_m(track, near):
    """The metres of ``track`` driven outside SHARED_STEM onto cells that
    ``near`` (a track's ``earliest_near``) reached more than EARLIER_S
    earlier."""
    if len(track) < 2:
        return 0.0
    t, xy = track[1:, 0], track[1:, 1:3]
    step = np.hypot(*np.diff(track[:, 1:3], axis=0).T)
    i, j, inside = cells_of(xy)
    counted = inside & (np.diff(track[:, 0]) <= MAX_GAP_S) & ~in_stem(xy)
    again = np.zeros(len(step), bool)
    again[counted] = near[j[counted], i[counted]] <= t[counted] - EARLIER_S
    return float(step[again].sum())


def left_start_s(track):
    """When the track first got LEFT_START_M from its first sample (None:
    never)."""
    away = np.hypot(*(track[:, 1:3] - track[0, 1:3]).T) > LEFT_START_M
    return float(track[away.argmax(), 0]) if away.any() else None


def stopped_near(track, others, since):
    """``(seconds, {robot: seconds})``: the time from ``since`` that the
    track stood (< STOPPED_MPS) within NEAR_M of any other robot, and of each
    (positions at the same time; a robot is near only while it is recorded).
    ``since`` None (it never left its start) counts nothing."""
    if since is None:
        return 0.0, {}
    t, xy = track[:, 0], track[:, 1:3]
    speed = np.hypot(*window_velocity(t, xy).T)
    dt = np.r_[np.diff(t), 0.0]
    stood = (dt <= MAX_GAP_S) & (np.nan_to_num(speed, nan=np.inf) < STOPPED_MPS)
    stood &= t >= since
    anyone, by = np.zeros(len(t), bool), {}
    for robot, other in others.items():
        ot = other[:, 0]
        gap = np.hypot(
            np.interp(t, ot, other[:, 1]) - xy[:, 0],
            np.interp(t, ot, other[:, 2]) - xy[:, 1],
        )
        near = (gap <= NEAR_M) & (t >= ot[0]) & (t <= ot[-1])
        anyone |= near
        seconds = float(dt[stood & near].sum())
        if seconds:
            by[robot] = round(seconds, 1)
    return float(dt[stood & anyone].sum()), by


def adapter_peer_stops(run: Path, clock_pairs, t0, begin, end):
    """Per robot, the routes its adapter cancelled as a peer yield or a
    departure-priority wait between ``begin`` and ``end`` (s from the
    origin ``t0``), from ``RUN_DIR/logs/*-sim-1.log``; None without the log
    or the recorder's clock."""
    logs = sorted((run / "logs").glob("*-sim-1.log"))
    if not logs or not clock_pairs:
        return None
    to_sim = metrics.wall_to_sim(clock_pairs)
    timed = []
    for log in logs:
        for line in log.read_text(errors="replace").splitlines():
            if "cancelling the route as" not in line:
                continue
            wall = metrics.log_wall_s(line)
            if wall is not None and begin <= to_sim(wall) - t0 <= end:
                timed.append((wall, line))
    return metrics.adapter_events(timed)


def fleet_robot(robot, track, others, is_drone, share, total, peer_stops):
    """One robot's row: motion, coverage shares, stalls, tips, blocking."""
    t, xy = track[:, 0], track[:, 1:3]
    row = motion(track)
    stalls = stall_intervals(t, xy)
    left = left_start_s(track)
    row.update(
        kind="drone" if is_drone else "ground",
        coverage_pct=round(100 * share["cells"] / total, 2),
        first_seen_pct=round(100 * share["first"] / total, 2),
        already_seen_pct=(
            round(100 * share["already_seen"] / share["cells"], 1)
            if share["cells"]
            else None
        ),
        left_start_s=None if left is None else round(left, 1),
        stall_s=round(sum(b - a for a, b in stalls), 1),
        stalls=[
            {
                "start_s": round(a, 1),
                "end_s": round(b, 1),
                "x": round(float(xy[np.searchsorted(t, a), 0]), 1),
                "y": round(float(xy[np.searchsorted(t, a), 1]), 1),
            }
            for a, b in stalls
        ],
    )
    if is_drone:
        row.update(tips=None, tip_events=[], blocked_s=None, blocked_by_s={})
    else:
        events = tips(track)
        blocked, by = stopped_near(track, others, left)
        row.update(
            tips=len(events),
            tip_events=[
                {
                    "t_s": round(s, 1),
                    "x": round(x, 1),
                    "y": round(y, 1),
                    "deg": round(d),
                }
                for s, x, y, d in events
            ],
            blocked_s=round(blocked, 1),
            blocked_by_s=by,
        )
    if peer_stops is None:
        row.update(yields=None, priority_waits=None)
    else:
        counts = peer_stops.get(robot, {})
        row.update(
            yields=counts.get("yields", 0),
            priority_waits=counts.get("priority_waits", 0),
        )
    return row


# ------------------------------------------------------------------------ home


def trail_distance(xy, spacing=TRAIL_SPACING_M, link_m=TRAIL_LINK_M):
    """The shortest way from the track's last point back to its first along
    the track itself: its points every ``spacing`` m, each joined to the next
    and to every other point within ``link_m`` (a loop is not driven twice)."""
    keep = [0]
    for k in range(1, len(xy)):
        if math.dist(xy[k], xy[keep[-1]]) >= spacing:
            keep.append(k)
    if keep[-1] != len(xy) - 1:
        keep.append(len(xy) - 1)
    points = np.asarray(xy, dtype=float)[keep]
    n = len(points)
    gaps = np.hypot(*(points[:, None, :] - points[None, :, :]).transpose(2, 0, 1))
    linked = gaps <= link_m
    index = np.arange(n - 1)
    linked[index, index + 1] = linked[index + 1, index] = True
    best = np.full(n, np.inf)
    best[n - 1] = 0.0
    queue = [(0.0, n - 1)]
    while queue:
        d, a = heapq.heappop(queue)
        if a == 0:
            return float(d)
        if d > best[a]:
            continue
        for b in np.flatnonzero(linked[a]):
            nd = d + gaps[a, b]
            if nd < best[b]:
                best[b] = nd
                heapq.heappush(queue, (float(nd), int(b)))
    return float(best[0])


def states_until(run: Path, sim_s):
    """Each robot's ``robot_states.jsonl`` records up to ``sim_s``, in order."""
    states = {}
    path = run / "robot_states.jsonl"
    if not path.exists():
        return states
    with path.open() as stream:
        for line in stream:
            try:
                record = json.loads(line)
                if float(record["sim_s"]) <= sim_s:
                    states.setdefault(record["robot_id"], []).append(record)
            except (ValueError, KeyError, TypeError):
                continue
    return states


def home_failure(state):
    """Why a robot is not home, from its last fleet state."""
    if not state:
        return "no state recorded"
    flight = (state.get("flight") or {}).get("state")
    status = f"nav_status {state.get('nav_status')}" + (
        f", flight {flight}" if flight else ""
    )
    reason = state.get("nav_failure_reason")
    return f"{reason} ({status})" if reason else status


def reported(states, begin_sim):
    """``(status, seconds)``: the ``nav_status`` a robot's Home ended with and
    the time from the command (``begin_sim``) until it last changed to that,
    from its ``states`` up to the phase's end; seconds is None unless the
    navigation ended (succeeded or failed)."""
    during = [s for s in states if float(s["sim_s"]) >= begin_sim]
    if not during:
        return None, None
    status = during[-1].get("nav_status")
    since = during[-1]
    for state in reversed(during):
        if state.get("nav_status") != status:
            break
        since = state
    ended = status in ("succeeded", "failed")
    return status, round(float(since["sim_s"]) - begin_sim, 1) if ended else None


def belief(state, truth):
    """Where a robot believed it was when the phase ended, from its last
    fleet ``state``, against its ground-truth pose ``truth`` (x, y, yaw from
    its start pose) at that state's time: ``belief_end_m``, how far it
    believed it stood from its Home goal, the home keyframe as its map then
    placed it (``live_mapping.home.T_navigation_home``; its start pose in
    its own odometry frame while it has no map); ``odometry_end_m``, how far
    from that start pose (``home_pose`` through ``navigation_transform``,
    the frame its ``pose`` is reported in); and ``keyframe_error_m``, how far
    from the true start pose that keyframe lay: the robot's own offset to it,
    carried from its believed pose to its true one. None where the state
    lacks the fields."""
    result = {"belief_end_m": None, "odometry_end_m": None, "keyframe_error_m": None}
    try:
        pose, frame = state["pose"], state["navigation_transform"]
        px, py, pyaw = float(pose["x"]), float(pose["y"]), float(pose["yaw"])
        fx, fy, fyaw = float(frame["x"]), float(frame["y"]), float(frame["yaw"])
    except (KeyError, TypeError, ValueError):
        return result
    c, s = math.cos(fyaw), math.sin(fyaw)

    def placed(x, y):  # navigation frame -> the frame of ``pose``
        return fx + c * x - s * y, fy + s * x + c * y

    home = state.get("home_pose") or {}
    if "x" in home and "y" in home:
        hx, hy = placed(float(home["x"]), float(home["y"]))
        result["odometry_end_m"] = round(math.hypot(px - hx, py - hy), 2)
        result["belief_end_m"] = result["odometry_end_m"]
    try:
        keyframe = state["live_mapping"]["home"]["T_navigation_home"]
        kx, ky = placed(float(keyframe[0][3]), float(keyframe[1][3]))
    except (KeyError, TypeError, ValueError, IndexError):
        return result
    result["belief_end_m"] = round(math.hypot(px - kx, py - ky), 2)
    turn = truth[2] - pyaw
    ct, st = math.cos(turn), math.sin(turn)
    dx, dy = kx - px, ky - py
    result["keyframe_error_m"] = round(
        math.hypot(truth[0] + ct * dx - st * dy, truth[1] + st * dx + ct * dy), 2
    )
    return result


def score_home(run: Path, recording):
    """The Home phase of a run, per robot, or None without ``home.json``."""
    path = run / "home.json"
    if not path.exists():
        return None
    phase = json.loads(path.read_text())
    begin = float(phase["command_sim_s"]) - recording.t0
    end = float(phase["end_sim_s"]) - recording.t0
    # Up to a second before the end: the phase ends with a stop to the robots
    # still away, which is not their report.
    states = states_until(run, float(phase["end_sim_s"]) - 1.0)
    peer_stops = adapter_peer_stops(
        run, recording.clock_pairs, recording.t0, begin, end
    )
    during = {
        robot: track[(track[:, 0] >= begin) & (track[:, 0] <= end)]
        for robot, track in recording.tracks.items()
    }
    during = {robot: track for robot, track in during.items() if len(track)}
    robots = {}
    for robot, track in during.items():
        hx, hy, hz = recording.home[robot]
        full = recording.tracks[robot]
        before = full[full[:, 0] <= begin]
        if robot in recording.approach:
            before = np.vstack([recording.approach[robot], before])
        if not len(before):
            before = track[:1]
        gap = np.hypot(track[:, 1] - hx, track[:, 2] - hy)
        home = gap <= HOME_M
        if robot in recording.drones:
            home &= track[:, 3] <= hz + LANDED_M
        reached = bool(home[-1])
        arrived = (
            float(track[len(home) - int(np.argmax(~home[::-1])), 0])
            if reached and not home.all()
            else float(track[0, 0])
        )
        others = {peer: other for peer, other in during.items() if peer != robot}
        counts = None if peer_stops is None else peer_stops.get(robot, {})
        history = states.get(robot) or []
        status, reported_s = reported(history, float(phase["command_sim_s"]))
        # The truth beside a state is the truth at that state's time: a robot
        # turning 88 m out read 23 m of keyframe error from a second's lag.
        last = history[-1] if history else {}
        stamp = float(last.get("sim_s", phase["end_sim_s"])) - recording.t0
        at = track[min(int(np.searchsorted(track[:, 0], stamp)), len(track) - 1)]
        # Blocked on the way only: a robot whose navigation has ended is
        # parked, in a hangar slot 2 m from its neighbour's.
        on_the_way = (
            track if reported_s is None else track[track[:, 0] <= begin + reported_s]
        )
        blocked, by = (
            stopped_near(on_the_way, others, begin) if len(on_the_way) else (0.0, {})
        )
        time_s = round(arrived - begin, 1) if reached else None
        driven = float(np.hypot(*np.diff(track[:, 1:3], axis=0).T).sum())
        trail = trail_distance(before[:, 1:3])
        bound = HOME_START_S + trail / HOME_SPEED_MPS
        robots[robot] = {
            "kind": "drone" if robot in recording.drones else "ground",
            "reached": reached,
            "time_s": time_s,
            "bound_s": round(bound, 1),
            "in_time": reached and time_s <= bound,
            "end_distance_m": round(float(gap[-1]), 2),
            **belief(last, (at[1] - hx, at[2] - hy, at[4])),
            "driven_m": round(driven, 1),
            "straight_m": round(math.dist(before[-1, 1:3], (hx, hy)), 1),
            "trail_m": round(trail, 1),
            "path_ratio": round(driven / trail, 2) if trail >= 1.0 else None,
            "blocked_s": round(blocked, 1),
            "blocked_by_s": by,
            "yields": None if counts is None else counts.get("yields", 0),
            "reported": status,
            "reported_s": reported_s,
            "failure": (
                None if reached else home_failure(history[-1] if history else None)
            ),
        }
    return {
        "command_s": round(begin, 1),
        "duration_s": round(end - begin, 1),
        "timeout_s": phase.get("timeout_s"),
        "ended": phase.get("ended"),
        "reached": sum(row["reached"] for row in robots.values()),
        "in_time": sum(row["in_time"] for row in robots.values()),
        "robots": robots,
    }


# ----------------------------------------------------------------------- input


class Recording(NamedTuple):
    """A run's ground truth. ``tracks``: robot -> time-sorted ``(t, x, y, z,
    yaw, roll, pitch)`` (roll and pitch NaN where not recorded), t from the
    scoring origin ``t0`` on the recording's ``clock``; ``drones``: the robots
    that fly; ``home``: robot -> ``(x, y, z)`` of its first recorded sample
    (parked, before any take-off); ``end_s``: the exploration's end from the
    origin (``end.json``), None when unknown; ``clock_pairs``: the recorder's
    ``(wall_s, sim_s)``; ``approach``: robot -> its samples before the
    origin (a drive-in; t negative), which the Home phase's trail starts
    with."""

    tracks: dict
    source: str
    clock: str
    origin: str
    drones: list
    home: dict
    t0: float
    end_s: float | None
    clock_pairs: list
    approach: dict = {}


def read_tracks(run: Path) -> Recording:
    """A run's ``Recording``. A sim_trial run starts at its exploration start
    in ``start.json`` (``exploration_start_sim_s``, after drone take-off; runs
    from before that field have only ``sim_s``, the parked fleet's clock just
    before the GUI start), both on the recorder's simulated clock; samples
    before it are dropped. A legacy run starts at its first gt row (cmdrec
    started right after Explore)."""
    tracks, drones, pairs, end_s = {}, [], [], None
    trajectory = next(
        (
            p
            for p in (run / "recorder" / "trajectory.csv", run / "trajectory.csv")
            if p.exists()
        ),
        None,
    )
    nan = float("nan")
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
        rows, pairs = read_trajectory(trajectory)
        for sim_s, robot, x, y, z, yaw, roll, pitch in rows:
            tracks.setdefault(robot, []).append(
                (
                    sim_s,
                    x,
                    y,
                    z,
                    yaw,
                    nan if roll is None else roll,
                    nan if pitch is None else pitch,
                )
            )
        drones = sorted(set(start.get("drones") or ()) & set(tracks))
        if (run / "end.json").exists():
            end_s = float(json.loads((run / "end.json").read_text())["sim_s"]) - t0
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
                    rows.append((r["w"], r["x"], r["y"], r["z"], r["yaw"], nan, nan))
    else:
        raise FileNotFoundError(f"{run}: no recorder/trajectory.csv or cmd.jsonl")
    arrays = {
        robot: np.array(sorted(rows), dtype=float).reshape(-1, 7)
        for robot, rows in sorted(tracks.items())
        if rows
    }
    home = {robot: tuple(float(v) for v in a[0, 1:4]) for robot, a in arrays.items()}
    if t0 is None and arrays:
        t0 = min(a[0, 0] for a in arrays.values())
    for a in arrays.values():
        a[:, 0] -= t0
    approach = {r: a[a[:, 0] < 0] for r, a in arrays.items()}
    approach = {r: a for r, a in approach.items() if len(a)}
    arrays = {r: a[a[:, 0] >= 0] for r, a in arrays.items()}
    arrays = {r: a for r, a in arrays.items() if len(a)}
    if not arrays:
        raise ValueError(f"{run}: no robot samples in {source} from {origin}")
    drones = [robot for robot in drones if robot in arrays]
    return Recording(
        arrays, source, clock, origin, drones, home, t0, end_s, pairs, approach
    )


def first_minutes(tracks, minutes):
    """The samples of the first ``minutes`` minutes from the origin (all when
    None)."""
    if minutes is None:
        return tracks
    kept = {r: a[a[:, 0] <= minutes * 60.0] for r, a in tracks.items()}
    return {r: a for r, a in kept.items() if len(a)}


# ---------------------------------------------------------------------- report


def score_run(run: Path, floor, range_m, minutes=None):
    recording = read_tracks(run)
    window = [s for s in (minutes and minutes * 60.0, recording.end_s) if s]
    tracks = first_minutes(recording.tracks, min(window) / 60.0 if window else None)
    drones = [robot for robot in recording.drones if robot in tracks]
    duration = float(max(a[-1, 0] for a in tracks.values()))
    total = int(floor.sum())
    seen = {robot: first_seen(a[:, :3], floor, range_m) for robot, a in tracks.items()}
    union = np.minimum.reduce(list(seen.values()))
    on_ground = [seen[robot] for robot in tracks if robot not in drones]
    shares = coverage_shares(seen)
    near = {robot: earliest_near(a) for robot, a in tracks.items()}
    peer_stops = adapter_peer_stops(
        run, recording.clock_pairs, recording.t0, 0.0, duration
    )

    def by_minute(times):
        return [round(100 * n / total, 2) for n in minute_marks(times, duration)]

    result = {
        "run": str(run),
        "source": recording.source,
        "clock": recording.clock,
        "origin": recording.origin,
        "drones": drones,
        "duration_s": round(duration, 1),
        "target_pct": TARGET_PCT,
        "coverage_pct": round(100 * np.isfinite(union).sum() / total, 2),
        "coverage_m2": round(float(np.isfinite(union).sum()) * RES**2, 1),
        "coverage_by_minute_pct": by_minute(union),
        "robots": {
            robot: fleet_robot(
                robot,
                track,
                {peer: other for peer, other in tracks.items() if peer != robot},
                robot in drones,
                shares[robot],
                total,
                peer_stops,
            )
            for robot, track in tracks.items()
        },
        "shared_stem": list(SHARED_STEM),
        "redriven_m": {
            robot: {peer: round(redriven_m(track, near[peer]), 1) for peer in tracks}
            for robot, track in tracks.items()
        },
        "home": score_home(run, recording),
    }
    if drones and on_ground:
        ground = np.minimum.reduce(on_ground)
        result["ground_coverage_pct"] = round(
            100 * np.isfinite(ground).sum() / total, 2
        )
        result["ground_coverage_by_minute_pct"] = by_minute(ground)
    return result


COLUMNS = [
    ("coverage_pct", "cover%", "{:.2f}"),
    ("first_seen_pct", "first%", "{:.2f}"),
    ("already_seen_pct", "seen%", "{:.0f}"),
    ("distance_m", "dist_m", "{:.0f}"),
    ("moving_pct", "moving%", "{:.0f}"),
    ("mean_moving_mps", "v_mov", "{:.2f}"),
    ("fast_pct", ">=1.4%", "{:.0f}"),
    ("reverse_pct", "rev%", "{:.0f}"),
    ("flips_per_min", "flips/m", "{:.1f}"),
    ("new_ground_pct", "new%", "{:.0f}"),
    ("longest_stay_s", "stay_s", "{:.0f}"),
    ("stall_s", "stall_s", "{:.0f}"),
    ("tips", "tips", "{}"),
    ("blocked_s", "blkd_s", "{:.0f}"),
    ("yields", "yields", "{}"),
    ("priority_waits", "waits", "{}"),
    ("min_z", "min_z", "{:.2f}"),
]
HOME_COLUMNS = [
    ("reached", "home", "{}"),
    ("time_s", "time_s", "{:.0f}"),
    ("bound_s", "bound_s", "{:.0f}"),
    ("end_distance_m", "end_m", "{:.2f}"),
    ("belief_end_m", "belief_m", "{:.2f}"),
    ("keyframe_error_m", "keyfr_m", "{:.2f}"),
    ("driven_m", "driven_m", "{:.0f}"),
    ("straight_m", "line_m", "{:.0f}"),
    ("trail_m", "trail_m", "{:.0f}"),
    ("path_ratio", "ratio", "{:.2f}"),
    ("blocked_s", "blkd_s", "{:.0f}"),
    ("yields", "yields", "{}"),
    ("reported", "reported", "{}"),
    ("reported_s", "at_s", "{:.0f}"),
]


def table(rows, columns, width=8):
    """Lines of a per-robot table: ``rows`` is robot -> values."""
    lines = ["  " + f"{'robot':<9}" + "".join(f"{h:>{width}}" for _, h, _ in columns)]
    for robot, values in rows.items():
        cells = [
            "-" if values[key] is None else fmt.format(values[key])
            for key, _, fmt in columns
        ]
        lines.append("  " + f"{robot:<9}" + "".join(f"{c:>{width}}" for c in cells))
    return lines


def matrix(title, values, robots):
    """Lines of a robot-by-robot table of ``values[row].get(column)``."""
    lines = [f"  {title}", "  " + " " * 9 + "".join(f"{r:>9}" for r in robots)]
    for a in robots:
        cells = [values[a].get(b) for b in robots]
        lines.append(
            "  "
            + f"{a:<9}"
            + "".join(f"{'-' if c is None else format(c, '.0f'):>9}" for c in cells)
        )
    return lines


def format_run(result) -> str:
    name = Path(result["run"]).name
    robots = result["robots"]
    ground = result.get("ground_coverage_pct")
    lines = [
        f"{name}: coverage {result['coverage_pct']:.2f} % of the reachable floor "
        f"({result['coverage_m2']:.0f} m^2"
        + (f"; ground robots alone {ground:.2f} %" if ground is not None else "")
        + f"), target {result['target_pct']:g} %, over {result['duration_s']:.0f} s "
        f"({result['source']}, {result['clock']} clock from {result['origin']})"
        + (f", drones: {', '.join(result['drones'])}" if result["drones"] else ""),
        "  by minute %: "
        + " ".join(
            f"{m}:{c:.2f}" for m, c in enumerate(result["coverage_by_minute_pct"])
        ),
    ]
    if ground is not None:
        lines.append(
            "  ground only: "
            + " ".join(
                f"{m}:{c:.2f}"
                for m, c in enumerate(result["ground_coverage_by_minute_pct"])
            )
        )
    lines += table(robots, COLUMNS)
    for robot, row in robots.items():
        for stall in row["stalls"]:
            lines.append(
                f"  stall {robot} {stall['start_s']:.0f}-{stall['end_s']:.0f} s "
                f"at ({stall['x']:.1f}, {stall['y']:.1f})"
            )
        for tip in row["tip_events"]:
            lines.append(
                f"  tip {robot} {tip['t_s']:.0f} s at ({tip['x']:.1f}, "
                f"{tip['y']:.1f}), {tip['deg']} deg"
            )
    if len(robots) > 1:
        lines += matrix(
            f"metres the row robot drove within {NEAR_M:g} m of where the column "
            f"robot had been over {EARLIER_S:g} s earlier (beyond the first tunnel)",
            result["redriven_m"],
            list(robots),
        )
        lines += matrix(
            f"seconds the row robot stood within {NEAR_M:g} m of the column robot",
            {robot: row["blocked_by_s"] for robot, row in robots.items()},
            list(robots),
        )
    home = result["home"]
    if home:
        lines.append(
            f"  Home phase from {home['command_s']:.0f} s: {home['reached']} of "
            f"{len(home['robots'])} home in {home['duration_s']:.0f} s "
            f"(timeout {home['timeout_s']} s, ended: {home['ended']})"
        )
        lines += table(home["robots"], HOME_COLUMNS, width=10)
        lines += [
            f"  not home {robot}: {row['failure']}"
            for robot, row in home["robots"].items()
            if not row["reached"]
        ]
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
