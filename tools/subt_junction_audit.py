#!/usr/bin/env python3
"""Junction audit of DARPA SubT Finals runs: do robots take the branches no
robot has entered yet?

usage: python3 tools/subt_junction_audit.py RUN_DIR... [--mesh PATH]
       [--minutes N] [--ground-only] [--passes] [--json OUT] [--plot PNG]

The tunnel network comes from the ground-truth floor raster of
``tools/subt_ground_score.py`` (0.5 m cells): the floor (holes under 50 m2
filled) is thinned to a one-cell skeleton, and the skeleton is read as a
graph. A **junction** is a point of the skeleton where three or more
**branches** leave; a dead end shorter than 10 m (the score's view range: it
is seen whole from the junction) is not a branch, and junctions joined by
less than 6 m of skeleton (a crossing the thinning split in two) are one.

Every ground-truth sample of a run (``recorder/trajectory.csv``, as the
score reads it) is placed on the skeleton point nearest to it over the floor.
- A branch is **entered** when any robot is on it 8 to 10 m from the junction
  (half-way along a branch shorter than 16 m), from either side: driving a
  tunnel towards a junction enters that junction's branch too.
- A robot **passes** a junction from the moment it comes within 5 m of it
  along the skeleton until it is 8 m into a branch (its exit) or the run
  ends. Coming back later is another pass.
- At each pass the branches of the junction that no robot had entered when
  the pass began are **on offer**; the pass **took one** when its exit is one
  of them.

Per robot and for the fleet: junction passes, passes with a branch on offer,
passes that took one, the branches on offer summed over the passes, and the
branches it was the first robot to enter (from either end).
``--passes`` lists every pass that had a branch on offer and did not take
one (time, place, the branches on offer by the point 8 m into them, and the
exit). Drones enter branches like any robot (ground they fly over counts as
seen); ``--ground-only`` leaves them out. ``--plot`` draws the network.

Requirements: numpy and scipy; the ground truth as for the score.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import sys
from collections import deque
from pathlib import Path
from typing import NamedTuple

import numpy as np

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from tools import subt_ground_score as score  # noqa: E402

RES = score.RES
HOLE_M2 = 50.0  # a hole in the floor smaller than this is a pillar, not a block
MIN_BRANCH_M = 10.0  # a dead end shorter than the view range is no branch
MERGE_M = 6.0  # junctions nearer than a tunnel width are one
ZONE_M = 5.0  # a pass begins this near the junction, along the skeleton
ENTER_M = 8.0  # a branch is entered, and a pass ends, this far into it
GATE_M = 2.0  # ...on the stretch this long from there
OFF_FLOOR_M = 1.5  # a sample farther than this from the floor is not placed

NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


# -------------------------------------------------------------------- skeleton


def fill_holes(floor, max_cells):
    """``floor`` with every enclosed gap of at most ``max_cells`` filled."""
    from scipy import ndimage

    labels, _ = ndimage.label(~floor)
    sizes = np.bincount(labels.ravel())
    small = sizes <= max_cells
    border = np.unique(
        np.concatenate([labels[0], labels[-1], labels[:, 0], labels[:, -1]])
    )
    small[border] = False
    small[0] = False
    return floor | small[labels]


def thin(mask):
    """The Zhang-Suen skeleton of ``mask``: one cell wide, same topology."""
    img = np.pad(mask, 1).astype(np.uint8)
    core = img[1:-1, 1:-1]
    while True:
        changed = False
        for step in (0, 1):
            n, ne, e, se = img[:-2, 1:-1], img[:-2, 2:], img[1:-1, 2:], img[2:, 2:]
            s, sw, w, nw = img[2:, 1:-1], img[2:, :-2], img[1:-1, :-2], img[:-2, :-2]
            ring = [n, ne, e, se, s, sw, w, nw]
            count = sum(r.astype(np.int16) for r in ring)
            turns = sum(
                ((ring[k] == 0) & (ring[(k + 1) % 8] == 1)).astype(np.int16)
                for k in range(8)
            )
            if step == 0:
                side = (n * e * s == 0) & (e * s * w == 0)
            else:
                side = (n * e * w == 0) & (n * s * w == 0)
            kill = (core == 1) & (count >= 2) & (count <= 6) & (turns == 1) & side
            if kill.any():
                core[kill] = 0
                changed = True
        if not changed:
            return core.astype(bool)


def pixel_links(skeleton):
    """cell -> its skeleton neighbours: the 4-neighbours, and a diagonal one
    only where the two do not already share a 4-neighbour (no triangles)."""
    cells = {(int(j), int(i)) for j, i in zip(*np.nonzero(skeleton))}
    links = {}
    for j, i in cells:
        out = []
        for dj, di in NEIGHBOURS:
            other = (j + dj, i + di)
            if other not in cells:
                continue
            if dj and di and ((j + dj, i) in cells or (j, i + di) in cells):
                continue
            out.append(other)
        links[(j, i)] = out
    return links


class Network(NamedTuple):
    """The tunnel graph. ``junctions``: id -> ``(x, y)``; ``branches``: a list
    of ``(junction, edge, end)``, the branch of ``junction`` along ``edge``
    from its ``end`` (0 or 1); ``edges``: id -> ``(a, b, length_m)`` with a, b
    junction ids or None (a dead end); ``edge_of`` and ``arc_of``: per raster
    cell on the floor or within OFF_FLOOR_M of it, the edge it lies on (-1:
    none) and how far along it from the edge's end 0; ``cells``: edge id ->
    its skeleton cells in order."""

    junctions: dict
    branches: list
    edges: dict
    edge_of: np.ndarray
    arc_of: np.ndarray
    cells: dict


def _arcs(path):
    """How far along ``path`` each of its cells lies."""
    steps = [RES * math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(path, path[1:])]
    return np.concatenate([[0.0], np.cumsum(steps)])


def _length(path):
    return float(_arcs(path)[-1])


def trace(links):
    """``(nodes, edges)`` of a skeleton: nodes are its cells with one link or
    more than two (touching ones grouped), edges the chains between them as
    ``[node_a, node_b, cells]``; a closed ring without a node is dropped."""
    special = {c for c, out in links.items() if len(out) != 2}
    group, nodes = {}, []
    for cell in sorted(special):
        if cell in group:
            continue
        members, queue = [], deque([cell])
        group[cell] = len(nodes)
        while queue:
            c = queue.popleft()
            members.append(c)
            for o in links[c]:
                if o in special and o not in group:
                    group[o] = len(nodes)
                    queue.append(o)
        nodes.append(members)
    edges, walked = [], set()
    for cell in sorted(special):
        for first in links[cell]:
            if first in special:
                continue  # inside a node group
            if (cell, first) in walked:
                continue
            path, prev, cur = [cell, first], cell, first
            while cur not in special:
                nxt = next(o for o in links[cur] if o != prev)
                prev, cur = cur, nxt
                path.append(cur)
            walked.add((cell, first))
            walked.add((path[-1], path[-2]))
            edges.append([group[cell], group[path[-1]], path])
    return nodes, edges


def simplify(nodes, edges, min_branch_m=MIN_BRANCH_M, merge_m=MERGE_M):
    """Reduce a traced skeleton to junctions and branches: drop dead ends
    shorter than ``min_branch_m``, join the two edges of a node left with two,
    and merge nodes joined by an edge shorter than ``merge_m``; repeated until
    nothing changes. Returns ``(members, edges)``: node id -> its cells, and
    edges ``[a, b, cells]`` (a dead end keeps its end node, of degree 1)."""
    members = {k: list(cells) for k, cells in enumerate(nodes)}
    edges = [list(e) for e in edges]

    def degree():
        d = {k: 0 for k in members}
        for a, b, _ in edges:
            d[a] += 1
            d[b] += 1
        return d

    while True:
        d = degree()
        # a dead end shorter than the view range, shortest first: one at a time
        # so a junction keeps its longest arm when all are short
        spurs = [
            (_length(path), n)
            for n, (a, b, path) in enumerate(edges)
            if a != b and (d[a] == 1 or d[b] == 1) and _length(path) < min_branch_m
        ]
        if spurs:
            _, n = min(spurs)
            a, b, _ = edges.pop(n)
            for node in (a, b):
                if d[node] == 1:
                    del members[node]
            continue
        loops = [
            n
            for n, (a, b, path) in enumerate(edges)
            if a == b and _length(path) < min_branch_m
        ]
        if loops:
            edges.pop(loops[0])
            continue
        through = next((k for k in members if d[k] == 2), None)
        if through is not None:
            ends = [n for n, e in enumerate(edges) if through in e[:2]]
            if len(ends) == 2:
                (a1, b1, p1), (a2, b2, p2) = edges[ends[0]], edges[ends[1]]
                if b1 != through:
                    a1, b1, p1 = b1, a1, p1[::-1]
                if a2 != through:
                    a2, b2, p2 = b2, a2, p2[::-1]
                bridge = _bridge(members[through], p1[-1], p2[0])
                joined = [a1, b2, p1 + bridge + p2]
                edges = [e for n, e in enumerate(edges) if n not in ends] + [joined]
                del members[through]
                continue
        short = [
            (_length(path), n)
            for n, (a, b, path) in enumerate(edges)
            if a != b and d[a] >= 3 and d[b] >= 3 and _length(path) < merge_m
        ]
        if short:
            _, n = min(short)
            a, b, path = edges.pop(n)
            members[a] = members[a] + path[1:-1] + members[b]
            del members[b]
            for e in edges:
                e[0] = a if e[0] == b else e[0]
                e[1] = a if e[1] == b else e[1]
            continue
        lone = [k for k in members if d[k] == 0]
        if lone:
            for k in lone:
                del members[k]
            continue
        return members, edges


def _bridge(cells, start, goal):
    """The cells strictly between ``start`` and ``goal`` through a node group
    (both are members of it)."""
    if start == goal:
        return []
    inside = set(cells)
    prev, queue = {start: None}, deque([start])
    while queue:
        c = queue.popleft()
        if c == goal:
            break
        for dj, di in NEIGHBOURS:
            o = (c[0] + dj, c[1] + di)
            if o in inside and o not in prev:
                prev[o] = c
                queue.append(o)
    path, c = [], prev.get(goal)
    while c is not None and c != start:
        path.append(c)
        c = prev[c]
    return path[::-1]


def build_network(floor) -> Network:
    """The junctions and branches of a floor raster, and where every floor
    cell lies on them."""
    solid = fill_holes(floor, int(HOLE_M2 / RES**2))
    members, edges = simplify(*trace(pixel_links(thin(solid))))
    junction_ids = {}
    degree = {k: 0 for k in members}
    for a, b, _ in edges:
        degree[a] += 1
        degree[b] += 1
    junctions = {}
    for k in sorted(members):
        if degree[k] >= 3:
            js, is_ = zip(*members[k])
            junction_ids[k] = len(junctions)
            junctions[junction_ids[k]] = (
                score.X0 + (float(np.mean(is_)) + 0.5) * RES,
                score.Y0 + (float(np.mean(js)) + 0.5) * RES,
            )
    out_edges, cells, branches = {}, {}, []
    source = {}  # skeleton cell -> (edge, arc)
    for n, (a, b, path) in enumerate(edges):
        arcs = _arcs(path)
        ja, jb = junction_ids.get(a), junction_ids.get(b)
        out_edges[n] = (ja, jb, float(arcs[-1]))
        cells[n] = path
        for cell, arc in zip(path, arcs):
            source.setdefault(cell, (n, float(arc)))
        # the cells of a merged junction lie at the end of each of its edges
        for node, arc in ((a, 0.0), (b, float(arcs[-1]))):
            for cell in members.get(node, ()):
                source.setdefault(cell, (n, arc))
        if ja is not None:
            branches.append((ja, n, 0))
        if jb is not None:
            branches.append((jb, n, 1))
    edge_of = np.full(floor.shape, -1, int)
    arc_of = np.zeros(floor.shape)
    # every floor cell takes the skeleton cell nearest over the floor
    heap = [(0.0, cell, cell) for cell in source]
    heapq.heapify(heap)
    done = np.zeros(floor.shape, bool)
    ny, nx = floor.shape
    while heap:
        dist, cell, origin = heapq.heappop(heap)
        if done[cell]:
            continue
        done[cell] = True
        edge_of[cell], arc_of[cell] = source[origin]
        for dj, di in NEIGHBOURS:
            j, i = cell[0] + dj, cell[1] + di
            if 0 <= j < ny and 0 <= i < nx and solid[j, i] and not done[j, i]:
                heapq.heappush(heap, (dist + RES * math.hypot(dj, di), (j, i), origin))
    # a sample just off the raster's floor takes the nearest floor cell's place
    from scipy import ndimage

    off, (nj, ni) = ndimage.distance_transform_edt(edge_of < 0, return_indices=True)
    near = off * RES <= OFF_FLOOR_M
    edge_of, arc_of = np.where(near, edge_of[nj, ni], -1), arc_of[nj, ni]
    return Network(junctions, branches, out_edges, edge_of, arc_of, cells)


# ----------------------------------------------------------------------- audit


def branch_depth(network, edge, end, arc):
    """How far ``arc`` (from the edge's end 0) lies into the branch that
    leaves the junction at ``end`` of ``edge``."""
    return arc if end == 0 else network.edges[edge][2] - arc


def thresholds(network, edge):
    """``(zone_m, enter_m)`` of an edge's branches: half-way at most, so the
    two ends of a short edge do not overlap."""
    a, b, length = network.edges[edge]
    half = length / 2 if a is not None and b is not None else length
    return min(ZONE_M, half), min(ENTER_M, half)


def place(network, track):
    """Per sample of a ``(t, x, y, ...)`` track: ``(edge, arc_m)``, edge -1
    where the sample is off the network."""
    ny, nx = network.edge_of.shape
    i = np.floor((track[:, 1] - score.X0) / RES).astype(int)
    j = np.floor((track[:, 2] - score.Y0) / RES).astype(int)
    inside = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
    i, j = np.clip(i, 0, nx - 1), np.clip(j, 0, ny - 1)
    return np.where(inside, network.edge_of[j, i], -1), network.arc_of[j, i]


def audit(network, tracks):
    """``(passes, entered, first)``: the junction passes of ``tracks`` (robot
    -> time-sorted ``(t, x, y, ...)``) in time order, and when and by which
    robot each branch was first entered (inf, None: never). A pass: robot,
    junction, ``t_in``, ``t_out``
    (None when the run ended inside), ``entry`` and ``exit`` branch indices
    (None: began there / none), ``offered`` (the junction's branches no robot
    had entered at ``t_in``) and ``took`` (the exit is one of them)."""
    by_junction = {}
    for index, (junction, _, _) in enumerate(network.branches):
        by_junction.setdefault(junction, []).append(index)
    branch_at = {(edge, end): k for k, (_, edge, end) in enumerate(network.branches)}
    entered = np.full(len(network.branches), np.inf)
    first = [None] * len(network.branches)
    passes = []
    for robot, track in tracks.items():
        edges, arcs = place(network, track)
        current = None  # the pass in progress
        came_by = {}  # junction -> the branch of it the robot was last out on
        for n in np.nonzero(edges >= 0)[0]:
            edge, t = int(edges[n]), float(track[n, 0])
            zone_m, enter_m = thresholds(network, edge)
            zone, out = None, []
            for end in (0, 1):
                k = branch_at.get((edge, end))
                if k is None:
                    continue
                depth = branch_depth(network, edge, end, arcs[n])
                if enter_m <= depth < enter_m + GATE_M and t < entered[k]:
                    entered[k], first[k] = t, robot
                if depth >= enter_m:
                    out.append(k)
                elif depth <= zone_m:
                    zone = network.branches[k][0]
            if current is not None and zone != current["junction"]:
                exits = [
                    k for k in out if network.branches[k][0] == current["junction"]
                ]
                on_it = any(
                    network.branches[k][1] == edge
                    for k in by_junction[current["junction"]]
                )
                if exits or zone is not None or not on_it:
                    current.update(t_out=t, exit=exits[0] if exits else None)
                    current = None
            if current is None and zone is not None:
                current = {
                    "robot": robot,
                    "junction": zone,
                    "t_in": t,
                    "t_out": None,
                    "entry": came_by.get(zone),
                    "exit": None,
                }
                passes.append(current)
            for k in out:
                came_by[network.branches[k][0]] = k
    passes.sort(key=lambda p: (p["t_in"], p["robot"]))
    for p in passes:
        p["offered"] = [k for k in by_junction[p["junction"]] if entered[k] > p["t_in"]]
        p["took"] = p["exit"] in p["offered"]
    return passes, entered, first


def summarise(passes, first, robots):
    rows = {}
    for robot in list(robots) + ["fleet"]:
        own = [p for p in passes if robot == "fleet" or p["robot"] == robot]
        offered = [p for p in own if p["offered"]]
        rows[robot] = {
            "passes": len(own),
            "passes_with_offer": len(offered),
            "took_untaken": sum(p["took"] for p in own),
            "branches_on_offer": sum(len(p["offered"]) for p in own),
            "junctions": len({p["junction"] for p in own}),
            "entered_first": sum(
                who is not None and robot in ("fleet", who) for who in first
            ),
        }
    return rows


def gate_xy(network, branch):
    """The point ``ENTER_M`` into a branch (where it counts as entered)."""
    _, edge, end = network.branches[branch]
    path = network.cells[edge]
    _, enter_m = thresholds(network, edge)
    steps = _arcs(path)
    depth = steps if end == 0 else steps[-1] - steps
    j, i = path[int(np.argmin(np.abs(depth - enter_m)))]
    return (
        round(score.X0 + (i + 0.5) * RES, 1),
        round(score.Y0 + (j + 0.5) * RES, 1),
    )


def audit_run(run: Path, network, minutes=None, ground_only=False):
    recording = score.read_tracks(run)
    window = [s for s in (minutes and minutes * 60.0, recording.end_s) if s]
    tracks = score.first_minutes(
        recording.tracks, min(window) / 60.0 if window else None
    )
    if ground_only:
        tracks = {r: a for r, a in tracks.items() if r not in recording.drones}
    passes, entered, first = audit(network, tracks)
    for p in passes:
        j = network.junctions[p["junction"]]
        p["junction_xy"] = [round(j[0], 1), round(j[1], 1)]
        p["offered_xy"] = [gate_xy(network, k) for k in p["offered"]]
        p["exit_xy"] = gate_xy(network, p["exit"]) if p["exit"] is not None else None
    visited = {p["junction"] for p in passes}
    left = [
        k
        for k, (junction, _, _) in enumerate(network.branches)
        if junction in visited and not np.isfinite(entered[k])
    ]
    return {
        "run": str(run),
        "duration_s": round(float(max(a[-1, 0] for a in tracks.values())), 1),
        "drones": [r for r in recording.drones if r in tracks],
        "junctions_in_world": len(network.junctions),
        "branches_in_world": len(network.branches),
        "robots": summarise(passes, first, sorted(tracks)),
        "branches_entered": int(np.isfinite(entered).sum()),
        "branches_left_at_passed_junctions": len(left),
        "branches_left_xy": [gate_xy(network, k) for k in left],
        "passes": passes,
    }


# ---------------------------------------------------------------------- report


def format_run(result, list_passes=False) -> str:
    lines = [
        f"{result['run']}: {result['duration_s']:.0f} s; world: "
        f"{result['junctions_in_world']} junctions, {result['branches_in_world']} branches",
        f"{'robot':<9}{'passes':>8}{'offer':>8}{'took':>8}{'took%':>8}"
        f"{'branches':>10}{'junctions':>11}{'first':>7}",
    ]
    for robot, row in result["robots"].items():
        share = (
            f"{100 * row['took_untaken'] / row['passes_with_offer']:.0f}"
            if row["passes_with_offer"]
            else "-"
        )
        lines.append(
            f"{robot:<9}{row['passes']:>8}{row['passes_with_offer']:>8}"
            f"{row['took_untaken']:>8}{share:>8}{row['branches_on_offer']:>10}"
            f"{row['junctions']:>11}{row['entered_first']:>7}"
        )
    lines.append(
        "passes: junction passes; offer: passes with a branch no robot had entered; "
        "took: of those, left by such a branch; branches: branches on offer summed "
        "over the passes; junctions: different junctions passed; first: branches "
        "it was the first robot to enter"
    )
    lines.append(
        f"branches entered by the end: {result['branches_entered']}; left unentered at "
        f"junctions a robot passed: {result['branches_left_at_passed_junctions']}"
    )
    if list_passes:
        lines.append("passes that left a branch on offer untaken:")
        for p in result["passes"]:
            if p["offered"] and not p["took"]:
                out = "run ended there" if p["t_out"] is None else f"{p['t_out']:.0f} s"
                lines.append(
                    f"  {p['robot']} {p['t_in']:6.0f} s - {out:<15} junction "
                    f"({p['junction_xy'][0]:.0f}, {p['junction_xy'][1]:.0f}) on offer "
                    + " ".join(f"({x:.0f}, {y:.0f})" for x, y in p["offered_xy"])
                    + (
                        f" left by ({p['exit_xy'][0]:.0f}, {p['exit_xy'][1]:.0f})"
                        if p["exit_xy"]
                        else ""
                    )
                )
    return "\n".join(lines)


def plot(network, floor, path, passes=()):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    extent = [score.X0, score.X0 + score.NX * RES, score.Y0, score.Y0 + score.NY * RES]
    fig, ax = plt.subplots(figsize=(24, 12))
    ax.imshow(floor, origin="lower", extent=extent, cmap="Greys", alpha=0.35)
    for edge, cells in network.cells.items():
        js, is_ = zip(*cells)
        ax.plot(
            score.X0 + (np.array(is_) + 0.5) * RES,
            score.Y0 + (np.array(js) + 0.5) * RES,
            lw=1.5,
        )
    for k, (x, y) in network.junctions.items():
        ax.plot(x, y, "ko", ms=5)
        ax.annotate(
            str(k), (x, y), fontsize=7, xytext=(3, 3), textcoords="offset points"
        )
    for p in passes:
        if p["offered"] and not p["took"]:
            ax.plot(*p["junction_xy"], "rx", ms=9)
    ax.set_aspect("equal")
    fig.savefig(path, dpi=80, bbox_inches="tight")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--mesh")
    parser.add_argument("--minutes", type=float)
    parser.add_argument("--ground-only", action="store_true")
    parser.add_argument("--passes", action="store_true")
    parser.add_argument("--json", type=Path)
    parser.add_argument("--plot", type=Path)
    args = parser.parse_args(argv)
    _, reach = score.ground_truth(score.resolve_mesh(args.mesh))
    floor = reach.any(2)
    network = build_network(floor)
    results = [
        audit_run(run, network, args.minutes, args.ground_only) for run in args.runs
    ]
    for result in results:
        print(format_run(result, args.passes))
    if args.json:
        args.json.write_text(json.dumps(results, indent=1))
    if args.plot:
        plot(network, floor, args.plot, results[0]["passes"] if results else ())
    return 0


if __name__ == "__main__":
    sys.exit(main())
