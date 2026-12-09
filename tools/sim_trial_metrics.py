#!/usr/bin/env python3
"""Measurements for a full simulated exploration trial (``tools/sim_trial.py``).

Every time here is simulated seconds unless a name says ``wall``. The pure
functions take plain rows and log lines, so they are tested without a stack:

- ``floor_points`` / ``floor_columns``: the floor proxy. A planner-grid
  surface cell counts as mapped floor when the two 0.2 m voxels above it are
  observed free. Coverage is the number of distinct world XY columns.
- ``redriven``: metres driven within 2 m (3-D) of where any robot, itself
  included, drove more than 60 s earlier.
- ``stuck_robot_minutes``: whole, fully sampled simulated minutes a robot
  stayed within 0.5 m of where it was at the start of that minute, counted
  from its own departure (``departures``), so a staggered release is not stuck.
- ``drone_departure_separation``: sampled world-ground-truth drone/ground
  origin distances in the first 60 simulated seconds after fleet Explore;
  synchronous samples only, with coverage gaps reported, not a safety verdict.
- ``tilt_trips``, ``coverage_targets``, ``adapter_events``, ``no_map_refusals``,
  ``cslam_gate_decisions``: from the adapter, MGG and peer logs, restricted
  to the trial's wall-time window; ``departures`` and ``planning_times_ms``
  from MGG's exploration events (and its ``mapping_age`` lines) in that window.

Run as a script inside the mapping image (``snapshot`` command), it copies
each robot's coherent ``<peer>/planning/mola`` product from a read-only
``/maps`` mount and writes that robot's floor points per component. It needs
only the standard library and NumPy.
"""

from __future__ import annotations

import argparse
import bisect
import datetime
import gzip
import hashlib
import json
import math
import re
import struct
import sys
import time
from collections import defaultdict, deque
from pathlib import Path

RESOLUTION_M = 0.2
GRID_MAGIC = b"SDMGRID1"
# Voxel indices are packed into one int64 key, 21 bits per axis.
_KEY_OFFSET = 1 << 20

TILT_LINE = re.compile(
    r"\[(?P<robot>[A-Za-z0-9_]+)\] (?P<reason>tilt (?:\d+° past the|rising|\d+° "
    r"exceeds the).*?)(?:; replanning)?; cancelling the route"
)
# One per tilted recovery (a failure with roll or pitch past 8°, whose trip
# zone the adapter records), as the adapter logs it since sd-run13.
TILTED_RECOVERY_LINE = re.compile(
    r"\[(?P<robot>[A-Za-z0-9_]+)\] (?P<reason>tilted recovery \(roll -?\d+°, "
    r"pitch -?\d+°\):.*)$"
)
# Before sd-run13 a tilted recovery was logged only as this line.
LEGACY_TILTED_RECOVERY_LINE = re.compile(
    r"\[(?P<robot>[A-Za-z0-9_]+)\] skipping wedge escape: roll or pitch exceeds 8°"
)
# The total of a legacy MGG "plan request:" line (before MGG d9b7e1e, which
# removed the ground plan service); tools/exploration_score.py reads old logs.
PLAN_TIME = re.compile(r"; (\d+) ms \(global")
# MGG's line per planner grid installed (planner_node.cpp ``on_install``).
MAPPING_AGE = re.compile(r"\]: mapping_age (\{.*\})")
# The event kinds ``departures`` and ``planning_times_ms`` read, and the
# planning stages in summary order.
PLANNING_EVENT_KINDS = (
    "local_request",
    "local_plan",
    "coverage_progress",
    "drone_goal",
    "selector_cycle",
)
PLANNING_STAGES = (
    "local_plan",
    "local_inputs",
    "local_period",
    "coverage_select",
    "drone_goal",
    "selector_cycle",
    "map_install",
)
MGG_ROBOT = re.compile(r"\[(robot_\d+)\.mgg\.mggplanner_node\]")
# The adapter's own lines for a route stopped for a peer robot
# (adapters/peer_separation.py) and for a reservation lost to a map
# correction (adapters/peer_coordination.py).
ADAPTER_EVENTS = {
    "yields": re.compile(
        r"\[(?P<robot>[A-Za-z0-9_]+)\] yielding to peer .*; cancelling the route "
        r"as a peer yield"
    ),
    "priority_waits": re.compile(
        r"\[(?P<robot>[A-Za-z0-9_]+)\] waiting for peer .* to depart .*; "
        r"cancelling the route as a departure-priority wait"
    ),
    "reservation_invalidations": re.compile(
        r"\[(?P<robot>[A-Za-z0-9_]+)\] reservation invalidated by material map "
        r"correction"
    ),
}
NO_MAP = "]: plan request refused: no map"
GATE_LINE = re.compile(
    r"Inter-robot gate pre-solve [\d.]+ ms decisions=(?P<decisions>\[.*\])"
)
# MGG's line per ground coverage target taken, and per target ended
# (planner_coverage.cpp; docs/operations/mgg-exploration.md).
COVERAGE_TARGET = re.compile(
    r"\[(?P<robot>robot_\d+)\.mgg\.mggplanner_node\]: coverage target "
    r"\(-?[\d.]+, -?[\d.]+\)(?: ended: (?P<ended>.+)|: (?P<taken>.+))$"
)


# ------------------------------------------------------------------ grids


def parse_sdpg(raw: bytes):
    """``(metadata, occupied, free, surfaces)`` of an SDMGRID1 planner grid.

    ``occupied`` and ``free`` are ``(n, 3)`` int64 voxel indices;
    ``surfaces`` a structured array of ``x``, ``y`` (int64 cells) and ``z``
    (float64 metres), as ``swarmdeck_mapping/planner_map.cpp`` writes them.
    """
    import numpy as np

    if raw[:8] != GRID_MAGIC:
        raise ValueError("not an SDMGRID1 planner grid")
    (size,) = struct.unpack_from("<I", raw, 8)
    meta = json.loads(raw[12 : 12 + size])
    offset = 12 + size
    counts = [meta[k] for k in ("occupied_count", "free_count", "surface_count")]
    if len(raw) != offset + 24 * sum(counts):
        raise ValueError("planner grid size does not match its counts")
    occupied = np.frombuffer(raw, "<i8", counts[0] * 3, offset).reshape(-1, 3)
    offset += counts[0] * 24
    free = np.frombuffer(raw, "<i8", counts[1] * 3, offset).reshape(-1, 3)
    offset += counts[1] * 24
    surfaces = np.frombuffer(
        raw,
        dtype=[("x", "<i8"), ("y", "<i8"), ("z", "<f8")],
        count=counts[2],
        offset=offset,
    )
    return meta, occupied, free, surfaces


def _voxel_keys(x, y, z):
    return (
        ((x + _KEY_OFFSET) << 42) | ((y + _KEY_OFFSET) << 21) | (z + _KEY_OFFSET)
    ).astype("int64")


def floor_points(surfaces, free, resolution: float = RESOLUTION_M):
    """Floor-proxy points ``(n, 3)``: each XY cell's highest surface with the
    two voxels above it free, at the cell centre, in the grid's frame."""
    import numpy as np

    if len(surfaces) == 0 or len(free) == 0:
        return np.zeros((0, 3))
    x = np.asarray(surfaces["x"], dtype=np.int64)
    y = np.asarray(surfaces["y"], dtype=np.int64)
    z = np.asarray(surfaces["z"], dtype=np.float64)
    level = np.floor(z / resolution).astype(np.int64)
    free = np.asarray(free, dtype=np.int64)
    free_keys = np.unique(_voxel_keys(free[:, 0], free[:, 1], free[:, 2]))
    clear = np.isin(_voxel_keys(x, y, level + 1), free_keys) & np.isin(
        _voxel_keys(x, y, level + 2), free_keys
    )
    x, y, z = x[clear], y[clear], z[clear]
    if len(x) == 0:
        return np.zeros((0, 3))
    order = np.lexsort((z, y, x))  # by column, highest surface last
    x, y, z = x[order], y[order], z[order]
    last = np.ones(len(x), dtype=bool)
    last[:-1] = (x[1:] != x[:-1]) | (y[1:] != y[:-1])
    return np.column_stack(
        ((x[last] + 0.5) * resolution, (y[last] + 0.5) * resolution, z[last])
    )


def se2_matrix(x: float, y: float, yaw: float, z: float = 0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c, -s, 0.0, x], [s, c, 0.0, y], [0.0, 0.0, 1.0, z], [0.0, 0.0, 0.0, 1.0]]


def floor_columns(points, world_from_grid, resolution: float = RESOLUTION_M):
    """The set of world XY columns ``(i, j)`` holding floor-proxy points."""
    import numpy as np

    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(points) == 0:
        return set()
    T = np.asarray(world_from_grid, dtype=np.float64)
    world = points @ T[:3, :3].T + T[:3, 3]
    cells = np.floor(world[:, :2] / resolution).astype(np.int64)
    return set(map(tuple, np.unique(cells, axis=0).tolist()))


# ----------------------------------------------------------- trajectories


def per_second(rows):
    """Each robot's first sample of every simulated second, in time order.

    The recorder used to keep exactly these (1 Hz); it now keeps up to 10 Hz.
    ``redriven`` and ``stuck_robot_minutes`` score this view, so their values
    stay comparable with earlier trials and their cost stays linear.
    """
    seen, kept = set(), []
    for row in sorted(rows, key=lambda row: (row[0], str(row[1]))):
        key = (row[1], math.floor(row[0]))
        if key not in seen:
            seen.add(key)
            kept.append(row)
    return kept


def redriven(rows, *, window_s: float = 60.0, radius_m: float = 2.0):
    """Per robot: ``distance_m``, ``redriven_m``, ``samples``, ``max_gap_s``.

    ``rows`` are ``(sim_s, robot, x, y, z)`` ground-truth samples. A segment
    counts as re-driven when its end lies within ``radius_m`` (3-D) of a
    point any robot passed more than ``window_s`` earlier: own and peers'
    tracks count alike. A point exactly ``window_s`` old is not yet eligible.
    """
    cell = radius_m
    pending, bins, previous = deque(), defaultdict(list), {}
    totals = defaultdict(
        lambda: dict(distance_m=0.0, redriven_m=0.0, samples=0, max_gap_s=0.0)
    )
    for t, robot, x, y, z in sorted(rows, key=lambda row: (row[0], str(row[1]))):
        while pending and pending[0][0] < t - window_s:
            _, px, py, pz = pending.popleft()
            key = (math.floor(px / cell), math.floor(py / cell), math.floor(pz / cell))
            bins[key].append((px, py, pz))
        key = (math.floor(x / cell), math.floor(y / cell), math.floor(z / cell))
        old = any(
            (x - px) ** 2 + (y - py) ** 2 + (z - pz) ** 2 <= radius_m**2
            for a in (-1, 0, 1)
            for b in (-1, 0, 1)
            for c in (-1, 0, 1)
            for px, py, pz in bins.get((key[0] + a, key[1] + b, key[2] + c), ())
        )
        total = totals[robot]
        total["samples"] += 1
        if robot in previous:
            pt, px, py, pz = previous[robot]
            distance = math.dist((x, y, z), (px, py, pz))
            total["distance_m"] += distance
            total["max_gap_s"] = max(total["max_gap_s"], t - pt)
            if old:
                total["redriven_m"] += distance
        previous[robot] = (t, x, y, z)
        pending.append((t, x, y, z))
    return dict(totals)


def stuck_robot_minutes(
    rows,
    start_s: float,
    end_s: float,
    *,
    departures=None,
    radius_m: float = 0.5,
    minute_s: float = 60.0,
    min_samples: int = 48,
    max_gap_s: float = 5.0,
):
    """Per robot, the stuck simulated minutes of the trial.

    A robot's clock starts at its departure, ``departures[robot]`` (simulated
    seconds), or at ``start_s`` without one or before it. Its minute ``k`` is
    ``[t0 + k*60, t0 + (k+1)*60)`` from that start ``t0``. It counts only when
    it lies wholly inside the trial, holds at least ``min_samples`` samples
    (80 % of 1 Hz; see ``per_second``) with no gap over ``max_gap_s``, window
    edges included, and every sample stays within ``radius_m`` (horizontal)
    of the minute's first. A partial tail or a recording gap therefore never
    counts as a stuck minute.
    """
    departures = departures or {}
    minutes = defaultdict(lambda: defaultdict(list))
    robots, starts = set(), {}
    for t, robot, x, y, _z in rows:
        robots.add(robot)
        if robot not in starts:
            starts[robot] = max(start_s, float(departures.get(robot, start_s)))
        if starts[robot] <= t < end_s:
            minutes[robot][int((t - starts[robot]) // minute_s)].append((t, x, y))
    stuck = {robot: 0 for robot in robots}
    for robot, buckets in minutes.items():
        for k, samples in buckets.items():
            window_start = starts[robot] + k * minute_s
            window_end = window_start + minute_s
            if window_end > end_s or len(samples) < min_samples:
                continue
            samples.sort()
            times = [window_start, *(t for t, _, _ in samples), window_end]
            if max(b - a for a, b in zip(times, times[1:])) > max_gap_s:
                continue
            _, x0, y0 = samples[0]
            if all(math.hypot(x - x0, y - y0) <= radius_m for _, x, y in samples):
                stuck[robot] += 1
    return stuck


def position_at(rows, robot, t: float):
    """The robot's ground-truth sample nearest in time to ``t``, or None."""
    track = sorted((row for row in rows if row[1] == robot), key=lambda r: r[0])
    if not track:
        return None
    times = [row[0] for row in track]
    i = bisect.bisect_left(times, t)
    candidates = [track[j] for j in (i - 1, i) if 0 <= j < len(track)]
    return min(candidates, key=lambda row: abs(row[0] - t))


# --------------------------------------------------------------- clocks


def log_wall_s(line: str) -> float | None:
    """The ``docker logs --timestamps`` RFC 3339 prefix, in seconds."""
    try:
        stamp = line.split(maxsplit=1)[0]
    except IndexError:
        return None
    if "T" not in stamp:
        return None
    stamp = stamp.replace("Z", "+00:00")
    # Python 3.10 accepts at most six fractional digits.
    stamp = re.sub(r"(\.\d{6})\d+", r"\1", stamp)
    try:
        return datetime.datetime.fromisoformat(stamp).timestamp()
    except ValueError:
        return None


def wall_to_sim(pairs):
    """A function interpolating wall seconds to simulated seconds.

    ``pairs`` are ``(wall_s, sim_s)`` samples (the recorder's), so a real-time
    factor that changes during the run is followed, not assumed constant.
    """
    points = sorted(pairs)
    if not points:
        raise ValueError("no wall/sim clock samples")
    walls = [w for w, _ in points]
    sims = [s for _, s in points]

    def convert(wall: float) -> float:
        i = bisect.bisect_left(walls, wall)
        if i <= 0:
            return sims[0] + (wall - walls[0])
        if i >= len(walls):
            return sims[-1] + (wall - walls[-1])
        w0, w1, s0, s1 = walls[i - 1], walls[i], sims[i - 1], sims[i]
        return s0 if w1 == w0 else s0 + (s1 - s0) * (wall - w0) / (w1 - w0)

    return convert


# A run is spoiled when a simulated minute ran more than this share off the
# configured factor (every wall-clock timer then counted that much more or
# less simulated time than in the other minutes and runs), or when an
# executor tick came more than TICK_GAP_SPOILS_S late.
RTF_TOLERANCE = 0.05
TICK_GAP_SPOILS_S = 2.0


def realtime_factor(pairs, start_sim: float, end_sim: float, configured=1.0) -> dict:
    """The simulation's real-time factor over ``[start_sim, end_sim]``, whole
    and by simulated minute, against the factor the scenario configured.

    ``below`` and ``above`` list the minutes (from 1) that ran more than
    ``RTF_TOLERANCE`` of the configured factor under or over it.
    """
    points = sorted({(sim, wall) for wall, sim in pairs})
    sims = [sim for sim, _ in points]

    def wall_at(sim: float) -> float:
        i = min(max(bisect.bisect_left(sims, sim), 0), len(points) - 1)
        return points[i][1]

    def factor(a: float, b: float):
        wall = wall_at(b) - wall_at(a)
        return round((b - a) / wall, 3) if wall > 0 else None

    configured = float(configured) if configured else 0.0
    marks = [start_sim + 60.0 * k for k in range(int((end_sim - start_sim) // 60) + 1)]
    by_minute = [factor(a, b) for a, b in zip(marks, marks[1:])] if points else []
    paced = configured > 0.0
    return {
        "configured": configured,
        "overall": factor(start_sim, end_sim) if points else None,
        "by_minute": by_minute,
        "below": [
            minute
            for minute, value in enumerate(by_minute, 1)
            if paced and value is not None and value < configured * (1 - RTF_TOLERANCE)
        ],
        "above": [
            minute
            for minute, value in enumerate(by_minute, 1)
            if paced and value is not None and value > configured * (1 + RTF_TOLERANCE)
        ],
    }


def window_lines(lines, start_wall: float, end_wall: float):
    """``(wall_s, line)`` of the lines stamped inside ``[start, end]``."""
    result = []
    for line in lines:
        wall = log_wall_s(line)
        if wall is not None and start_wall <= wall <= end_wall:
            result.append((wall, line))
    return result


def window_events(path: Path, start_wall: float, end_wall: float, kinds):
    """The ``exploration_events.jsonl`` rows of ``kinds`` whose producer wall
    time lies inside ``[start, end]``, in file order; empty without the file."""
    if not path.exists():
        return []
    needles = [f'"kind":"{kind}"'.encode() for kind in kinds]
    result = []
    with path.open("rb") as stream:
        for line in stream:
            # Skip the bulk (coverage cells, mesh counters) before parsing.
            if not any(needle in line for needle in needles):
                continue
            event = json.loads(line)
            if event["kind"] in kinds and start_wall <= event["wall"] <= end_wall:
                result.append(event)
    return result


# ------------------------------------------------------------------ logs


def tilt_trips(timed_lines, to_sim, rows=()):
    """The adapter's tilt trips, with the robot's position at the time.

    ``timed_lines`` are ``(wall_s, line)`` from the simulation adapter's log.
    Each trip is ``{robot, sim_s, kind, reason, x, y, z}``, ``kind`` one of
    ``limit``, ``rising`` or ``terminal`` (the tilt guard's) or
    ``tilted_recovery`` (a failure with roll or pitch past 8°, whose trip zone
    the adapter records too); the position is the nearest ground-truth sample,
    or None without one. A log without the tilted-recovery line predates it;
    there its "skipping wedge escape: roll or pitch exceeds 8°" line counts.
    """
    current = any(TILTED_RECOVERY_LINE.search(line) for _, line in timed_lines)
    trips = []
    for wall, line in timed_lines:
        match = TILT_LINE.search(line)
        if match is not None:
            reason = match["reason"]
            kind = (
                "terminal"
                if "terminal limit" in reason
                else "rising" if reason.startswith("tilt rising") else "limit"
            )
        else:
            pattern = TILTED_RECOVERY_LINE if current else LEGACY_TILTED_RECOVERY_LINE
            match = pattern.search(line)
            if match is None:
                continue
            kind = "tilted_recovery"
            reason = match["reason"] if current else "tilted recovery"
        robot, sim_s = match["robot"], to_sim(wall)
        sample = position_at(rows, robot, sim_s)
        trips.append(
            {
                "robot": robot,
                "sim_s": sim_s,
                "kind": kind,
                "reason": reason,
                "x": None if sample is None else sample[2],
                "y": None if sample is None else sample[3],
                "z": None if sample is None else sample[4],
            }
        )
    return trips


# The local executor's 0.2 s tick, when it comes more than a second after
# the one before (adapters/local_execution.py).
TICK_GAP_LINE = re.compile(
    r"\[(?P<robot>[A-Za-z0-9_]+)\] executor tick ran (?P<gap>[0-9.]+) s after "
    r"the one before"
)


def tick_gaps(timed_lines, to_sim) -> dict:
    """The stretches in which the adapter's executor ticks did not run: per
    robot the simulated seconds missed, and the gaps themselves (every tick
    more than a second late is logged). ``spoiling`` counts those over
    ``TICK_GAP_SPOILS_S``: for that long no turn on the spot was driven, no
    peer or route watchdog ran and MGG got no feedback."""
    gaps = [
        {
            "robot": match["robot"],
            "sim_s": round(to_sim(wall), 1),
            "gap_s": float(match["gap"]),
        }
        for wall, line in timed_lines
        if (match := TICK_GAP_LINE.search(line)) is not None
    ]
    missed = defaultdict(float)
    for gap in gaps:
        missed[gap["robot"]] += gap["gap_s"]
    return {
        "missed_s": {robot: round(s, 1) for robot, s in sorted(missed.items())},
        "spoiling": sum(gap["gap_s"] > TICK_GAP_SPOILS_S for gap in gaps),
        "gaps": gaps,
    }


def adapter_events(timed_lines):
    """Per robot, the adapter's peer yields, departure-priority waits and
    reservations invalidated by a material map correction."""
    counts = defaultdict(lambda: {name: 0 for name in ADAPTER_EVENTS})
    for _, line in timed_lines:
        for name, pattern in ADAPTER_EVENTS.items():
            match = pattern.search(line)
            if match is not None:
                counts[match["robot"]][name] += 1
    return dict(sorted(counts.items()))


def no_map_refusals(timed_lines):
    """Per robot, MGG's logged "plan request refused: no map" lines.

    MGG throttles that warning to one per 5 s per robot, so this is a lower
    bound on the refusals themselves.
    """
    counts = defaultdict(int)
    for _, line in timed_lines:
        robot = MGG_ROBOT.search(line)
        if robot is not None and NO_MAP in line:
            counts[robot[1]] += 1
    return dict(sorted(counts.items()))


def departures(events, to_sim):
    """Per robot, the simulated time of its first ``local_request`` event.

    MGG's local planner asks for its first path once the robot's exploration
    is started, so this is a proxy for its release (not an exact command
    time). Use each robot's observed request, never its fleet index: airborne
    drones in flight state ``flying`` bypass ``fleet.departure`` while the
    rest stagger. The event's wall time is converted like the logs' times.
    """
    first = {}
    for event in events:
        if event["kind"] == "local_request" and event["robot_id"] not in first:
            first[event["robot_id"]] = to_sim(event["wall"])
    return first


def drone_departure_separation(rows, drone, ground, explore_sim_s):
    """Sampled robot-origin distances for 60 simulated seconds after Explore.

    Pair only world-ground-truth positions with identical simulation stamps;
    never compare independent dashboard frames or carry a stale peer forward.
    Report sample coverage and gaps: these minima are not swept-body clearance
    or a collision verdict. Missing commands/synchronized samples remain unknown.
    """
    result = {
        "explore_sim_s": explore_sim_s,
        "duration_s": 60.0,
        "alignment": "exact_sim_stamp",
        "per_ground": {},
    }
    if explore_sim_s is None:
        result["unavailable"] = "no recorded fleet Explore time"
        return result
    samples = defaultdict(dict)
    robots = {drone, *ground}
    for sim_s, robot, x, y, z, *_ in rows:
        if (
            robot in robots
            and all(math.isfinite(value) for value in (sim_s, x, y, z))
            and explore_sim_s <= sim_s <= explore_sim_s + 60.0
        ):
            samples[sim_s][robot] = (x, y, z)
    for robot in ground:
        pairs = [
            (sim_s - explore_sim_s, sample[drone], sample[robot])
            for sim_s, sample in sorted(samples.items())
            if drone in sample and robot in sample
        ]
        times = [at for at, _, _ in pairs]
        coverage = [0.0, *times, 60.0]
        item = {
            "paired_samples": len(pairs),
            "first_s": times[0] if times else None,
            "last_s": times[-1] if times else None,
            "max_gap_s": max(b - a for a, b in zip(coverage, coverage[1:])),
            "min_horizontal": None,
            "min_3d": None,
        }
        if pairs:
            for key, dimensions in (("min_horizontal", 2), ("min_3d", 3)):
                distance, at = min(
                    (math.dist(ours[:dimensions], theirs[:dimensions]), at)
                    for at, ours, theirs in pairs
                )
                item[key] = {"distance_m": distance, "after_explore_s": at}
        result["per_ground"][robot] = item
    return result


def cslam_gate_decisions(timed_lines):
    """How the C-SLAM inter-robot gate decided each candidate, by decision.

    Every pre-solve re-decides the whole candidate set, so the trial's last
    ``Inter-robot gate pre-solve`` line (any peer's) holds its final count;
    empty without one.
    """
    last = None
    for wall, line in timed_lines:
        match = GATE_LINE.search(line)
        if match is not None and (last is None or wall >= last[0]):
            last = (wall, match["decisions"])
    if last is None:
        return {}
    try:
        decisions = json.loads(last[1])
    except ValueError:
        return {}
    counts = defaultdict(int)
    for decision in decisions:
        if isinstance(decision, dict):
            counts[str(decision.get("decision"))] += 1
    return dict(counts)


def coverage_targets(timed_lines):
    """Per robot, the ground coverage targets MGG's global planner took once
    the local planner found no gain (``taken``), and why each ended
    (``ended``: reason -> count)."""
    counts = defaultdict(lambda: {"taken": 0, "ended": defaultdict(int)})
    for _, line in timed_lines:
        match = COVERAGE_TARGET.search(line)
        if match is None:
            continue
        robot = counts[match["robot"]]
        if match["ended"] is not None:
            robot["ended"][match["ended"]] += 1
        else:
            robot["taken"] += 1
    return {
        robot: {"taken": value["taken"], "ended": dict(sorted(value["ended"].items()))}
        for robot, value in sorted(counts.items())
    }


def planning_times_ms(events, timed_mgg_lines):
    """``{stage: {robot: [ms, ...]}}``: every MGG planning time, in order.

    Each stage is what MGG itself times (docs/operations/
    exploration-v2-events.md, mgg-exploration.md):

    - ``local_plan``: ``local_plan`` ``duration_ms``, one local planning
      cycle (ground lattice or aerial), every 0.5 s wall;
    - ``local_inputs``: ``local_plan`` ``input_callbacks_ms`` (MGG
      fleet-inputcost on), the local planner node's input callbacks (scans,
      odometry, feedback, ...) since its previous cycle, on the cycle's thread;
    - ``local_period``: ``duration_ms`` + ``input_callbacks_ms``, that
      thread's work per period: real time while it stays under 0.5 s;
    - ``coverage_select``: ``coverage_progress`` ``select_ms``, the last 1 Hz
      ground target selection with its trail route; a drone (a robot that
      sends ``drone_goal``) selects no ground target, so its zeros are left out;
    - ``drone_goal``: ``drone_goal`` ``answer_ms``, the drone's planning cycle;
    - ``selector_cycle``: ``selector_cycle`` ``duration_ms``, when present;
    - ``map_install``: ``mapping_age`` ``authority_to_mgg_age_s`` (log line),
      authority heartbeat to grid installed, on the map's worker.
    """
    drones = {e["robot_id"] for e in events if e["kind"] == "drone_goal"}
    times = defaultdict(lambda: defaultdict(list))
    for event in events:
        kind, robot, payload = event["kind"], event["robot_id"], event["payload"]
        if kind in ("local_plan", "selector_cycle"):
            times[kind][robot].append(payload["duration_ms"])
            if "input_callbacks_ms" in payload:
                inputs = payload["input_callbacks_ms"]
                times["local_inputs"][robot].append(inputs)
                times["local_period"][robot].append(payload["duration_ms"] + inputs)
        elif kind == "drone_goal":
            times[kind][robot].append(payload["answer_ms"])
        elif (
            kind == "coverage_progress"
            and robot not in drones
            and payload.get("active")
            and "select_ms" in payload
        ):
            times["coverage_select"][robot].append(payload["select_ms"])
    for _, line in timed_mgg_lines:
        match = MAPPING_AGE.search(line)
        if match is not None:
            age = json.loads(match[1])
            times["map_install"][age["robot_id"]].append(
                1000.0 * age["authority_to_mgg_age_s"]
            )
    return {stage: dict(robots) for stage, robots in times.items()}


def timing_stats(values):
    """``{count, p50_ms, p95_ms, max_ms}`` (linear percentiles), 0.1 ms."""
    ordered = sorted(values)
    if not ordered:
        return {"count": 0, "p50_ms": None, "p95_ms": None, "max_ms": None}

    def percentile(q):
        at = q * (len(ordered) - 1)
        low = math.floor(at)
        high = min(low + 1, len(ordered) - 1)
        return round(ordered[low] + (ordered[high] - ordered[low]) * (at - low), 1)

    return {
        "count": len(ordered),
        "p50_ms": percentile(0.5),
        "p95_ms": percentile(0.95),
        "max_ms": round(ordered[-1], 1),
    }


def planning_stats(times):
    """Per stage, ``timing_stats`` fleet-wide (``fleet``) and per robot."""
    return {
        stage: {
            "fleet": timing_stats([v for values in robots.values() for v in values]),
            "per_robot": {
                robot: timing_stats(values) for robot, values in sorted(robots.items())
            },
        }
        for stage, robots in sorted(times.items())
    }


# ------------------------------------------------- in-container snapshot


def _coherent_product(root: Path, attempts: int = 20):
    """``(index bytes, source bytes, [(artifact, grid bytes)])`` of a product
    whose source and grids all match its index, or None."""
    for _ in range(attempts):
        try:
            index_raw = (root / "index.json").read_bytes()
            index = json.loads(index_raw)
            source_raw = (root / "source.json").read_bytes()
            source = json.loads(source_raw)
            if (
                hashlib.sha256(source_raw).hexdigest() != index["source_sha256"]
                or source["snapshot_id"] != index["source_snapshot_id"]
            ):
                raise ValueError("source changed")
            grids = []
            for artifact in index["artifacts"]:
                planner = artifact["planner"]
                raw = (root / planner["path"]).read_bytes()
                if hashlib.sha256(raw).hexdigest() != planner["sha256"]:
                    raise ValueError("grid changed")
                grids.append((artifact, raw))
            return index_raw, source_raw, grids
        except (OSError, ValueError, KeyError, TypeError):
            time.sleep(0.1)
    return None


def snapshot(maps_root: Path, mission: str, output: Path, keep_grids: bool) -> dict:
    """Each robot's planner product under ``output``: index, source, floor
    points per component (``<robot>/<component digest>.npy``) and, with
    ``keep_grids``, the gzipped grids."""
    import numpy as np

    output.mkdir(parents=True, exist_ok=True)
    summary = {"wall_s": time.time(), "robots": {}}
    for peer in sorted((maps_root / mission).glob("*/planning/mola")):
        robot = peer.parent.parent.name
        product = _coherent_product(peer)
        if product is None:
            summary["robots"][robot] = {"error": "no coherent product"}
            continue
        index_raw, source_raw, grids = product
        directory = output / robot
        directory.mkdir(exist_ok=True)
        (directory / "index.json").write_bytes(index_raw)
        with gzip.open(directory / "source.json.gz", "wb") as stream:
            stream.write(source_raw)
        components = {}
        for artifact, raw in grids:
            meta, _occupied, free, surfaces = parse_sdpg(raw)
            points = floor_points(surfaces, free, float(meta["resolution_m"]))
            name = hashlib.sha256(artifact["component_id"].encode()).hexdigest()[:16]
            np.save(directory / f"{name}.npy", points.astype(np.float32))
            if keep_grids:
                with gzip.open(directory / f"{name}.sdpg.gz", "wb", 1) as stream:
                    stream.write(raw)
            components[artifact["component_id"]] = {
                "file": f"{name}.npy",
                "floor_points": int(len(points)),
                "revision": artifact.get("revision"),
            }
        summary["robots"][robot] = {"components": components}
    (output / "summary.json").write_text(json.dumps(summary, indent=2))
    return summary


def _file_state(path: Path) -> dict | None:
    """An index's digest, mtime and the source it names, or None."""
    try:
        raw = path.read_bytes()
        stat = path.stat()
    except OSError:
        return None
    try:
        source = json.loads(raw).get("source_sha256")
    except (ValueError, AttributeError):
        source = None
    return {
        "sha256": hashlib.sha256(raw).hexdigest(),
        "mtime_ns": stat.st_mtime_ns,
        "source_sha256": source,
    }


def product_state(maps_root: Path, mission: str) -> dict:
    """Per robot: its planning and archival index and its snapshot digest.

    Two equal states taken a few seconds apart mean no publisher replaced
    anything in between.
    """
    state = {}
    for peer in sorted((maps_root / mission).glob("*/snapshot.json")):
        root = peer.parent
        snapshot = _file_state(peer)
        state[root.name] = {
            "snapshot_sha256": None if snapshot is None else snapshot["sha256"],
            "planning": _file_state(root / "planning" / "mola" / "index.json"),
            "archive": _file_state(root / "mola" / "index.json"),
        }
    return state


INDEX_MEMBER = re.compile(r"^(?P<root>[^/]+/[^/]+/(?:planning/)?mola)/index\.json$")


def archive_problems(archive_path: Path, mission: str) -> list[str]:
    """What makes an archived map set incoherent, or ``[]``.

    For every ``<mission>/<robot>/[planning/]mola/index.json`` in the
    archive: each member it names (its ``source.json``, each artifact's
    ``path`` and planner ``path``) that is missing, and a ``source.json``
    whose SHA-256 is not the index's ``source_sha256``: an index and a
    source of different generations. An archive tar cannot read is
    reported as unreadable.
    """
    import tarfile

    try:
        with tarfile.open(archive_path, "r:gz") as archive:
            members = {member.name.rstrip("/"): member for member in archive}
            problems = []
            for name, member in sorted(members.items()):
                match = INDEX_MEMBER.match(name)
                if match is None or not name.startswith(mission + "/"):
                    continue
                root = match["root"]
                index = json.loads(archive.extractfile(member).read())
                wanted = {f"{root}/source.json"}
                for artifact in index.get("artifacts", []):
                    wanted.add(f"{root}/{artifact['path']}")
                    planner = artifact.get("planner")
                    if planner:
                        wanted.add(f"{root}/{planner['path']}")
                problems.extend(f"missing {m}" for m in sorted(wanted - members.keys()))
                source = members.get(f"{root}/source.json")
                if source is not None:
                    raw = archive.extractfile(source).read()
                    if hashlib.sha256(raw).hexdigest() != index.get("source_sha256"):
                        problems.append(f"source mismatch {root}")
            return problems
    except (OSError, EOFError, tarfile.TarError, ValueError, KeyError, TypeError):
        return ["unreadable archive"]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    shot = commands.add_parser("snapshot", help="copy planner products (in-container)")
    shot.add_argument("mission")
    shot.add_argument("output", type=Path)
    shot.add_argument("--maps-root", type=Path, default=Path("/maps"))
    shot.add_argument("--keep-grids", action="store_true")
    products = commands.add_parser("products", help="index digests (in-container)")
    products.add_argument("mission")
    products.add_argument("--maps-root", type=Path, default=Path("/maps"))
    args = parser.parse_args(argv)
    if args.command == "products":
        print(json.dumps(product_state(args.maps_root, args.mission)))
        return 0
    summary = snapshot(args.maps_root, args.mission, args.output, args.keep_grids)
    print(
        json.dumps({"snapshot": str(args.output), "robots": sorted(summary["robots"])})
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
