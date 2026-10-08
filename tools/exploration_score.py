#!/usr/bin/env python3
"""Score saved exploration runs, preserving sessions, uncertainty and provenance.

No execution, networking, ROS, or clock-rate conversion happens here. See
``docs/operations/exploration-score.md`` for metric definitions and limitations.
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import statistics
import sys
from typing import Iterator, Literal

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from adapters.exploration_telemetry import validate_event
from tools.exploration_map_metrics import map_metrics, metric
from tools.coverage_metrics import coverage_metrics, ground_area_per_robot_min
from tools import sim_trial_metrics as trial_metrics

IL3_WINDOW = tuple(
    datetime.fromisoformat(t).replace(tzinfo=timezone.utc).timestamp()
    for t in ("2026-10-03T14:20:50", "2026-10-03T14:39:09")
)
PLAN = re.compile(
    r"\[(robot_\d+)\.mgg\.mggplanner_node\]: plan request:.*?best path (\d+) poses"
)
POSITION = re.compile(
    r"\[(robot_\d+)\.mgg\.mggplanner_node\].*?robot at ([-\d.]+), ([-\d.]+)"
)
DONE = re.compile(r"exploration complete: (\d+) global frontier")


def normalize_legacy_logs(log_dir: Path) -> Iterator[dict]:
    """Normalize only explicit legacy MGG plan summaries; never parse v2 prose.

    Times are wall seconds, not claimed simulated seconds. Callers restrict the
    trial/il3 window and mark these observations as proxies.
    """
    for path in sorted(Path(log_dir).glob("*.log")):
        with path.open(errors="replace") as stream:
            for line in stream:
                match = PLAN.search(line)
                if not match:
                    continue
                wall = trial_metrics.log_wall_s(line)
                if wall is None:
                    continue
                duration = trial_metrics.PLAN_TIME.search(line)
                done = DONE.search(line)
                yield dict(
                    kind="legacy_plan",
                    robot_id=match[1],
                    wall=wall,
                    stamp=None,
                    payload=dict(
                        poses=int(match[2]),
                        duration_ms=int(duration[1]) if duration else None,
                        home_unreachable="home unreachable:" in line,
                        done_frontiers=int(done[1]) if done else None,
                    ),
                )


def _empty_metrics():
    units = dict(
        area_m2_per_min="m2/min",
        revisit_fraction="fraction",
        revisit_first_visit_60s="fraction",
        idle_s="s",
        stopped_s="s",
        goals_reached="count",
        goals_failed="count",
        goals_cancelled="count",
        unpaired_terminal="count",
        no_path_ratio="fraction",
        waiting_for_map_ratio="fraction",
        median_path_length_m="m",
        long_route_success="fraction",
        stops_per_100m="stops/100m",
        drone_lead="ratio",
        drone_lead_600s="ratio",
        start_departure_s="s",
        first_exit_s="s",
        false_done="count",
        suspected_done_with_frontiers="count",
        timing="ms",
        mesh="counters",
        cell_overlap="fraction",
        following_fraction="fraction",
        planner_tilt_count="count",
        collision_count="count",
        statuses="counts",
        aerial_footprint_m2="m2",
        aerial_volume_m3="m3",
    )
    result = {name: metric(None, unit) for name, unit in units.items()}
    for name in ("revisit_fraction", "false_done"):
        result[name]["reason"] = "requires_phase2_coverage"
    for name in ("revisit_first_visit_60s", "suspected_done_with_frontiers"):
        result[name]["source"] = "proxy"
    return result


def _trajectory_metrics(rows, *, max_gap=2.0, legacy=False):
    result = {}
    if not rows:
        return result
    rows = sorted(rows)
    first = rows[0]
    visits, revisits = {}, 0
    outside_since, departure, exit_at = None, None, None
    previous = None
    for row in rows:
        t, _, x, y = row[:4]
        cell = (math.floor(x / 4), math.floor(y / 4))
        visits.setdefault(cell, t)
        revisits += t - visits[cell] > 60
        outside = math.hypot(x - first[2], y - first[3]) > 4
        if outside and exit_at is None:
            exit_at = t - first[0]
        if not outside or (previous is not None and t - previous > max_gap):
            outside_since = None
        if outside:
            if outside_since is None:
                outside_since = t
            if t - outside_since >= 60 and departure is None:
                departure = outside_since - first[0]
        previous = t
    result["revisit_first_visit_60s"] = metric(
        revisits / len(rows),
        "fraction",
        source="proxy",
        sample_count=len(rows),
        reason="first_visit_age_not_coverage_revision",
    )
    result["visited_cells"] = metric(
        len(visits), "cells", source="proxy", sample_count=len(rows)
    )
    for name, value in (("start_departure_s", departure), ("first_exit_s", exit_at)):
        result[name] = metric(
            value,
            "s",
            source="proxy" if legacy else "measured",
            sample_count=len(rows),
            reason=(
                "legacy_wall_time_sampled_trajectory"
                if legacy
                else ("no_certified_persistent_exit" if value is None else None)
            ),
        )
    return result


def _following(rows):
    """Union of qualifying >=5 s bouts at 1 Hz, per moving robot.

    The dot product is (follower - peer) · peer velocity, not the dot of
    velocities (aligned headings must have a *positive* velocity dot).
    """
    samples = trial_metrics.per_second(rows)
    previous, velocities, counts = {}, {}, defaultdict(int)
    for row in samples:
        t, robot, x, y, z = row[:5]
        prior = previous.get(robot)
        previous[robot] = row
        if prior is None or not 0 < t - prior[0] <= 2:
            continue
        dt = t - prior[0]
        v = ((x - prior[2]) / dt, (y - prior[3]) / dt)
        if math.hypot(*v) >= 0.05:
            velocities[(math.floor(t), robot)] = (row, v)
            counts[robot] += 1
    bouts, credited = {}, defaultdict(set)
    for tick in sorted({t for t, r in velocities}):
        moving = {r: value for (t, r), value in velocities.items() if t == tick}
        active = set()
        for robot, (row, v) in moving.items():
            for peer, (other, w) in moving.items():
                if peer == robot:
                    continue
                dx, dy = row[2] - other[2], row[3] - other[3]
                aligned = sum(a * b for a, b in zip(v, w)) >= math.cos(
                    math.pi / 6
                ) * math.hypot(*v) * math.hypot(*w)
                if (
                    math.dist(row[2:5], other[2:5]) <= 3
                    and dx * w[0] + dy * w[1] < 0
                    and aligned
                ):
                    key = robot, peer
                    active.add(key)
                    run = bouts.get(key, [])
                    if run and tick - run[-1] != 1:
                        run = []
                    run.append(tick)
                    bouts[key] = run
                    if len(run) >= 5:
                        credited[robot].update(run)
        for key in list(bouts):
            if key not in active:
                del bouts[key]
    return {
        r: metric(len(credited[r]) / n, "fraction", sample_count=n)
        for r, n in counts.items()
    }


def _lead(rows, drones, end=None):
    by_robot = defaultdict(list)
    for row in rows:
        if end is None or row[0] <= end:
            by_robot[row[1]].append(row)
    distances = {
        r: max(math.dist(row[2:5], samples[0][2:5]) for row in samples)
        for r, samples in by_robot.items()
    }
    ground = max((d for r, d in distances.items() if r not in drones), default=0)
    aerial = [d for r, d in distances.items() if r in drones]
    return metric(
        max(aerial) / ground if aerial and ground > 0 else None,
        "ratio",
        sample_count=sum(map(len, by_robot.values())),
        reason=(
            None if aerial and ground > 0 else "missing_aerial_or_zero_ground_progress"
        ),
    )


def _timing(events):
    values = defaultdict(list)
    for e in events:
        component = {"local_plan": "local", "selector_cycle": "selector"}.get(e["kind"])
        if component:
            values[component].append(e["payload"]["duration_ms"])
    summaries = {}
    for component, durations in values.items():
        ordered = sorted(durations)
        summaries[component] = dict(
            count=len(ordered),
            median_ms=statistics.median(ordered),
            p95_ms=ordered[math.ceil(0.95 * len(ordered)) - 1],
            max_ms=ordered[-1],
        )
    return metric(summaries or None, "ms", sample_count=sum(map(len, values.values())))


def _mesh(events):
    previous, totals, spans = {}, defaultdict(float), {}
    for e in events:
        if e["kind"] != "mesh":
            continue
        for src, destinations in e["payload"].items():
            for dst, channels in destinations.items():
                for channel, stats in channels.items():
                    flat = {k: v for k, v in stats.items() if k != "drops"}
                    flat.update(
                        {f"drops/{k}": v for k, v in stats.get("drops", {}).items()}
                    )
                    for counter, value in flat.items():
                        if (
                            type(value) not in (int, float)
                            or not math.isfinite(value)
                            or value < 0
                        ):
                            raise ValueError("invalid mesh counter")
                        key = (src, dst, channel, counter)
                        before = previous.get(key)
                        if before:
                            old, boot = before
                            totals[key] += (
                                value - old
                                if e["boot"] == boot and value >= old
                                else value
                            )
                        previous[key] = value, e["boot"]
                        span = spans.setdefault(key, [e["sim_s"], e["sim_s"]])
                        span[1] = e["sim_s"]
    records = []
    for key, (value, boot) in previous.items():
        start, end = spans[key]
        records.append(
            dict(
                source=key[0],
                destination=key[1],
                channel=key[2],
                counter=key[3],
                delta=totals[key] if end > start else None,
                rate_per_s=totals[key] / (end - start) if end > start else None,
            )
        )
    return metric(
        records or None,
        "counters",
        sample_count=sum(e["kind"] == "mesh" for e in events),
        reason="deltas_since_first_snapshot" if records else "no_evidence",
    )


def _execution(events, rows):
    result = {}
    terminals, active, intervals = [], {}, []
    unpaired_terminal = 0
    last = max([e["sim_s"] for e in events] + [r[0] for r in rows] + [0])
    for e in events:
        kind, p, t = e["kind"], e["payload"], e["sim_s"]
        if kind not in ("local_exec", "handover", "goal"):
            continue
        key = kind, p.get("route_id", p.get("goal_id"))
        if p["phase"] == "started":
            active[key] = t
        elif p["phase"] in ("reached", "failed", "cancelled"):
            # A held selector commitment can be retried with the same goal ID.
            # Count completed attempts, not unique commitment identities.
            if key in active:
                intervals.append((active.pop(key), t))
                terminals.append(p)
            else:
                unpaired_terminal += 1
    intervals.extend((t, last) for t in active.values())
    available = any(
        e["kind"]
        in ("local_exec", "handover", "goal", "local_request", "selector_request")
        for e in events
    )
    result["unpaired_terminal"] = metric(
        unpaired_terminal if available else None,
        "count",
        sample_count=len(terminals) + unpaired_terminal,
    )
    for phase in ("reached", "failed", "cancelled"):
        result[f"goals_{phase}"] = metric(
            sum(p["phase"] == phase for p in terminals) if available else None,
            "count",
            sample_count=len(terminals),
        )
    long = [p for p in terminals if p.get("route_length_m", 0) > 10]
    result["long_route_success"] = metric(
        sum(p["phase"] == "reached" for p in long) / len(long) if long else None,
        "fraction",
        sample_count=len(long),
        reason=None if long else "no_terminal_long_routes",
    )
    requests = [
        e["sim_s"] for e in events if e["kind"] in ("local_request", "selector_request")
    ]
    idle, stopped, distance, stop_count, slow, gaps = 0.0, 0.0, 0.0, 0, 0.0, False
    valid_time = 0.0
    boundaries = sorted(set(requests + [t for interval in intervals for t in interval]))
    for before, row in zip(rows, rows[1:]):
        dt = row[0] - before[0]
        if not 0 < dt <= 2:
            gaps = True
            slow = 0
            continue
        speed = math.dist(before[2:5], row[2:5]) / dt
        cuts = [before[0], *(t for t in boundaries if before[0] < t < row[0]), row[0]]
        for left, right in zip(cuts, cuts[1:]):
            duration = right - left
            executing = any(a <= left and right <= b for a, b in intervals)
            if executing:
                distance += speed * duration
                valid_time += duration
                if speed < 0.05:
                    prior = slow
                    slow += duration
                    if prior < 1 <= slow:
                        stopped += slow
                        stop_count += 1
                    elif prior >= 1:
                        stopped += duration
                else:
                    slow = 0
            else:
                slow = 0
                if requests and left >= min(requests):
                    idle += duration
                    valid_time += duration
    for name, value in (("idle_s", idle), ("stopped_s", stopped)):
        result[name] = metric(
            value if requests and valid_time else None,
            "s",
            sample_count=len(rows),
            complete=bool(requests and valid_time and not gaps),
            reason=(
                "trajectory_gaps_unknown"
                if gaps
                else (
                    None
                    if requests and valid_time
                    else "missing_request_execution_or_trajectory"
                )
            ),
        )
    result["stops_per_100m"] = metric(
        stop_count * 100 / distance if distance else None,
        "stops/100m",
        sample_count=len(rows),
        complete=bool(distance and not gaps),
        reason=(
            "trajectory_gaps_unknown"
            if gaps
            else (None if distance else "zero_or_unknown_executing_distance")
        ),
    )
    return result, intervals


def _session_metrics(events, rows, all_rows, drones, maps, robot, *, legacy=False):
    result = _empty_metrics()
    result.update(_trajectory_metrics(rows, max_gap=10 if legacy else 2, legacy=legacy))
    result.update(_execution(events, rows)[0])
    result.update(coverage_metrics(events))
    result["timing"] = _timing(events)
    result["mesh"] = _mesh(events)
    plans = [e["payload"] for e in events if e["kind"] == "local_plan"]
    lengths = [p["path_length_m"] for p in plans if p["outcome"] == "path"]
    # Every cycle that produced no path counts: no_path (the native producer's
    # no-local-target too), blocked and waiting_for_map. Waiting stays in the
    # acceptance ratio and is also reported on its own.
    result["no_path_ratio"] = metric(
        sum(p["outcome"] != "path" for p in plans) / len(plans) if plans else None,
        "fraction",
        sample_count=len(plans),
    )
    result["waiting_for_map_ratio"] = metric(
        (
            sum(p["outcome"] == "waiting_for_map" for p in plans) / len(plans)
            if plans
            else None
        ),
        "fraction",
        sample_count=len(plans),
    )
    result["median_path_length_m"] = metric(
        statistics.median(lengths) if lengths else None, "m", sample_count=len(lengths)
    )
    statuses = Counter(
        e["payload"]["status"]
        for e in events
        if e["kind"] in ("local_status", "selector_status")
    )
    result["statuses"] = metric(
        dict(statuses) if statuses else None,
        "counts",
        sample_count=sum(statuses.values()),
    )
    done = [e for e in events if e["kind"] == "done"]
    counts = [e["payload"].get("frontier_count") for e in done]
    result["suspected_done_with_frontiers"] = metric(
        (
            sum(n > 0 for n in counts)
            if counts and all(type(n) is int for n in counts)
            else None
        ),
        "count",
        source="proxy",
        sample_count=len(counts),
        reason="frontier_count_not_reachability_certificate",
    )
    result["drone_lead"] = _lead(all_rows, drones)
    if all_rows and max(r[0] for r in all_rows) - min(r[0] for r in all_rows) >= 600:
        result["drone_lead_600s"] = _lead(
            all_rows, drones, min(r[0] for r in all_rows) + 600
        )
    result["following_fraction"] = _following(all_rows).get(
        robot, metric(None, "fraction", reason="no_moving_samples")
    )
    result.update(maps.get("robots", {}).get(robot, {}))
    group = "aerial" if robot in drones else "ground"
    result["cell_overlap"] = maps.get(group, {}).get(
        "cell_overlap", metric(None, "fraction", reason="missing_independent_maps")
    )
    safety = [e for e in events if e["kind"] == "safety"]
    # A native planner stream proves execution instrumentation is present. A
    # legacy/empty archive cannot certify zero safety incidents.
    native = any(
        e["kind"] in ("local_plan", "selector_cycle", "local_exec", "handover")
        for e in events
    )
    _, intervals = _execution(
        [e for e in events if e["kind"] in ("local_exec", "handover")], rows
    )
    for name, category in (
        ("planner_tilt_count", "tilt"),
        ("collision_count", "collision"),
    ):
        matching = [e for e in safety if e["payload"]["type"] == category]
        if category == "tilt":
            matching = [
                e for e in matching if any(a <= e["sim_s"] <= b for a, b in intervals)
            ]
        known = native if category == "tilt" else native or safety
        result[name] = metric(
            len(matching) if known else None,
            "count",
            sample_count=len(safety),
            reason=None if known else "missing_native_safety_execution_evidence",
        )
    return result


def _legacy_counts(events, drones=("robot_4",)):
    ground = [e["payload"] for e in events if e["robot_id"] not in drones]
    aerial = [e["payload"] for e in events if e["robot_id"] in drones]
    histogram = Counter(p["poses"] for p in ground if p["poses"] > 0)
    mode = histogram.most_common(1)
    done = [
        e["payload"]["done_frontiers"]
        for e in events
        if e["payload"]["done_frontiers"] is not None
    ]
    values = dict(
        ground_requests=len(ground),
        zero_pose_requests=sum(p["poses"] == 0 for p in ground),
        pose_count_mode=mode[0][0] if mode else None,
        pose_count_mode_frequency=mode[0][1] if mode else None,
        poses_11_to_14=sum(11 <= p["poses"] <= 14 for p in ground),
        poses_at_least_25=sum(p["poses"] >= 25 for p in ground),
        drone_requests=len(aerial),
        home_unreachable=sum(p["home_unreachable"] for p in aerial),
        largest_done_frontier_count=max(done) if done else None,
    )
    return {
        name: metric(
            value if events else None,
            "poses" if name == "pose_count_mode" else "count",
            source="proxy",
            sample_count=len(events),
            reason="legacy_log_window",
        )
        for name, value in values.items()
    }


def _il3(run):
    events = [
        e
        for e in normalize_legacy_logs(run)
        if IL3_WINDOW[0] <= e["wall"] < IL3_WINDOW[1] + 1
    ]
    trajectories = defaultdict(list)
    for path in sorted(run.glob("*.log")):
        with path.open(errors="replace") as stream:
            for line in stream:
                match = POSITION.search(line)
                if not match:
                    continue
                t = trial_metrics.log_wall_s(line)
                if t is not None and IL3_WINDOW[0] <= t < IL3_WINDOW[1] + 1:
                    trajectories[match[1]].append(
                        (t, match[1], float(match[2]), float(match[3]), 0)
                    )
    robots = {}
    for robot in sorted({e["robot_id"] for e in events} | trajectories.keys()):
        score = _empty_metrics()
        score.update(
            _trajectory_metrics(sorted(trajectories[robot]), max_gap=10, legacy=True)
        )
        score.update(_legacy_counts([e for e in events if e["robot_id"] == robot]))
        robots[robot] = {"sessions": {"il3": score}}
    aggregate = _empty_metrics()
    aggregate.update(_legacy_counts(events))
    return dict(
        version=1,
        evidence_mode="il3",
        complete=False,
        reason="legacy_logs_no_sim_clock_or_coverage_provenance",
        metrics=aggregate,
        robots=robots,
    )


def _read_trajectory_strict(path):
    from tools.sim_trial import read_trajectory

    rows, pairs = read_trajectory(path)
    with path.open(newline="") as stream:
        count = sum(1 for _ in csv.DictReader(stream))
    if (
        len(rows) != count
        or any(
            not math.isfinite(value)
            for row in rows
            for value in (row[0], *row[2:])
            if value is not None
        )
        or any(not all(math.isfinite(v) for v in pair) for pair in pairs)
    ):
        raise ValueError("malformed or truncated trajectory")
    previous = {}
    for row in rows:
        if row[0] < previous.get(row[1], -math.inf):
            raise ValueError("trajectory clock rewind")
        previous[row[1]] = row[0]
    return rows, pairs


def _validate_run_paths(run):
    # Trial loaders are not archive sandboxes. Check first, including ancillary
    # files they may load, so a symlink cannot escape the supplied evidence.
    for path in run.rglob("*"):
        if path.is_symlink():
            raise ValueError(f"linked evidence path: {path}")


def _closure_landmarks(directory, start, robot, manifest):
    """Stable own-submap origins in surveyed world coordinates, not fused cells."""
    from autonomy.map_epochs import robot_run_id
    import gzip
    import hashlib
    import numpy as np
    from tools.sim_trial import world_from_component

    root = directory / robot
    if not all(
        p.exists()
        for p in (
            root / "source.json.gz",
            root / "index.json",
            directory / "fleet.json",
        )
    ):
        return None
    index = json.loads((root / "index.json").read_text())
    raw = gzip.decompress((root / "source.json.gz").read_bytes())
    if hashlib.sha256(raw).hexdigest() != index["source_sha256"]:
        raise ValueError("snapshot source hash mismatch")
    source = json.loads(raw)
    if source["snapshot_id"] != index["source_snapshot_id"]:
        raise ValueError("snapshot identity mismatch")
    fleet = json.loads((directory / "fleet.json").read_text())
    state = next((r for r in fleet.get("robots", []) if r["robot_id"] == robot), {})
    live = state.get("live_mapping") or {}
    calibration = start.get("world_from_navigation", {}).get(robot)
    if calibration is None or live.get("T_component_navigation") is None:
        return None
    transform = trial_metrics.se2_matrix(
        *world_from_component(calibration, live["T_component_navigation"])
    )
    points = {}
    epoch = manifest["robot_map_epochs"][int(robot.removeprefix("robot_"))]
    session = robot_run_id(manifest["mission_id"], robot, epoch)
    for source_manifest in source.get("manifests", []):
        if source_manifest["graph_revision"]["component_id"] != live.get(
            "component_id"
        ):
            continue
        for submap in source_manifest.get("submaps", []):
            identity = submap["submap_id"]
            if (
                identity.get("robot_id") != robot
                or identity.get("session_id") != session
            ):
                continue
            placement = np.asarray(submap["T_component_submap"], dtype=float)
            if placement.shape != (4, 4) or not np.isfinite(placement).all():
                raise ValueError("invalid landmark transform")
            key = json.dumps(identity, sort_keys=True)
            if key in points:
                raise ValueError("duplicate stable landmark")
            points[key] = (transform @ placement)[:3, 3].tolist()
    return points or None


def _closure_map_effect(run, manifest, delivered, until):
    start_path = run / "start.json"
    start = json.loads(start_path.read_text()) if start_path.exists() else {}
    robots = start.get("robots") or [
        f"robot_{i}" for i in range(len(manifest["robot_map_epochs"]))
    ]
    snapshots = []
    for directory in (run / "snapshots").glob("[0-9]*"):
        path = directory / "clock.json"
        if path.exists():
            t = json.loads(path.read_text()).get("sim_s")
            if type(t) in (int, float) and math.isfinite(t):
                snapshots.append((t, directory))
    before = sorted((p for p in snapshots if p[0] < delivered), reverse=True)
    after = sorted(p for p in snapshots if p[0] >= until)
    result = {}
    for robot in robots:
        item = dict(
            rms_displacement_m=None,
            max_displacement_m=None,
            landmark_count=None,
            before_sim_s=None,
            after_sim_s=None,
            complete=False,
            reason="missing_pre_or_post_injection_map",
            adoption=None,
        )
        result[robot] = item
        if not before or not after:
            continue
        a = _closure_landmarks(before[0][1], start, robot, manifest)
        b = _closure_landmarks(after[0][1], start, robot, manifest)
        common = set(a or {}) & set(b or {})
        if not common:
            item["reason"] = "missing_stable_landmarks_or_placement"
            continue
        distances = [math.dist(a[k], b[k]) for k in common]
        item.update(
            rms_displacement_m=math.sqrt(
                sum(d * d for d in distances) / len(distances)
            ),
            max_displacement_m=max(distances),
            landmark_count=len(distances),
            before_sim_s=before[0][0],
            after_sim_s=after[0][0],
            complete=True,
            reason=None,
        )
    return result


def closure_experiment(run: Path) -> dict:
    """Join a received registration to immutable Task-10 decisions and maps.

    No rejection after 60 simulated seconds remains unknown, not an acceptance.
    Landmark changes are observed map effects, not a claim of causal isolation.
    """
    from autonomy.cslam_closures import closure_id
    from tools.exploration_map_metrics import archive_files

    run = Path(run)
    _validate_run_paths(run)
    result = dict(
        experiment_id=None,
        delivered_sim_s=None,
        decision_sim_s=None,
        gate_decision=None,
        gnc_weight=None,
        trusted_weight=None,
        latency_s=None,
        latency_solver_rounds=None,
        rejected=None,
        robots={},
        complete=False,
        reason="missing_injection_manifest",
        reasons={},
    )
    path = run / "injection.json"
    if not path.exists():
        return result
    manifest = json.loads(path.read_text())
    result["experiment_id"] = manifest["experiment_id"]
    receipts, archives = [], []
    path = run / "injection-receipt.json"
    if path.exists():
        receipts.append(json.loads(path.read_text()))
    archives.extend(
        (str(p), json.loads(p.read_text()))
        for p in (run / "closure_records").rglob("*.json")
    )
    with archive_files(run) as files:
        for name, path in files.items():
            if "/injection_receipts/" in name and name.endswith(".json"):
                receipts.append(json.loads(path.read_text()))
            elif "/closure_records/" in name and name.endswith(".json"):
                archives.append((name, json.loads(path.read_text())))
    receipts = [
        r
        for r in receipts
        if r.get("evidence") == "mesh_rx"
        and r.get("experiment_id") == manifest["experiment_id"]
        and r.get("mission_id") == manifest["mission_id"]
        and r.get("robot_map_epochs") == manifest["robot_map_epochs"]
    ]
    unique = {json.dumps(r, sort_keys=True): r for r in receipts}
    if len(unique) > 1:
        raise ValueError("conflicting injection receipts")
    receipt = next(iter(unique.values()), None)
    delivered = receipt.get("sim_s") if receipt else None
    if type(delivered) not in (int, float) or not math.isfinite(delivered):
        result["reason"] = (
            "missing_delivery_receipt"
            if receipt is None
            else "missing_delivery_sim_time"
        )
        return result
    result["delivered_sim_s"] = delivered
    baseline = manifest["baseline"]
    # The gate canonicalizes key order, independently of the wire's sender.
    endpoints = sorted(
        [
            [baseline["robot0_id"], baseline["robot0_keyframe_id"]],
            [baseline["robot1_id"], baseline["robot1_keyframe_id"]],
        ]
    )
    records, orders, previous_orders = [], set(), set()
    for name, archive in archives:
        if (
            archive.get("mission_id") != manifest["mission_id"]
            or archive.get("robot_map_epochs") != manifest["robot_map_epochs"]
        ):
            continue
        for record in archive["records"]:
            t = record.get("sim_s")
            if type(t) not in (int, float) or not math.isfinite(t):
                continue
            order = record["solution_order"]
            if t < delivered:
                previous_orders.add(tuple(order))
            if not delivered <= t <= delivered + 60:
                continue
            orders.add(tuple(order))
            expected = closure_id(
                manifest["mission_id"], *endpoints, receipt["stamp_ns"], order
            )
            if record["id"] == expected and [record["from"], record["to"]] == endpoints:
                records.append((t, order, name, record))
    records.sort(key=lambda row: (row[0], row[1], row[2]))
    rejections = [
        row for row in records if row[3]["status"] in ("rejected_gate", "rejected_gnc")
    ]
    selected = rejections[0] if rejections else (records[-1] if records else None)
    result["reason"] = None if rejections else "no_rejection_within_60s"
    until = rejections[0][0] if rejections else delivered + 60
    result["robots"] = _closure_map_effect(run, manifest, delivered, until)
    if selected:
        t, order, _, record = selected
        result.update(
            decision_sim_s=t,
            gate_decision=record["gate_decision"],
            gnc_weight=(
                None if record["status"] == "rejected_gate" else record["gnc_weight"]
            ),
            trusted_weight=record["trusted_weight"],
            closure_id=record["id"],
            rejected=True if rejections else None,
        )
        if rejections:
            result["latency_s"] = t - delivered
            prior = receipt.get("solution_order")
            if prior is None:
                prior = max(
                    (p for p in previous_orders if p[1] == order[1]), default=None
                )
            # Lamport clocks are not round counters: certify only contiguous
            # recorded solves from the same optimizer; gaps remain unknown.
            if prior and prior[1] == order[1] and order[0] > prior[0]:
                expected = {(i, order[1]) for i in range(prior[0] + 1, order[0] + 1)}
                if expected <= orders:
                    result["latency_solver_rounds"] = len(expected)
        for robot, item in result["robots"].items():
            own = [row for row in records if f"/{robot}/" in row[2] and row[1] == order]
            if own:
                item["adoption"] = own[0][3]["adoption_status"]
    for field in (
        "delivered_sim_s",
        "decision_sim_s",
        "latency_s",
        "latency_solver_rounds",
        "gate_decision",
        "gnc_weight",
        "trusted_weight",
        "rejected",
    ):
        if result[field] is None:
            result["reasons"][field] = (
                "not_evaluated_by_gnc"
                if field == "gnc_weight" and result["gate_decision"] == "refused"
                else (
                    "missing_evidence" if result["reason"] is None else result["reason"]
                )
            )
    for item in result["robots"].values():
        if item["adoption"] is None:
            item["adoption_reason"] = "missing_per_robot_adoption"
    result["complete"] = bool(result["robots"]) and all(
        item["complete"] and item["adoption"] is not None
        for item in result["robots"].values()
    )
    if not result["complete"] and result["reason"] is None:
        result["reason"] = "missing_map_or_adoption_evidence"
    return result


def score_run(run: Path, *, evidence_mode: Literal["trial", "il3"] = "trial") -> dict:
    run = Path(run)
    if evidence_mode not in ("trial", "il3"):
        raise ValueError("unknown evidence mode")
    _validate_run_paths(run)
    maps = map_metrics(run)  # validate even archives without native telemetry
    if evidence_mode == "il3":
        return _il3(run)
    from tools.replay_bundle import replay_order, wall_to_sim_strict

    rows, pairs = (
        _read_trajectory_strict(run / "trajectory.csv")
        if (run / "trajectory.csv").exists()
        else ([], [])
    )
    start = (
        json.loads((run / "start.json").read_text())
        if (run / "start.json").exists()
        else {}
    )
    end = (
        json.loads((run / "end.json").read_text())
        if (run / "end.json").exists()
        else {}
    )
    lower, upper = start.get("sim_s", -math.inf), end.get("sim_s", math.inf)
    rows = sorted(r for r in rows if lower <= r[0] <= upper)
    events, identities = [], set()
    path = run / "exploration_events.jsonl"
    if path.exists():
        with path.open() as stream:
            for line in stream:
                e = validate_event(json.loads(line))
                identity = e["robot_id"], e["boot"], e["seq"]
                if identity in identities:
                    raise ValueError("duplicate exploration event")
                identities.add(identity)
                events.append(e)
    stats_path = run / "exploration_events_stats.json"
    if stats_path.exists() and json.loads(stats_path.read_text()).get(
        "warning_count", 0
    ):
        unknown = _empty_metrics()
        for item in unknown.values():
            item["reason"] = "truncated_exploration_telemetry"
        return dict(
            version=1,
            evidence_mode="trial",
            complete=False,
            reason="truncated_exploration_telemetry",
            metrics=unknown,
            robots={},
            maps=maps,
            closure_experiment=closure_experiment(run),
        )
    # Logs continue before/after the recorder's trial window. Discard those
    # null-stamped events before strict clock conversion; an unmappable event
    # inside the window still fails rather than certifying partial metrics.
    wall_lower = start.get("wall_s", -math.inf)
    wall_upper = end.get("wall_s", math.inf)
    events = [
        e
        for e in events
        if e["stamp"] is not None or wall_lower <= e["wall"] <= wall_upper
    ]
    events = [
        e
        for e in replay_order(events, wall_to_sim_strict(pairs))
        if lower <= e["sim_s"] <= upper
    ]
    drones = start.get("drones", [])
    # Reuse the existing report loader for recorder state fallback, while
    # keeping its planar/same-time/flight metrics distinct from this scorer.
    if (
        not rows
        and (run / "robot_states.jsonl").exists()
        and start.get("parameters", {}).get("minutes") is not None
    ):
        from scripts.drone_run_report import load_run

        records, _, _ = load_run(run)
        for record in records:
            pose, t = record.get("pose") or {}, record.get("sim_s")
            if (
                t is not None
                and lower <= t <= upper
                and all(k in pose for k in ("x", "y", "z"))
            ):
                rows.append((t, record["robot_id"], pose["x"], pose["y"], pose["z"]))
        rows.sort()
    robots = {}
    for robot in sorted({e["robot_id"] for e in events} | {r[1] for r in rows}):
        own = [e for e in events if e["robot_id"] == robot]
        sessions = list(
            dict.fromkeys(
                e["payload"]["session_id"] for e in own if "session_id" in e["payload"]
            )
        )
        if not sessions or any(
            e["kind"] == "goal" and "session_id" not in e["payload"] for e in own
        ):
            sessions.append("unattributed")
        # Session boundaries come from requests, not delayed old outputs.
        starts = {}
        for e in own:
            s = e["payload"].get("session_id", "unattributed")
            if e["kind"] in ("local_request", "selector_request"):
                starts.setdefault(s, e["sim_s"])
        for s in sessions:
            starts.setdefault(
                s,
                min(
                    (
                        e["sim_s"]
                        for e in own
                        if e["payload"].get("session_id", "unattributed") == s
                    ),
                    default=lower,
                ),
            )
        boundaries = sorted({t for s, t in starts.items() if s != "unattributed"})
        scores = {}
        for session in sessions:
            since = (
                starts[session]
                if len(boundaries) > 1 and session != "unattributed"
                else lower
            )
            until = (
                next((t for t in boundaries if t > since), upper)
                if len(boundaries) > 1 and session != "unattributed"
                else upper
            )
            selected = [
                e
                for e in own
                if e["payload"].get("session_id", "unattributed") == session
            ]
            if session != "unattributed":
                selected += [
                    e
                    for e in own
                    if "session_id" not in e["payload"]
                    and e["kind"] in ("safety", "done")
                    and since <= e["sim_s"] < until
                ]
                selected.sort(key=lambda e: e["sim_s"])
            window = [
                r
                for r in rows
                if since <= r[0] <= until and (until == upper or r[0] < until)
            ]
            scores[session] = _session_metrics(
                selected,
                [r for r in window if r[1] == robot],
                window,
                drones,
                maps if len(sessions) == 1 else {},
                robot,
            )
        robots[robot] = {"sessions": scores}
    aggregate = _empty_metrics()
    aggregate["timing"], aggregate["mesh"] = _timing(events), _mesh(events)
    aggregate["drone_lead"] = _lead(rows, drones)
    aggregate["ground_area_m2_per_robot_min"] = ground_area_per_robot_min(
        maps, [robot for robot in start.get("robots", []) if robot not in drones]
    )
    architecture = start.get(
        "exploration_architecture",
        start.get("parameters", {}).get("exploration_architecture"),
    )
    if architecture == "legacy":
        log_dir = run / "logs" if (run / "logs").exists() else run
        legacy = [
            e
            for e in normalize_legacy_logs(log_dir)
            if start.get("wall_s", -math.inf)
            <= e["wall"]
            <= end.get("wall_s", math.inf)
        ]
        aggregate.update(_legacy_counts(legacy, drones))
    return dict(
        version=1,
        evidence_mode="trial",
        complete=bool(events and rows and start and end),
        reason=(
            None
            if events and rows and start and end
            else "missing_native_events_or_trajectory_or_window"
        ),
        metrics=aggregate,
        robots=robots,
        maps=maps,
        closure_experiment=closure_experiment(run),
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--evidence-mode", choices=("trial", "il3"), default="trial")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    result = score_run(args.run, evidence_mode=args.evidence_mode)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
