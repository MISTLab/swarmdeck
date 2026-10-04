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
        no_path_ratio="fraction",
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
    terminals, active, intervals = {}, {}, []
    last = max([e["sim_s"] for e in events] + [r[0] for r in rows] + [0])
    for e in events:
        kind, p, t = e["kind"], e["payload"], e["sim_s"]
        if kind not in ("local_exec", "handover", "goal"):
            continue
        key = kind, p.get("route_id", p.get("goal_id"))
        if p["phase"] == "started":
            active.setdefault(key, t)
        elif p["phase"] in ("reached", "failed", "cancelled"):
            terminals.setdefault(key, p)
            if key in active:
                intervals.append((active.pop(key), t))
    intervals.extend((t, last) for t in active.values())
    available = any(
        e["kind"]
        in ("local_exec", "handover", "goal", "local_request", "selector_request")
        for e in events
    )
    for phase in ("reached", "failed", "cancelled"):
        result[f"goals_{phase}"] = metric(
            sum(p["phase"] == phase for p in terminals.values()) if available else None,
            "count",
            sample_count=len(terminals),
        )
    long = [p for p in terminals.values() if p.get("route_length_m", 0) > 10]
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
    result["timing"] = _timing(events)
    result["mesh"] = _mesh(events)
    plans = [e["payload"] for e in events if e["kind"] == "local_plan"]
    lengths = [p["path_length_m"] for p in plans if p["outcome"] == "path"]
    result["no_path_ratio"] = metric(
        sum(p["outcome"] == "no_path" for p in plans) / len(plans) if plans else None,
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
    architecture = start.get(
        "exploration_architecture",
        start.get("parameters", {}).get("exploration_architecture", "legacy"),
    )
    if architecture == "legacy" and not events:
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
