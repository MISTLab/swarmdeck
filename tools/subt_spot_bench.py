#!/usr/bin/env python3
"""Short repeatable single-Bunker SubT trials at known stall spots, and their score.

usage: python3 tools/subt_spot_bench.py run [--spots rock,ramp] [--runs 5]
           [--minutes 3] [--prefix spot] [--first 1] [--json OUT] [-- SIM_TRIAL_ARGS...]
       python3 tools/subt_spot_bench.py score RUN_DIR... [--minutes M] [--json OUT]

``run`` drives ``tools/sim_trial.py`` of this checkout once per spot and round
(round-robin, so every spot sees the same machine conditions), each trial
under ``flock /tmp/swarmdeck-sim.lock`` so other users of the simulator can
take the lock between trials. A spot is ``configs/1robot_subt_spot_<spot>.yaml``;
the robot spawns a short drive before the stall (``map.start_poses``, level
floor) and is driven in with a Navigate goal to ``spot.hazard`` (x, y, yaw:
the stalled robot's pose; sim_trial ``--drive-to``), so it arrives with a
built local map; the scored time starts at the Explore sent after the
drive-in. Its trial is labelled ``<prefix>-<spot>-r<round>`` and lands in
``sessions/sim-trials/<label>/`` (log beside it as ``<label>.log``); a trial
whose ``outcome.json`` exists is not run again. Arguments after ``--`` are
added to every sim_trial command (default ``--render gpu --odometry drift
--robot-poses cslam --no-record-replay``). Then every trial is scored.

``score`` scores any sim_trial run (spot or full) over its first ``--minutes``
(default: each run's own length) from the ground-truth trajectory:

- stall: time covered by stays of at least 30 s, a stay being a sample and the
  samples after it up to the first one more than 0.5 m from it (the scorer's
  longest-stay radius); a spot run's drive-in counts (its stall time also as
  ``drive_stall_s``, its stays in the longest stay). Distance, minimum z (a
  ramp descended to the -5 m level reads about -4.8) and coverage are
  ``subt_ground_score``'s, over the scored minutes only;
- tips: the adapter's ``tilt N° past the 25° limit ... cancelling the route``
  lines (terminal: ``exceeds the 30° terminal limit``), mapped onto the
  simulated clock through the recorder's wall/sim pairs; one tip is a burst of
  such lines, each within TIP_BURST_S of the one before (the adapter cancels
  every route the planner sends while the robot is still past the limit);
- progress: the farthest the robot got from its first pose, as a walk over the
  ground-truth floor (8-connected 0.5 m cells, no corner cutting);
- spot runs (configs with a ``spot`` block): arrived = the drive-in ended
  within 1 m of ``spot.hazard`` (``start.json`` ``drive_in``), entered = came
  within 2 m of ``spot.hazard``, passed = came within 2 m of
  ``spot.beyond``, left = was 5 m or more from the hazard after first
  entering;
- local planning: ``local_plan`` events in ``exploration_events.jsonl``,
  ``duration_ms`` p50/p95 and the blocked share; the first plan's lattice
  vertices and frontiers show the map the robot explores from.
"""

from __future__ import annotations

import argparse
import heapq
import json
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from tools import subt_ground_score as gt
from tools.sim_trial import read_trajectory

SPOT_PREFIX = "1robot_subt_spot_"
LOCK = "/tmp/swarmdeck-sim.lock"
TRIAL_ARGS = [
    "--render",
    "gpu",
    "--odometry",
    "drift",
    "--robot-poses",
    "cslam",
    "--no-record-replay",
]
STALL_S = 30.0
NEAR_M = 2.0  # entered / passed radius
LEFT_M = 5.0
TIP_BURST_S = 2.0  # the adapter repeats its tip line every ~0.5 s while past the limit
ADAPTER_LINE = r"\[(\d+\.\d+)\] \[[^]]*\]: \[([^]]+)\] "
TIP = re.compile(ADAPTER_LINE + r"tilt \d+° past the \d+° limit .*cancelling the route")
TERMINAL = re.compile(
    ADAPTER_LINE + r"tilt \d+° exceeds the \d+° terminal limit .*cancelling the route"
)
STEPS = [(dj, di) for dj in (-1, 0, 1) for di in (-1, 0, 1) if dj or di]


# ----------------------------------------------------------------- pure logic


def stall_intervals(t, xy, radius=gt.STUCK_RADIUS_M, min_s=STALL_S):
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


def scored_track(rows, robot, t0, window, drive_sent_s=None):
    """``(t, xy)`` of ``robot`` (t from ``t0``) over the stall-scored span:
    from ``drive_sent_s`` (the drive-in's goal, negative t) or ``t0`` to
    ``window`` s after ``t0``. ``rows`` are ``read_trajectory`` rows."""
    begin = t0 if drive_sent_s is None else min(t0, drive_sent_s)
    kept = sorted(
        (r[0] - t0, r[2], r[3])
        for r in rows
        if r[1] == robot and begin <= r[0] <= t0 + window
    )
    a = np.array(kept, dtype=float).reshape(-1, 3)
    return a[:, 0], a[:, 1:3]


def floor_distance(floor, x, y):
    """Walking distance (m) over ``floor`` cells from the cell of ``(x, y)``
    to every cell: 8-connected, a diagonal step only where both cells it
    cuts are floor too; inf where unreachable."""
    i0, j0 = gt.cell_of(x, y)
    dist = np.full(floor.shape, np.inf)
    if not floor[j0, i0]:
        return dist
    dist[j0, i0] = 0.0
    queue = [(0.0, j0, i0)]
    ny, nx = floor.shape
    diagonal = gt.RES * 2**0.5
    while queue:
        d, j, i = heapq.heappop(queue)
        if d > dist[j, i]:
            continue
        for dj, di in STEPS:
            jj, ii = j + dj, i + di
            if not (0 <= jj < ny and 0 <= ii < nx and floor[jj, ii]):
                continue
            if dj and di and not (floor[j, ii] and floor[jj, i]):
                continue
            nd = d + (diagonal if dj and di else gt.RES)
            if nd < dist[jj, ii]:
                dist[jj, ii] = nd
                heapq.heappush(queue, (nd, jj, ii))
    return dist


def tilt_events(lines, pattern, robot, wall_sim_pairs, t0):
    """Times (s from ``t0`` on the simulated clock) of the ``pattern`` log
    lines of ``robot``; wall stamps map onto the simulated clock by linear
    interpolation of the recorder's ``(wall_s, sim_s)`` pairs."""
    pairs = np.array(sorted(wall_sim_pairs), dtype=float).reshape(-1, 2)
    times = []
    for line in lines:
        match = pattern.search(line)
        if match and match.group(2) == robot and len(pairs):
            sim_s = np.interp(float(match.group(1)), pairs[:, 0], pairs[:, 1])
            times.append(float(sim_s) - t0)
    return times


def bursts(times, gap=None):
    """The first time of each run of ``times`` whose successive gaps are at
    most ``gap`` (default TIP_BURST_S)."""
    gap = TIP_BURST_S if gap is None else gap
    return [t for k, t in enumerate(times) if k == 0 or t - times[k - 1] > gap]


def percentile(values, q):
    return round(float(np.percentile(values, q)), 1) if len(values) else None


# ---------------------------------------------------------------------- score


def run_config(run: Path) -> tuple[str, dict]:
    start = json.loads((run / "start.json").read_text())
    path = Path(start["parameters"]["SWARMDECK_CONFIG"])
    config = yaml.safe_load((REPO / "configs" / path.name).read_text())
    return config.get("name") or path.stem, config


def local_plans(run: Path, t0: float, end: float):
    durations, causes, first = [], Counter(), None
    path = run / "exploration_events.jsonl"
    if not path.exists():
        return durations, causes, first
    with path.open() as stream:
        for line in stream:
            if '"local_plan"' not in line:
                continue
            try:
                event = json.loads(line)
            except ValueError:
                continue
            if event.get("kind") != "local_plan" or not t0 <= event["stamp"] <= end:
                continue
            payload = event["payload"]
            first = first or payload
            durations.append(float(payload["duration_ms"]))
            if payload.get("outcome") != "path":
                causes[payload.get("blocked_cause") or payload.get("outcome")] += 1
    return durations, causes, first


def score(run: Path, floor, minutes=None) -> dict:
    name, config = run_config(run)
    start = json.loads((run / "start.json").read_text())
    if minutes is None:
        minutes = float(start["parameters"]["minutes"])
    base = gt.score_run(run, floor, 10.0, minutes)
    tracks, *_ = gt.read_tracks(run)
    robot, track = next(iter(gt.first_minutes(tracks, minutes).items()))
    t, xy = track[:, 0], track[:, 1:3]

    t0 = float(start.get("exploration_start_sim_s", start["sim_s"]))
    window = minutes * 60.0
    trajectory = run / "recorder" / "trajectory.csv"
    if not trajectory.exists():
        trajectory = run / "trajectory.csv"
    rows, pairs = read_trajectory(trajectory)
    # A spot run's drive-in is scored with it: its stays count as stall.
    drive = start.get("drive_in") or {}
    stall_t, stall_xy = scored_track(rows, robot, t0, window, drive.get("sent_sim_s"))
    stalls = stall_intervals(stall_t, stall_xy)
    motion = base["robots"][robot]
    lines = []
    for log in sorted((run / "logs").glob("*-sim-1.log")):
        lines += log.read_text(errors="replace").splitlines()
    lines_tip = [
        s for s in tilt_events(lines, TIP, robot, pairs, t0) if 0 <= s <= window
    ]
    tips = bursts(lines_tip)
    terminal = bursts(
        [s for s in tilt_events(lines, TERMINAL, robot, pairs, t0) if 0 <= s <= window]
    )

    walk = floor_distance(floor, *xy[0])
    cells = np.array([gt.cell_of(x, y) for x, y in xy])
    inside = (cells[:, 0] >= 0) & (cells[:, 0] < gt.NX) & (cells[:, 1] >= 0)
    inside &= cells[:, 1] < gt.NY
    reached = walk[cells[inside, 1], cells[inside, 0]]
    reached = reached[np.isfinite(reached)]

    durations, causes, first = local_plans(run, t0, t0 + window)
    result = {
        "run": str(run),
        "config": name,
        "spot": name.removeprefix(SPOT_PREFIX)
        if name.startswith(SPOT_PREFIX)
        else None,
        "minutes": minutes,
        "duration_s": round(float(t[-1]), 1),
        "stall_s": round(sum(b - a for a, b in stalls), 1),
        "drive_stall_s": round(sum(min(b, 0.0) - a for a, b in stalls if a < 0), 1),
        "stalls": [(round(a, 1), round(b, 1)) for a, b in stalls],
        "stall_positions": [
            [round(float(v), 1) for v in stall_xy[np.searchsorted(stall_t, a)]]
            for a, _ in stalls
        ],
        "longest_stay_s": round(gt.longest_stay(stall_t, stall_xy), 1),
        "distance_m": motion["distance_m"],
        "min_z": motion["min_z"],
        "coverage_pct": base["coverage_pct"],
        "progress_m": round(float(reached.max()), 1) if len(reached) else 0.0,
        "tips": len(tips),
        "tip_lines": len(lines_tip),
        "tip_times_s": [round(s, 1) for s in tips],
        "terminal_trips": len(terminal),
        "plans": len(durations),
        "blocked_pct": (
            round(100 * sum(causes.values()) / len(durations), 1) if durations else None
        ),
        "blocked_causes": dict(causes.most_common()),
        "plan_ms_p50": percentile(durations, 50),
        "plan_ms_p95": percentile(durations, 95),
        "plan_ms": durations,
        "first_plan_vertices": ((first or {}).get("counts") or {}).get(
            "lattice_vertices"
        ),
        "first_plan_frontiers": (first or {}).get("frontier_count"),
        "arrived": drive.get("arrived"),
        "arrival_m": drive.get("distance_m"),
        "drive_s": round(drive["ended_sim_s"] - drive["sent_sim_s"], 1)
        if drive
        else None,
    }
    spot = config.get("spot")
    if spot:
        hazard = np.hypot(*(xy - (spot["hazard"]["x"], spot["hazard"]["y"])).T)
        beyond = np.hypot(*(xy - (spot["beyond"]["x"], spot["beyond"]["y"])).T)
        entered = hazard <= NEAR_M
        first = int(entered.argmax()) if entered.any() else None
        result.update(
            entered=bool(entered.any()),
            passed=bool((beyond <= NEAR_M).any()),
            left=bool(first is not None and (hazard[first:] >= LEFT_M).any()),
        )
    return result


def summarise(results) -> dict:
    durations = [d for r in results for d in r["plan_ms"]]
    spot = [r for r in results if "entered" in r]

    def share(key):
        return round(100 * sum(r[key] for r in spot) / len(spot)) if spot else None

    blocked = sum(sum(r["blocked_causes"].values()) for r in results)
    driven = [r for r in results if r.get("arrived") is not None]
    return {
        "arrived": sum(bool(r.get("arrived")) for r in results),
        "arrived_pct": round(100 * sum(bool(r["arrived"]) for r in driven) / len(driven))
        if driven
        else None,
        "runs": len(results),
        "stall_s_total": round(sum(r["stall_s"] for r in results), 1),
        "drive_stall_s_total": round(sum(r["drive_stall_s"] for r in results), 1),
        "stall_s_mean": round(float(np.mean([r["stall_s"] for r in results])), 1),
        "stall_s": [r["stall_s"] for r in results],
        "longest_stay_s_max": max(r["longest_stay_s"] for r in results),
        "longest_stay_s_median": round(
            float(np.median([r["longest_stay_s"] for r in results])), 1
        ),
        "entered_pct": share("entered"),
        "passed_pct": share("passed"),
        "left_pct": share("left"),
        "tips": sum(r["tips"] for r in results),
        "terminal_trips": sum(r["terminal_trips"] for r in results),
        "progress_m_median": round(
            float(np.median([r["progress_m"] for r in results])), 1
        ),
        "distance_m_mean": round(float(np.mean([r["distance_m"] for r in results])), 1),
        "coverage_pct_mean": round(
            float(np.mean([r["coverage_pct"] for r in results])), 2
        ),
        "plans": len(durations),
        "blocked_pct": round(100 * blocked / len(durations), 1) if durations else None,
        "plan_ms_p50": percentile(durations, 50),
        "plan_ms_p95": percentile(durations, 95),
    }


def fmt(value, spec="{}"):
    return "-" if value is None else spec.format(value)


def report(results) -> dict:
    groups: dict[str, list] = {}
    for r in results:
        groups.setdefault(r["spot"] or r["config"], []).append(r)
    print(
        f"{'run':<34}{'arr_m':>6}{'vtx':>5}{'stall_s':>8}{'stay_s':>7}{'dist_m':>7}{'prog_m':>7}"
        f"{'min_z':>6}{'cov%':>6}"
        f"{'tips':>5}{'term':>5}{'in':>4}{'pass':>5}{'left':>5}{'blk%':>6}{'p50':>6}{'p95':>6}"
    )
    for r in results:
        flags = [fmt(r.get(k), "{:d}") for k in ("entered", "passed", "left")]
        print(
            f"{Path(r['run']).name:<34}{fmt(r['arrival_m'], '{:.1f}'):>6}"
            f"{fmt(r['first_plan_vertices']):>5}{r['stall_s']:>8.0f}{r['longest_stay_s']:>7.0f}"
            f"{r['distance_m']:>7.0f}{r['progress_m']:>7.1f}{r['min_z']:>6.1f}"
            f"{r['coverage_pct']:>6.2f}"
            f"{r['tips']:>5}{r['terminal_trips']:>5}{flags[0]:>4}{flags[1]:>5}{flags[2]:>5}"
            f"{fmt(r['blocked_pct'], '{:.0f}'):>6}{fmt(r['plan_ms_p50'], '{:.0f}'):>6}"
            f"{fmt(r['plan_ms_p95'], '{:.0f}'):>6}"
        )
    summaries = {name: summarise(rs) for name, rs in groups.items()}
    total = summarise(results)
    print(
        f"\n{'spot':<20}{'runs':>5}{'arr%':>5}{'stall_s':>9}{'drive':>6}{'mean':>7}{'stay_max':>9}"
        f"{'stay_med':>9}"
        f"{'in%':>5}{'pass%':>6}{'left%':>6}{'tips':>5}{'term':>5}{'prog_m':>7}"
        f"{'blk%':>6}{'p50':>6}{'p95':>6}"
    )
    for name, s in [*summaries.items(), ("TOTAL", total)]:
        print(
            f"{name:<20}{s['runs']:>5}{fmt(s['arrived_pct']):>5}{s['stall_s_total']:>9.0f}"
            f"{s['drive_stall_s_total']:>6.0f}"
            f"{s['stall_s_mean']:>7.0f}"
            f"{s['longest_stay_s_max']:>9.0f}{s['longest_stay_s_median']:>9.0f}"
            f"{fmt(s['entered_pct']):>5}{fmt(s['passed_pct']):>6}{fmt(s['left_pct']):>6}"
            f"{s['tips']:>5}{s['terminal_trips']:>5}{s['progress_m_median']:>7.1f}"
            f"{fmt(s['blocked_pct'], '{:.0f}'):>6}{fmt(s['plan_ms_p50'], '{:.0f}'):>6}"
            f"{fmt(s['plan_ms_p95'], '{:.0f}'):>6}"
        )
    return {"spots": summaries, "total": total}


def score_runs(runs, minutes, json_out):
    mesh = gt.resolve_mesh(None)
    if not mesh.is_file():
        sys.exit(f"no mesh at {mesh}; set {gt.MESH_ENV}")
    floor = gt.ground_truth(mesh)[1].any(2)
    results = []
    for run in runs:
        try:
            results.append(score(run, floor, minutes))
        except (OSError, ValueError, KeyError) as error:
            print(f"{run}: not scored: {error}", file=sys.stderr)
    if not results:
        sys.exit("no run scored")
    summary = report(results)
    if json_out:
        for r in results:
            r.pop("plan_ms")
        json_out.write_text(json.dumps({**summary, "runs": results}, indent=2) + "\n")


# ------------------------------------------------------------------------ run


def spot_names():
    configs = (REPO / "configs").glob(f"{SPOT_PREFIX}*.yaml")
    return sorted(p.stem.removeprefix(SPOT_PREFIX) for p in configs)


def spot_config(spot: str) -> dict:
    return yaml.safe_load((REPO / "configs" / f"{SPOT_PREFIX}{spot}.yaml").read_text())


def run_trials(a, extra):
    spots = a.spots.split(",") if a.spots else spot_names()
    unknown = set(spots) - set(spot_names())
    if unknown:
        sys.exit(f"no config for spots {sorted(unknown)}; have {spot_names()}")
    trials = REPO / "sessions" / "sim-trials"
    trials.mkdir(parents=True, exist_ok=True)
    runs = []
    for round_ in range(a.first, a.first + a.runs):
        for spot in spots:
            label = f"{a.prefix}-{spot}-r{round_}"
            run = trials / label
            runs.append(run)
            if (run / "outcome.json").exists():
                print(f"{label}: done before, kept", flush=True)
                continue
            command = ["flock", LOCK, sys.executable, "-u", "tools/sim_trial.py"]
            command += ["run", "--scenario", f"configs/{SPOT_PREFIX}{spot}.yaml"]
            command += ["--minutes", f"{a.minutes:g}", "--label", label]
            command += extra or TRIAL_ARGS
            hazard = spot_config(spot)["spot"]["hazard"]
            if "yaw" in hazard:
                command += [
                    "--drive-to",
                    f"{hazard['x']},{hazard['y']},{hazard['yaw']}",
                ]
            print(f"{label}: running", flush=True)
            with (trials / f"{label}.log").open("w") as log:
                code = subprocess.run(
                    command, check=False, cwd=REPO, stdout=log, stderr=subprocess.STDOUT
                ).returncode
            print(f"{label}: exit {code}", flush=True)
    score_runs([r for r in runs if (r / "start.json").exists()], a.minutes, a.json)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    extra = None
    if "--" in argv:
        extra, argv = argv[argv.index("--") + 1 :], argv[: argv.index("--")]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="command", required=True)
    run = sub.add_parser("run", help="run spot trials, then score them")
    run.add_argument(
        "--spots", help=f"comma-separated (default: all of {spot_names()})"
    )
    run.add_argument("--runs", type=int, default=5, help="rounds (default 5)")
    run.add_argument("--first", type=int, default=1, help="first round number")
    run.add_argument("--minutes", type=float, default=3.0, help="simulated minutes")
    run.add_argument("--prefix", default="spot", help="label prefix")
    run.add_argument("--json", type=Path, metavar="OUT")
    scored = sub.add_parser("score", help="score sim_trial runs")
    scored.add_argument("runs", nargs="+", type=Path, metavar="RUN_DIR")
    scored.add_argument("--minutes", type=float, help="default: each run's length")
    scored.add_argument("--json", type=Path, metavar="OUT")
    a = ap.parse_args(argv)
    if a.command == "run":
        run_trials(a, extra)
    else:
        if extra:
            ap.error("arguments after -- only apply to run")
        score_runs(a.runs, a.minutes, a.json)


if __name__ == "__main__":
    main()
