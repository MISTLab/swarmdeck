#!/usr/bin/env python3
"""Return Home from chosen places of the SubT Finals world, one robot a trial, and its score.

usage: python3 tools/subt_home_bench.py run [--locations stem,far_branch] [--prefix home]
           [--minutes 0.1] [--hold-lock] [--json OUT] [-- SIM_TRIAL_ARGS...]
       python3 tools/subt_home_bench.py score RUN_DIR... [--json OUT]

``run`` drives ``tools/sim_trial.py`` of this checkout once per location of
``configs/subt_home_bench.yaml``, each trial under ``flock
/tmp/swarmdeck-sim.lock`` so other users of the simulator can take the lock
between trials (``--hold-lock``: the lock is taken once, for all of them: on
a busy machine every trial otherwise queues again). The robot starts parked in its hangar slot and is driven out
along the location's route, pose by pose (sim_trial ``--drive-to``, each pose
facing the next), so it arrives with the map and the trail of having driven
there; it then explores for ``--minutes`` (default 0.1: six seconds, the
Explore and Stop an operator sends before Home) and is sent Return Home
(sim_trial ``--home``). A trial is labelled ``<prefix>-<location>`` and lands
in ``sessions/sim-trials/<label>/`` (log beside it as ``<label>.log``); a
trial whose ``outcome.json`` exists is not run again. Arguments after ``--``
replace the default sim_trial arguments (``--render gpu --odometry drift
--robot-poses cslam --no-record-replay``). Then every trial is scored.

``score`` scores the Home phase of any sim_trial run with one robot and
``--home``, by ``tools/subt_ground_score.py``'s rules (ground truth: home is
within 1.0 m of the start pose, half the hangar's slot pitch, in time within
30 s plus the trail distance at 0.5 m/s), and adds:

- start: whether the drive-in arrived, and how far from home the robot was
  at the command (ground truth);
- end error by ground truth and by the robot's own belief, and how far from
  the true start pose its map placed the home keyframe;
- the navigation status the robot ended with, when it reported it, and the
  failure it reported;
- tips during the phase (the adapter's ``tilt N° past the 25° limit`` lines,
  one per burst), and local planning in it: ``local_plan`` ``duration_ms``
  p50/p95 and the blocked share with its causes.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import math
import subprocess
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from tools import subt_ground_score as gt
from tools import subt_spot_bench as spot

BENCH = REPO / "configs" / "subt_home_bench.yaml"
# Simulated seconds allowed for a drive or a way home of ``length`` metres:
# two minutes plus the length at a third of a metre a second, within
# sim_trial's 20 minutes.
ALLOWED_S = (120.0, 3.0, 1200.0)


# ----------------------------------------------------------------- pure logic


def drive_poses(route, count):
    """The first ``count`` points of ``route`` (x, y) as poses (x, y, yaw),
    each facing the next, the last as the one before it."""
    points = [tuple(map(float, p)) for p in route[:count]]
    if len(points) < count or count < 1:
        raise ValueError(f"route has {len(route)} poses, not {count}")
    yaws = [
        math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(points, points[1:])
    ]
    yaws.append(yaws[-1] if yaws else 0.0)
    return [(x, y, yaw) for (x, y), yaw in zip(points, yaws)]


def route_length(start, poses):
    """Metres from ``start`` (x, y) through ``poses``."""
    points = [tuple(start)] + [p[:2] for p in poses]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def allowed_s(length):
    base, per_metre, most = ALLOWED_S
    return min(most, base + per_metre * length)


# ---------------------------------------------------------------------- score


def score(run: Path) -> dict:
    recording = gt.read_tracks(run)
    home = gt.score_home(run, recording)
    if home is None:
        raise ValueError("no home.json: not a --home run")
    if len(home["robots"]) != 1:
        raise ValueError(f"{len(home['robots'])} robots: score it with subt_ground_score")
    ((robot, row),) = home["robots"].items()
    start = json.loads((run / "start.json").read_text())
    phase = json.loads((run / "home.json").read_text())
    begin, end = float(phase["command_sim_s"]), float(phase["end_sim_s"])
    durations, causes, _ = spot.local_plans(run, begin, end)
    logs = sorted((run / "logs").glob("*-sim-1.log"))
    lines = logs[0].read_text(errors="replace").splitlines() if logs else []
    tips = [
        t
        for t in spot.bursts(
            sorted(
                spot.tilt_events(lines, spot.TIP, robot, recording.clock_pairs, begin)
            )
        )
        if 0.0 <= t <= end - begin
    ]
    track = recording.tracks[robot]
    at = track[track[:, 0] <= begin - recording.t0]
    drive = start.get("drive_in") or {}
    return {
        "run": str(run),
        "arrived": drive.get("arrived"),
        "start": [round(float(v), 1) for v in at[-1, 1:4]] if len(at) else None,
        **row,
        "ended": home["ended"],
        "tips": len(tips),
        "plans": len(durations),
        "plan_ms_p50": spot.percentile(durations, 50),
        "plan_ms_p95": spot.percentile(durations, 95),
        "blocked_pct": (
            round(100.0 * sum(causes.values()) / len(durations), 1)
            if durations
            else None
        ),
        "blocked_causes": dict(causes),
    }


COLUMNS = [
    ("arrived", "arr", "{:d}", 4),
    ("straight_m", "line_m", "{:.0f}", 7),
    ("trail_m", "trail_m", "{:.0f}", 8),
    ("reached", "home", "{:d}", 5),
    ("time_s", "time_s", "{:.0f}", 7),
    ("bound_s", "bound_s", "{:.0f}", 8),
    ("path_ratio", "ratio", "{:.2f}", 6),
    ("end_distance_m", "end_m", "{:.2f}", 7),
    ("belief_end_m", "belief", "{:.2f}", 7),
    ("keyframe_error_m", "keyfr", "{:.2f}", 6),
    ("reported", "reported", "{}", 10),
    ("reported_s", "at_s", "{:.0f}", 6),
    ("tips", "tips", "{}", 5),
    ("blocked_pct", "blk%", "{:.0f}", 5),
    ("plan_ms_p50", "p50", "{:.0f}", 5),
    ("plan_ms_p95", "p95", "{:.0f}", 5),
]


def report(results) -> dict:
    print(f"{'run':<28}" + "".join(f"{head:>{w}}" for _, head, _, w in COLUMNS))
    for r in results:
        cells = [
            "-" if r[key] is None else spec.format(r[key]) for key, _, spec, _ in COLUMNS
        ]
        print(
            f"{Path(r['run']).name:<28}"
            + "".join(f"{c:>{w}}" for c, (_, _, _, w) in zip(cells, COLUMNS))
        )
    for r in results:
        if not r["reached"]:
            print(f"  not home {Path(r['run']).name}: {r['failure']}")
    ends = [r["end_distance_m"] for r in results if r["reached"]]
    summary = {
        "runs": len(results),
        "home": sum(r["reached"] for r in results),
        "in_time": sum(r["in_time"] for r in results),
        "end_m_worst_of_home": max(ends) if ends else None,
        "tips": sum(r["tips"] for r in results),
    }
    print(
        f"\n{summary['home']} of {summary['runs']} home, {summary['in_time']} in time; "
        f"{summary['tips']} tips"
    )
    return summary


def score_runs(runs, json_out):
    results = []
    for run in runs:
        try:
            results.append(score(run))
        except (OSError, ValueError, KeyError) as error:
            print(f"{run}: not scored: {error}", file=sys.stderr)
    if not results:
        sys.exit("no run scored")
    summary = report(results)
    if json_out:
        json_out.write_text(json.dumps({**summary, "runs": results}, indent=2) + "\n")


# ------------------------------------------------------------------------ run


def bench() -> dict:
    return yaml.safe_load(BENCH.read_text())


def trial_command(location: str, label: str, minutes: float, extra) -> list[str]:
    """The ``flock ... sim_trial.py run`` command of ``location``."""
    data = bench()
    place = data["locations"][location]
    route = data["routes"][place["route"]]
    scenario = REPO / "configs" / f"{route['scenario']}.yaml"
    parked = yaml.safe_load(scenario.read_text())["map"]["start_poses"]["robot_0"]
    poses = drive_poses(route["poses"], int(place["poses"]))
    length = route_length((parked["x"], parked["y"]), poses)
    command = ["flock", spot.LOCK, sys.executable, "-u", "tools/sim_trial.py", "run"]
    command += ["--scenario", f"configs/{scenario.name}", "--label", label]
    # The archival maps are not scored here.
    command += ["--minutes", f"{minutes:g}", "--archive-wait", "0"]
    command += ["--drive-timeout", f"{allowed_s(length):.0f}"]
    command += ["--home", f"{allowed_s(length):.0f}"]
    for x, y, yaw in poses:
        # One argument: a pose that begins with a minus sign is no option.
        command.append(f"--drive-to={x:g},{y:g},{yaw:.3f}")
    return command + list(extra or spot.TRIAL_ARGS)


def run_trials(a, extra):
    known = list(bench()["locations"])
    locations = a.locations.split(",") if a.locations else known
    unknown = set(locations) - set(known)
    if unknown:
        sys.exit(f"no location {sorted(unknown)}; have {known}")
    trials = REPO / "sessions" / "sim-trials"
    trials.mkdir(parents=True, exist_ok=True)
    runs = []
    held = None
    if a.hold_lock:
        held = open(spot.LOCK, "a")
        fcntl.flock(held, fcntl.LOCK_EX)
    for location in locations:
        label = f"{a.prefix}-{location}"
        run = trials / label
        runs.append(run)
        if (run / "outcome.json").exists():
            print(f"{label}: done before, kept", flush=True)
            continue
        print(f"{label}: running", flush=True)
        command = trial_command(location, label, a.minutes, extra)
        with (trials / f"{label}.log").open("w") as log:
            code = subprocess.run(
                command[2:] if held else command,
                check=False,
                cwd=REPO,
                stdout=log,
                stderr=subprocess.STDOUT,
            ).returncode
        print(f"{label}: exit {code}", flush=True)
    if held:
        held.close()
    score_runs([r for r in runs if (r / "home.json").exists()], a.json)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    extra = None
    if "--" in argv:
        extra, argv = argv[argv.index("--") + 1 :], argv[: argv.index("--")]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="command", required=True)
    run = sub.add_parser("run", help="run Home trials, then score them")
    run.add_argument("--locations", help="comma-separated (default: all)")
    run.add_argument("--minutes", type=float, default=0.1, help="explored first")
    run.add_argument("--prefix", default="home", help="label prefix")
    run.add_argument(
        "--hold-lock", action="store_true", help="one lock for all the trials"
    )
    run.add_argument("--json", type=Path, metavar="OUT")
    scored = sub.add_parser("score", help="score sim_trial --home runs")
    scored.add_argument("runs", nargs="+", type=Path, metavar="RUN_DIR")
    scored.add_argument("--json", type=Path, metavar="OUT")
    a = ap.parse_args(argv)
    if a.command == "run":
        run_trials(a, extra)
    else:
        if extra:
            ap.error("arguments after -- only apply to run")
        score_runs(a.runs, a.json)


if __name__ == "__main__":
    main()
