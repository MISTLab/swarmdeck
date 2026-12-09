#!/usr/bin/env python3
"""Two ground robots in each other's way in the SubT Finals world, and the score.

usage: tools/sim_slot.sh python3 tools/subt_peer_bench.py run SCENARIO LABEL [-- SIM_TRIAL_ARGS...]
       python3 tools/subt_peer_bench.py score RUN_DIR... [--json OUT]

``run`` is one ``tools/sim_trial.py`` trial of SCENARIO (a config with a
``peer_bench`` block, ``configs/2robot_subt_peer_*.yaml``) in this process;
the caller holds the simulation slot. Instead of sim_trial's single
``--drive-to`` robot, every robot with a goal in ``peer_bench.goals`` (world
x, y, yaw; ``delay_s`` simulated seconds after the first) is sent it as a
Navigate goal, and the drive ends when each has arrived (navigation succeeded,
or ended within 1 m of the goal) or ``drive_timeout_s`` simulated seconds have
passed. A robot whose navigation has stayed failed for RESEND_S simulated
seconds is sent its goal again, as an operator would (a stop for another
robot reports "failed" only while the robot holds, under 5 s). Then, as every
sim_trial run, six seconds of Explore and the final map snapshot, and with
``home_s`` the Home phase (``--home``). Arguments after ``--`` replace the
default sim_trial arguments.

``score`` reads the ground truth of each run (``trajectory.csv``) over its
drive and its Home phase; of any other sim_trial run (a fleet run) over its
exploration and its Home phase, ground robots only:

- separation: the least distance between the robots' centres, and between
  their bodies (the chassis rectangles of ``autonomy/peer_mask.py``, turned by
  the ground-truth yaw); a body gap of 0 is contact;
- per robot: the seconds it stood (< 0.05 m/s) within 3 m of the other, whether
  it reached its goal (within 1 m at the phase's end) and when, the routes its
  adapter cancelled for the other robot and the times it gave way to it
  (``logs/*-sim-1.log``), and the navigation failures it reported that were
  not such a stop (``robot_states.jsonl``);
- ghosts: in each robot's last saved planner grid, the occupied voxels inside
  the other robot's body at each place it stood for STAND_S or longer and has
  left since.
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import re
import sys
import time
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from adapters.peer_separation import is_peer_stop  # noqa: E402
from autonomy.peer_mask import PEER_BODY_PROFILES  # noqa: E402
from tools import sim_trial  # noqa: E402
from tools import subt_ground_score as gt  # noqa: E402

TRIAL_ARGS = [
    "--render",
    "gpu",
    "--odometry",
    "drift",
    "--robot-poses",
    "cslam",
    "--no-record-replay",
    "--minutes",
    "0.1",
]
# A navigation that has stayed failed this long (simulated s) has ended; the
# goal is sent again.
RESEND_S = 8.0
# A stand: this long (s) within STAND_M of one spot.
STAND_S, STAND_M = 5.0, 0.3
# A ghost voxel lies in the body's box grown by this much (m): the grid's
# 0.2 m cells and the drift of a short run.
GHOST_MARGIN_M = 0.2
# The local executor's log line when a robot gives way to another.
GIVING_WAY = re.compile(r"\[(robot_\d+)\] giving way to robot_\d+")


# ----------------------------------------------------------------- pure logic


def rectangle(x, y, yaw, length, width):
    """The corners of a chassis rectangle, counter-clockwise."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            (x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in (
                (length / 2, width / 2),
                (-length / 2, width / 2),
                (-length / 2, -width / 2),
                (length / 2, -width / 2),
            )
        ]
    )


def _segment_distance(p, a, b):
    ab, ap = b - a, p - a
    t = min(1.0, max(0.0, float(ap @ ab) / float(ab @ ab)))
    return float(np.linalg.norm(ap - t * ab))


def body_gap(a, b):
    """The distance between two convex polygons (corner arrays), 0 when they
    touch or overlap."""
    for polygon in (a, b):
        for i in range(len(polygon)):
            edge = polygon[(i + 1) % len(polygon)] - polygon[i]
            normal = np.array([edge[1], -edge[0]])
            pa, pb = a @ normal, b @ normal
            if pa.max() < pb.min() or pb.max() < pa.min():
                break
        else:
            continue
        break
    else:
        return 0.0  # no separating axis
    return min(
        _segment_distance(p, q[i], q[(i + 1) % len(q)])
        for p_set, q in ((a, b), (b, a))
        for p in p_set
        for i in range(len(q))
    )


def pair_separation(a, b, body_a, body_b, begin, end):
    """Over ``begin``..``end``, the least centre distance and the least body
    gap of two robots, each with its time. ``a``, ``b``: ``(t, x, y, z,
    yaw)`` rows; the bodies (length, width)."""
    keep = (a[:, 0] >= begin) & (a[:, 0] <= end)
    a = a[keep]
    if not len(a) or not len(b):
        return None
    other = np.column_stack(
        [
            np.interp(a[:, 0], b[:, 0], b[:, 1]),
            np.interp(a[:, 0], b[:, 0], b[:, 2]),
            # Yaw of the nearest sample: no interpolation across the wrap.
            b[np.clip(np.searchsorted(b[:, 0], a[:, 0]), 0, len(b) - 1), 4],
        ]
    )
    centre = np.hypot(a[:, 1] - other[:, 0], a[:, 2] - other[:, 1])
    k = int(centre.argmin())
    reach = (math.hypot(*body_a) + math.hypot(*body_b)) / 2
    gap, gap_at = math.inf, None
    for i in np.nonzero(centre <= reach + 0.5)[0]:
        value = body_gap(
            rectangle(a[i, 1], a[i, 2], a[i, 4], *body_a),
            rectangle(other[i, 0], other[i, 1], other[i, 2], *body_b),
        )
        if value < gap:
            gap, gap_at = value, float(a[i, 0])
    if gap_at is None:  # never within both half-diagonals: the bodies' reach
        gap = float(centre[k]) - reach
    return {
        "centre_m": round(float(centre[k]), 2),
        "centre_at_s": round(float(a[k, 0]), 1),
        "body_gap_m": round(gap, 2),
        "body_gap_at_s": gap_at and round(gap_at, 1),
        "contact": gap <= 0.0,
    }


def separation(tracks, bodies, begin, end):
    """``pair_separation`` of the two robots that came nearest (least body
    gap), with their names as ``pair``; None with fewer than two robots."""
    nearest = None
    robots = sorted(tracks)
    for i, first in enumerate(robots):
        for second in robots[i + 1 :]:
            found = pair_separation(
                tracks[first], tracks[second], bodies[first], bodies[second], begin, end
            )
            if found and (
                nearest is None or found["body_gap_m"] < nearest["body_gap_m"]
            ):
                nearest = {"pair": [first, second], **found}
    return nearest


def stands(track, stand_s=STAND_S, stand_m=STAND_M):
    """``(begin, end, x, y, yaw)`` of each stay of ``stand_s`` or longer
    within ``stand_m`` of its first sample."""
    found, i = [], 0
    while i < len(track):
        away = (
            np.hypot(track[i:, 1] - track[i, 1], track[i:, 2] - track[i, 2]) > stand_m
        )
        j = i + (int(away.argmax()) if away.any() else len(away))
        if track[j - 1, 0] - track[i, 0] >= stand_s:
            found.append(
                (float(track[i, 0]), float(track[j - 1, 0]), *track[i, [1, 2, 4]])
            )
            i = j
        else:
            i += 1
    return found


def voxels_in_body(points, x, y, z, yaw, body, margin=GHOST_MARGIN_M):
    """How many of ``points`` (n, 3; world) lie in a platform's box standing
    at (x, y, yaw) with its base at z, grown by ``margin`` sideways; the
    floor under it (within 0.1 m) is not its body."""
    if not len(points):
        return 0
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = points[:, 0] - x, points[:, 1] - y
    along, across = c * dx + s * dy, -s * dx + c * dy
    inside = (
        (np.abs(along) <= body.length / 2 + margin)
        & (np.abs(across) <= body.width / 2 + margin)
        & (points[:, 2] >= z - body.base_height + 0.1)
        & (points[:, 2] <= z + body.top_height + margin)
    )
    return int(inside.sum())


def failures(records, begin, end):
    """Per robot, the navigation failures between ``begin`` and ``end``
    (simulated s) that were not a stop for another robot: each reason once
    per spell of ``failed``."""
    found, last = {}, {}
    for record in records:
        robot, sim_s = record.get("robot_id"), record.get("sim_s")
        if sim_s is None or not begin <= sim_s <= end:
            continue
        reason = record.get("nav_failure_reason")
        failed = record.get("nav_status") == "failed" and bool(reason)
        key = reason if failed and not is_peer_stop_only(reason) else None
        if key is not None and last.get(robot) != key:
            found.setdefault(robot, []).append(
                {"sim_s": round(sim_s, 1), "reason": key}
            )
        last[robot] = key
    return found


def is_peer_stop_only(reason):
    """A hold for another robot, not the end of a route: the adapter's stop
    reason itself, not a failure that quotes it."""
    return is_peer_stop(reason) and reason.lstrip().startswith(("yielding", "waiting"))


def give_ways(run_dir, clock_pairs, begin, end):
    """Per robot, how often its adapter gave way to another robot between
    ``begin`` and ``end`` (simulated s): its ``giving way to`` lines in
    ``logs/*-sim-1.log``."""
    counts = {}
    if not clock_pairs:
        return counts
    to_sim = sim_trial.metrics.wall_to_sim(clock_pairs)
    for log in sorted((run_dir / "logs").glob("*-sim-1.log")):
        for line in log.read_text(errors="replace").splitlines():
            match = GIVING_WAY.search(line)
            wall = sim_trial.metrics.log_wall_s(line) if match else None
            if wall is not None and begin <= to_sim(wall) <= end:
                counts[match[1]] = counts.get(match[1], 0) + 1
    return counts


# ------------------------------------------------------------------------ run


class PeerTrial(sim_trial.Trial):
    """A sim_trial whose drive-in sends every robot of ``peer_bench.goals``
    its goal."""

    def __init__(self, args, bench):
        super().__init__(args)
        self.bench = bench

    def drive_in(self, world_from_navigation, sleep=time.sleep):
        drives = {}
        for robot, goal in self.bench["goals"].items():
            if robot not in self.robots:
                raise sim_trial.TrialError(f"peer_bench goal for unknown {robot}")
            world = (float(goal["x"]), float(goal["y"]), float(goal.get("yaw", 0.0)))
            gx, gy, gyaw, _ = sim_trial.compose_se2(
                sim_trial.invert_se2(world_from_navigation[robot]), (*world, 0.0)
            )
            drives[robot] = {
                "goal_world": list(world),
                "goal_navigation": {
                    "x": gx,
                    "y": gy,
                    "yaw": gyaw,
                    "explore_if_unknown": True,
                },
                "delay_s": float(goal.get("delay_s", 0.0)),
                "sent_sim_s": None,
                "goals_sent": 0,
                "nav_status": None,
                "failures": [],
                "ended_sim_s": None,
            }
        timeout = float(self.bench.get("drive_timeout_s", self.args.drive_timeout))
        clock = self.clock()
        began = clock["sim_s"]
        failed_since, last_sent = {}, {}

        def distance(robot):
            _, _, rx, ry = clock["robots"][robot][:4]
            x, y, _ = drives[robot]["goal_world"]
            return math.hypot(rx - x, ry - y)

        def send(robot):
            self.post(f"/api/robot/{robot}/goal", drives[robot]["goal_navigation"])
            drives[robot]["goals_sent"] += 1
            last_sent[robot] = clock["sim_s"]
            failed_since.pop(robot, None)

        print(f"{self.label}: peer drive of {sorted(drives)} from sim {began:.0f} s")
        try:
            while True:
                now = clock["sim_s"]
                states = {s.get("robot_id"): s for s in self.fleet()}
                for robot, drive in drives.items():
                    if drive["ended_sim_s"] is not None:
                        continue
                    if drive["sent_sim_s"] is None:
                        if now - began >= drive["delay_s"]:
                            drive["sent_sim_s"] = now
                            send(robot)
                        continue
                    state = states.get(robot) or {}
                    status = drive["nav_status"] = state.get("nav_status")
                    # The status of before the goal lasts a moment after it.
                    if now - last_sent[robot] < 2.0:
                        continue
                    if status in ("succeeded", "cancelled") or (
                        status == "failed"
                        and distance(robot) <= sim_trial.DRIVE_ARRIVAL_M
                    ):
                        drive["ended_sim_s"] = now
                    elif status != "failed":
                        failed_since.pop(robot, None)
                    elif now - failed_since.setdefault(robot, now) >= RESEND_S:
                        drive["failures"].append(
                            {"sim_s": now, "reason": state.get("nav_failure_reason")}
                        )
                        send(robot)
                if all(d["ended_sim_s"] is not None for d in drives.values()):
                    break
                if now - began >= timeout:
                    for robot, drive in drives.items():
                        if drive["ended_sim_s"] is None:
                            self.post(f"/api/robot/{robot}/stop")
                            drive["nav_status"] = "timeout"
                    break
                sleep(1.0)
                clock = self.clock()
        except BaseException:
            for robot in drives:
                try:
                    self.post(f"/api/robot/{robot}/stop")
                except (OSError, ValueError) as exc:
                    print(f"{self.label}: drive stop failed: {exc}", file=sys.stderr)
            raise
        for robot, drive in drives.items():
            drive["distance_m"] = round(distance(robot), 2)
            drive["arrived"] = distance(robot) <= sim_trial.DRIVE_ARRIVAL_M
        return {"began_sim_s": began, "ended_sim_s": clock["sim_s"], "robots": drives}


def run(scenario, label, trial_args):
    bench = (yaml.safe_load(Path(scenario).read_text()) or {}).get("peer_bench")
    if not bench or not bench.get("goals"):
        raise SystemExit(f"{scenario}: no peer_bench.goals")
    args = sim_trial.parser().parse_args(
        ["run", "--scenario", str(scenario), "--label", label, *trial_args]
    )
    if bench.get("home_s"):
        args.home = float(bench["home_s"])
    sim_trial.validate_timings(args)
    args.drive_to = True  # sim_trial then calls drive_in
    sim_trial.interrupt_on_signals()
    result = PeerTrial(args, bench).execute()
    return 0 if result.get("complete") else 1


# ---------------------------------------------------------------------- score


def platforms(run_dir):
    """robot -> platform of a run, and its ``peer_bench`` block, from the
    scenario it started with (this checkout's config of that name)."""
    start = json.loads((run_dir / "start.json").read_text())
    name = Path(str((start.get("parameters") or {}).get("SWARMDECK_CONFIG") or "")).name
    path = REPO / "configs" / name
    config = yaml.safe_load(path.read_text()) if name and path.is_file() else None
    fleet = (config or {}).get("fleet") or {}
    kinds = fleet.get("robot_types") or {}
    return {
        robot: kinds.get(robot, fleet.get("robot_type", "bunker"))
        for robot in start["robots"]
    }, (config or {}).get("peer_bench") or {}


def planner_points(run_dir, robot, world_from_navigation):
    """The occupied voxel centres of ``robot``'s last saved planner grid, in
    the world, and that snapshot's simulated time; ``(None, None)`` without
    one."""
    saved = sorted(
        (run_dir / "snapshots").glob(f"*/{robot}/*.sdpg.gz"),
        key=lambda p: json.loads((p.parents[1] / "clock.json").read_text())["sim_s"],
    )
    if not saved:
        return None, None
    meta, occupied, _, _ = sim_trial.metrics.parse_sdpg(gzip.open(saved[-1]).read())
    resolution = float(meta.get("resolution", sim_trial.metrics.RESOLUTION_M))
    local = (occupied + 0.5) * resolution
    wx, wy, wyaw, wz = world_from_navigation
    c, s = math.cos(wyaw), math.sin(wyaw)
    world = np.column_stack(
        [
            wx + c * local[:, 0] - s * local[:, 1],
            wy + s * local[:, 0] + c * local[:, 1],
            wz + local[:, 2],
        ]
    )
    at = json.loads((saved[-1].parents[1] / "clock.json").read_text())["sim_s"]
    return world, float(at)


def score(run_dir):
    run_dir = Path(run_dir)
    start = json.loads((run_dir / "start.json").read_text())
    kinds, bench = platforms(run_dir)
    trajectory = next(
        p
        for p in (run_dir / "recorder" / "trajectory.csv", run_dir / "trajectory.csv")
        if p.exists()
    )
    rows, pairs = sim_trial.read_trajectory(trajectory)
    tracks = {}
    for sim_s, robot, x, y, z, yaw, _, _ in rows:
        tracks.setdefault(robot, []).append((sim_s, x, y, z, yaw))
    tracks = {
        r: np.array(sorted(v), dtype=float)
        for r, v in sorted(tracks.items())
        if kinds.get(r) != "drone"
    }
    bodies = {r: PEER_BODY_PROFILES[kinds[r]] for r in tracks}
    sizes = {r: (b.length, b.width) for r, b in bodies.items()}
    records = [
        json.loads(line)
        for line in (run_dir / "robot_states.jsonl").read_text().splitlines()
        if line.strip()
    ]
    phases = {}
    drive = start.get("drive_in")
    if drive:
        goals = {r: d["goal_world"][:2] for r, d in drive["robots"].items()}
        phases["drive"] = (drive["began_sim_s"], drive["ended_sim_s"], goals)
    elif (run_dir / "end.json").exists():
        end = json.loads((run_dir / "end.json").read_text())["sim_s"]
        phases["explore"] = (start["exploration_start_sim_s"], end, {})
    home_path = run_dir / "home.json"
    if home_path.exists():
        home = json.loads(home_path.read_text())
        goals = {r: [float(a[0, 1]), float(a[0, 2])] for r, a in tracks.items()}
        phases["home"] = (home["command_sim_s"], home["end_sim_s"], goals)
    result = {"run": run_dir.name, "platforms": kinds, "phases": {}}
    span = (rows[0][0], rows[-1][0])
    result["rtf"] = round(
        (span[1] - span[0]) / (max(w for w, _ in pairs) - min(w for w, _ in pairs)), 3
    )
    for name, (begin, end, goals) in phases.items():
        stops = gt.adapter_peer_stops(run_dir, pairs, 0.0, begin, end) or {}
        failed = failures(records, begin, end)
        gave_way = give_ways(run_dir, pairs, begin, end)
        robots = {}
        for robot, track in tracks.items():
            during = track[(track[:, 0] >= begin) & (track[:, 0] <= end)]
            others = {r: a for r, a in tracks.items() if r != robot}
            # Exploring from the grouped start, the wait to leave it does not
            # count (as tools/subt_ground_score.py).
            since = gt.left_start_s(during[:, :3]) if name == "explore" else begin
            stood, _ = gt.stopped_near(during[:, :3], others, since)
            row = {
                "stopped_near_s": round(stood, 1),
                "peer_stops": sum(
                    (stops.get(robot) or {}).get(k, 0)
                    for k in ("yields", "priority_waits")
                ),
                "gave_way": gave_way.get(robot, 0),
                "failures": failed.get(robot, []),
            }
            if robot in goals:
                gap = np.hypot(
                    during[:, 1] - goals[robot][0], during[:, 2] - goals[robot][1]
                )
                reached = bool(len(gap) and gap[-1] <= sim_trial.DRIVE_ARRIVAL_M)
                inside = gap <= sim_trial.DRIVE_ARRIVAL_M
                row["reached"] = reached
                row["end_distance_m"] = round(float(gap[-1]), 2) if len(gap) else None
                row["time_s"] = (
                    round(
                        float(
                            during[
                                (
                                    len(inside) - int(np.argmax(~inside[::-1]))
                                    if not inside.all()
                                    else 0
                                ),
                                0,
                            ]
                            - begin
                        ),
                        1,
                    )
                    if reached
                    else None
                )
            robots[robot] = row
        result["phases"][name] = {
            "duration_s": round(end - begin, 1),
            "separation": separation(tracks, sizes, begin, end),
            "robots": robots,
        }
    ghosts = {}
    for robot in tracks:
        points, at = planner_points(
            run_dir, robot, start["world_from_navigation"][robot]
        )
        if points is None:
            continue
        for other, track in tracks.items():
            if other == robot:
                continue
            now = track[track[:, 0] <= at][-1]
            for begin, end, x, y, yaw in stands(track[track[:, 0] <= at]):
                if math.hypot(now[1] - x, now[2] - y) <= bodies[other].length:
                    continue  # it stands there still: a body, not a ghost
                z = float(track[np.searchsorted(track[:, 0], begin), 3])
                ghosts.setdefault(robot, []).append(
                    {
                        "of": other,
                        "at": [round(x, 2), round(y, 2)],
                        "stood_s": [round(begin, 1), round(end, 1)],
                        "occupied_voxels": voxels_in_body(
                            points, x, y, z, yaw, bodies[other]
                        ),
                    }
                )
    result["ghosts"] = ghosts
    return result


def format_score(result):
    lines = [f"{result['run']}  (RTF {result['rtf']}, {result['platforms']})"]
    for name, phase in result["phases"].items():
        sep = phase["separation"] or {}
        lines.append(
            f"  {name} {phase['duration_s']:.0f} s: least centre distance "
            f"{sep.get('centre_m')} m at {sep.get('centre_at_s')} s, least body gap "
            f"{sep.get('body_gap_m')} m{' CONTACT' if sep.get('contact') else ''}"
            f" ({' and '.join(sep.get('pair') or [])})"
        )
        for robot, row in phase["robots"].items():
            goal = (
                ""
                if "reached" not in row
                else (
                    f"reached in {row['time_s']} s"
                    if row["reached"]
                    else f"NOT reached ({row['end_distance_m']} m away)"
                )
            )
            lines.append(
                f"    {robot}: {goal}; stood near another {row['stopped_near_s']} s; "
                f"{row['peer_stops']} peer stops; gave way {row['gave_way']} times; "
                f"{len(row['failures'])} failures"
            )
            for failure in row["failures"]:
                lines.append(f"      {failure['sim_s']:.0f} s: {failure['reason']}")
    for robot, found in result["ghosts"].items():
        for ghost in found:
            lines.append(
                f"  ghost: {robot}'s map has {ghost['occupied_voxels']} occupied voxels "
                f"in {ghost['of']}'s body where it stood at {ghost['at']} "
                f"({ghost['stood_s'][0]:.0f}-{ghost['stood_s'][1]:.0f} s)"
            )
    return "\n".join(lines)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    extra = TRIAL_ARGS
    if "--" in argv:
        split = argv.index("--")
        argv, extra = argv[:split], argv[split + 1 :]
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    one = commands.add_parser("run")
    one.add_argument("scenario")
    one.add_argument("label")
    scored = commands.add_parser("score")
    scored.add_argument("runs", nargs="+", type=Path)
    scored.add_argument("--json", type=Path)
    args = parser.parse_args(argv)
    if args.command == "run":
        return run(args.scenario, args.label, extra)
    results = [score(run_dir) for run_dir in args.runs]
    for result in results:
        print(format_score(result))
    if args.json:
        args.json.write_text(json.dumps(results, indent=2))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except sim_trial.TrialError as exc:
        print(f"subt_peer_bench: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc
