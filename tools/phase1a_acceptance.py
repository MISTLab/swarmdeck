#!/usr/bin/env python3
"""Fail-closed phase 1a evidence gate; see docs/operations/phase1a-acceptance.md."""

import argparse
import json
import math
from pathlib import Path
from tools.trial_duration import (
    exploration_duration,
    map_command_times,
    robot_active_durations,
)

GROUND = tuple(f"robot_{i}" for i in range(4))
PLATFORMS = {
    "bunker": (0.6, 0.15),
    "scout_mini": (0.6, 0.15),
    "spot": (0.6, 0.15),
    "botman": (0.4, 0.2),
    "aslan": (0.4, 0.2),
}
METRICS = {
    "no_path_ratio": (0, 0.05),
    "long_route_success": (0.8, 1),
    "stops_per_100m": (0, 2),
    "planner_tilt_count": (0, 0),
}


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def between(value, low, high):
    return number(value) and low <= value <= high


def obj(value):
    return value if isinstance(value, dict) else {}


def seq(value):
    return value if isinstance(value, list) else []


def check_phase1a(scores: list[dict], replays: list[dict], qualification: dict) -> dict:
    """Check native scores enriched with ``_run`` by :func:`load_score`.

    Every identified ground session must pass independently. Fleet averages
    cannot hide a failed robot or run. Replay evidence may come from any of the
    three scored runs, but all four ground robots must qualify.
    """
    reasons, runs, diagnostics, durations = [], set(), [], []

    def require(ok, reason):
        if not ok:
            reasons.append(reason)

    require(
        isinstance(scores, list) and len(scores) == 3,
        "exactly three scored runs required",
    )
    for index, raw in enumerate(seq(scores)):
        score = obj(raw)
        context = obj(score.get("_run"))
        start, end = obj(context.get("start")), obj(context.get("end"))
        name = context.get("name")
        label = f"run {index + 1} ({name})"
        require(
            isinstance(name, str) and bool(name) and name not in runs,
            f"{label}: missing or duplicate run identity",
        )
        if isinstance(name, str):
            runs.add(name)
        require(
            score.get("complete") is True and score.get("evidence_mode") == "trial",
            f"{label}: incomplete or non-trial score",
        )
        require(
            start.get("exploration_architecture") == "v2",
            f"{label}: architecture must be v2",
        )
        params = obj(start.get("parameters"))
        require(
            Path(str(params.get("SWARMDECK_CONFIG", ""))).name
            == "5robot_subt_drone_v2.yaml",
            f"{label}: wrong or missing scenario",
        )
        require(
            sorted(seq(start.get("robots"))) == list(GROUND) + ["robot_4"]
            and start.get("drones") == ["robot_4"],
            f"{label}: expected four ground robots and one drone",
        )
        require(
            number(start.get("sim_s"))
            and number(end.get("sim_s"))
            and end["sim_s"] - start["sim_s"] >= 900,
            f"{label}: less than 900 simulated seconds or missing duration",
        )
        interval = exploration_duration(context)
        require(
            interval is not None and interval["duration_s"] >= 900,
            f"{label}: less than 900 simulated seconds between exploration commands or missing clock evidence",
        )
        durations.append(
            {
                "run": name,
                "exploration_interval": interval,
                "robot_active_durations_s": robot_active_durations(score),
            }
        )
        commands = seq(context.get("commands"))
        require(bool(commands), f"{label}: missing operator command audit")
        kinds = []
        for record in commands:
            record = obj(record)
            command = record.get("command")
            payload = obj(record.get("payload"))
            kind = (
                obj(command).get("type")
                if isinstance(command, dict)
                else command or record.get("type") or payload.get("type")
            )
            require(isinstance(kind, str), f"{label}: invalid command audit record")
            kinds.append(kind)
            require(
                kind not in ("drive", "teleop", "cmd_vel", "body_command")
                and not (
                    kind == "set_mode"
                    and (
                        record.get("mode") == "teleop"
                        or payload.get("mode") == "teleop"
                        or obj(command).get("mode") == "teleop"
                    )
                ),
                f"{label}: teleoperation command present",
            )
        require(
            "start_explore" in kinds and "stop_explore" in kinds,
            f"{label}: incomplete exploration command audit",
        )
        robots = obj(score.get("robots"))
        for robot in GROUND:
            sessions = obj(obj(robots.get(robot)).get("sessions"))
            require(bool(sessions), f"{label}/{robot}: missing session metrics")
            for session, metrics in sessions.items():
                tag = f"{label}/{robot}/{session}"
                require(session != "unattributed", f"{tag}: unattributed evidence")
                metrics = obj(metrics)
                for metric_name, (low, high) in METRICS.items():
                    metric = obj(metrics.get(metric_name))
                    require(
                        metric.get("complete") is True
                        and metric.get("source") == "measured"
                        and between(metric.get("value"), low, high),
                        f"{tag}: {metric_name} requires complete measured value in [{low}, {high}]",
                    )
                diagnostics.append(
                    {
                        "run": name,
                        "robot": robot,
                        "session": session,
                        "median_path_length_m": metrics.get("median_path_length_m"),
                    }
                )

    covered = set()
    for index, raw in enumerate(seq(replays)):
        replay = obj(raw)
        manifest, host = obj(replay.get("manifest")), obj(replay.get("host"))
        local = obj(obj(replay.get("components")).get("local"))
        robot = manifest.get("robot")
        tag = f"replay {index + 1}/{robot}"
        before = len(reasons)
        require(
            robot in GROUND
            and manifest.get("run") in runs
            and manifest.get("robot_type") == "ground"
            and manifest.get("architecture") == "v2",
            f"{tag}: not a ground v2 replay from a scored run",
        )
        require(
            replay.get("qualified") is True and local.get("qualified") is True,
            f"{tag}: unqualified replay",
        )
        require(
            host.get("orin") is True
            and host.get("complete") is True
            and host.get("machine") == "aarch64"
            and "Orin" in str(host.get("board")),
            f"{tag}: qualified Orin host required",
        )
        require(
            local.get("status") == "measured"
            and local.get("complete") is True
            and local.get("failures") == 0
            and between(local.get("repetitions"), 30, math.inf)
            and between(local.get("count"), 1, math.inf),
            f"{tag}: incomplete local measurements",
        )
        require(
            between(local.get("p95_ms"), 0, 300),
            f"{tag}: local p95 exceeds 300 ms or missing",
        )
        windows = seq(local.get("scenarios"))
        require(
            {"cold", "steady"} <= {obj(w).get("tag") for w in windows},
            f"{tag}: cold and steady windows required",
        )
        for window in windows:
            window = obj(window)
            require(
                between(window.get("repetitions"), 30, math.inf)
                and between(window.get("count"), 1, math.inf)
                and between(window.get("p95_ms"), 0, 300),
                f"{tag}: incomplete or over-budget scenario",
            )
        if len(reasons) == before:
            covered.add(robot)
    require(
        set(GROUND) <= covered,
        f"missing qualified Orin replay: {', '.join(sorted(set(GROUND) - covered))}",
    )

    platforms = obj(obj(qualification).get("platforms"))
    for platform, limits in PLATFORMS.items():
        data = obj(platforms.get(platform))
        controller = obj(data.get("controller"))
        host = obj(controller.get("host"))
        require(
            controller.get("plugin") == "nav2_mppi_controller::MPPIController"
            and host.get("machine") == "aarch64"
            and "Orin" in str(host.get("board"))
            and controller.get("rate_hz") == 20
            and controller.get("missed_rate_warnings") == 0
            and controller.get("failures") == 0
            and between(controller.get("mean_cpu_percent"), 0, 60)
            and between(controller.get("p95_cpu_percent"), 0, 100)
            and bool(controller.get("evidence")),
            f"{platform}: missing or failed Orin MPPI CPU qualification",
        )
        for direction, limit in zip(("forward", "reverse"), limits):
            brake = obj(obj(data.get("braking")).get(direction))
            require(
                between(brake.get("tested_speed_mps"), limit, math.inf)
                and between(brake.get("deceleration_mps2"), 1e-9, math.inf)
                and between(brake.get("latency_s"), 0, math.inf)
                and between(brake.get("measured_stop_m"), 0, math.inf)
                and between(brake.get("bound_m"), 0, math.inf)
                and math.isclose(
                    brake["bound_m"],
                    brake["tested_speed_mps"] ** 2 / (2 * brake["deceleration_mps2"])
                    + brake["tested_speed_mps"] * brake["latency_s"]
                    + 0.05,
                    rel_tol=1e-6,
                    abs_tol=1e-6,
                )
                and brake["measured_stop_m"] <= brake["bound_m"]
                and brake.get("overshoot") is False
                and bool(brake.get("evidence")),
                f"{platform}/{direction}: missing stopping bounds, limit-speed test, or braking overshoot",
            )
    return {
        "accepted": not reasons,
        "reasons": reasons,
        "path_length_diagnostics": diagnostics,
        "durations": durations,
    }


def read_json(path):
    def invalid(value):
        raise ValueError(f"non-finite JSON value: {value}")

    return json.loads(Path(path).read_text(), parse_constant=invalid)


def load_score(path):
    """Load a score from its run directory with the existing native audit files."""
    path = Path(path)
    score = read_json(path)
    if not isinstance(score, dict):
        raise ValueError(f"{path}: score must be an object")
    score["_run"] = {
        "name": path.parent.resolve().name,
        "start": read_json(path.parent / "start.json"),
        "end": read_json(path.parent / "end.json"),
        "commands": [
            json.loads(line)
            for line in (path.parent / "commands.jsonl").read_text().splitlines()
            if line.strip()
        ],
    }
    score["_run"]["commands"] = map_command_times(
        score["_run"]["commands"], path.parent
    )
    return score


def load_qualification(path):
    """Require the raw measurements cited by the operator summary to exist."""
    qualification = read_json(path)
    for platform, raw in obj(obj(qualification).get("platforms")).items():
        data = obj(raw)
        records = [obj(data.get("controller")), *obj(data.get("braking")).values()]
        for record in records:
            reference = obj(record).get("evidence")
            if not isinstance(reference, str) or not reference.strip():
                raise ValueError(f"{platform}: missing measurement evidence path")
            artifact = Path(path).parent / reference
            if not artifact.is_file() or artifact.stat().st_size == 0:
                raise ValueError(
                    f"{platform}: missing or empty measurements: {artifact}"
                )
    return qualification


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scores", nargs=3, type=Path, required=True)
    parser.add_argument("--replays", nargs="+", type=Path, required=True)
    parser.add_argument("--qualification", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        result = check_phase1a(
            [load_score(p) for p in args.scores],
            [read_json(p) for p in args.replays],
            load_qualification(args.qualification),
        )
    except (OSError, ValueError, TypeError, KeyError) as exc:
        result = {
            "accepted": False,
            "reasons": [f"unreadable or invalid evidence: {exc}"],
        }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: result[k] for k in ("accepted", "reasons")}))
    return 0 if result["accepted"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
