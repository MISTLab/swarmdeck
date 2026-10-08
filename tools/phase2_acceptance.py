#!/usr/bin/env python3
"""P2 trial metric gate; hardware/Orin and P1 qualification remain separate gates."""

import argparse
import json
from pathlib import Path
from tools.phase1a_acceptance import load_score, number, obj, seq
from tools.trial_duration import exploration_duration, robot_active_durations

ROBOTS = tuple(f"robot_{i}" for i in range(5))


def check_phase2(scores, baselines):
    reasons, comparisons, names, durations = [], [], set(), []

    def require(ok, reason):
        if not ok:
            reasons.append(reason)

    def audit(raw, label):
        score = obj(raw)
        run = obj(score.get("_run"))
        start, end = obj(run.get("start")), obj(run.get("end"))
        name = run.get("name")
        require(
            isinstance(name, str) and bool(name) and name not in names,
            label + ": missing or reused run identity",
        )
        if isinstance(name, str):
            names.add(name)
        require(
            score.get("complete") is True and score.get("evidence_mode") == "trial",
            label + ": incomplete native trial score",
        )
        require(
            start.get("exploration_architecture") == "v2",
            label + ": expected v2 architecture",
        )
        require(
            Path(str(obj(start.get("parameters")).get("SWARMDECK_CONFIG", ""))).name
            == "5robot_subt_drone_v2.yaml",
            label + ": wrong scenario",
        )
        require(
            sorted(seq(start.get("robots"))) == list(ROBOTS)
            and start.get("drones") == ["robot_4"],
            label + ": wrong fleet",
        )
        require(
            number(start.get("sim_s"))
            and number(end.get("sim_s"))
            and end["sim_s"] - start["sim_s"] >= 900,
            label + ": missing 15 minute run",
        )
        interval = exploration_duration(run)
        require(
            interval is not None and interval["duration_s"] >= 900,
            label
            + ": less than 900 simulated seconds between exploration commands or missing clock evidence",
        )
        durations.append(
            dict(
                run=name,
                exploration_interval=interval,
                robot_active_durations_s=robot_active_durations(score),
            )
        )
        kinds = []
        for raw_command in seq(run.get("commands")):
            record = obj(raw_command)
            command, payload = record.get("command"), obj(record.get("payload"))
            kind = (
                obj(command).get("type")
                if isinstance(command, dict)
                else command or record.get("type") or payload.get("type")
            )
            kinds.append(kind)
            require(isinstance(kind, str), label + ": malformed command audit")
            require(
                kind not in ("drive", "teleop", "cmd_vel", "body_command")
                and not (
                    kind == "set_mode"
                    and "teleop"
                    in (
                        record.get("mode"),
                        payload.get("mode"),
                        obj(command).get("mode"),
                    )
                ),
                label + ": teleoperation present",
            )
        require(
            "start_explore" in kinds and "stop_explore" in kinds,
            label + ": missing exploration command boundaries",
        )
        area = obj(obj(score.get("metrics")).get("ground_area_m2_per_robot_min"))
        require(
            area.get("complete") is True
            and area.get("source") == "measured"
            and area.get("unit") == "m2/ground-robot/min"
            and area.get("sample_count") == 4
            and number(area.get("value"))
            and area["value"] >= 0,
            label + ": missing certified ground-area rate",
        )
        return score, area.get("value")

    require(
        isinstance(scores, list)
        and len(scores) == 3
        and isinstance(baselines, list)
        and len(baselines) == 3,
        "exactly three candidate runs and three paired P1 baselines required",
    )
    for index, (candidate, baseline) in enumerate(zip(seq(scores), seq(baselines))):
        label = f"pair {index + 1}"
        score, current = audit(candidate, label + " candidate")
        _, previous = audit(baseline, label + " baseline")
        valid = number(current) and number(previous) and previous > 0
        require(
            valid and current >= 1.5 * previous,
            label
            + ": ground area per robot-minute improvement below 50% or baseline unavailable",
        )
        comparisons.append(
            dict(
                pair=index + 1,
                candidate=current,
                baseline=previous,
                ratio=current / previous if valid else None,
            )
        )
        for robot in ROBOTS:
            sessions = obj(obj(obj(score.get("robots")).get(robot)).get("sessions"))
            require(bool(sessions), f"{label}/{robot}: missing sessions")
            for session, raw in sessions.items():
                tag = f"{label}/{robot}/{session}"
                require(session != "unattributed", tag + ": unattributed session")
                for name, limit in (
                    ("revisit_fraction", 0.10 if robot == "robot_4" else 0.15),
                    ("false_done", 0),
                ):
                    metric = obj(obj(raw).get(name))
                    require(
                        metric.get("complete") is True
                        and (
                            metric.get("source") == "measured"
                            or (
                                name == "revisit_fraction"
                                and metric.get("source") == "conservative_bound"
                                and metric.get("interpretation") == "upper_bound"
                                and metric.get("value") == metric.get("upper_bound")
                            )
                        )
                        and number(metric.get("value"))
                        and 0 <= metric["value"] <= limit,
                        tag + ": invalid or failing " + name,
                    )
    return dict(
        accepted=not reasons,
        scope="P2 trial metrics only; separate P1 and Orin qualification required",
        reasons=reasons,
        ground_area_comparisons=comparisons,
        durations=durations,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scores", nargs=3, required=True, type=Path)
    parser.add_argument(
        "--baselines",
        nargs=3,
        required=True,
        type=Path,
        help="Frozen P1 scores paired in candidate order",
    )
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        result = check_phase2(
            [load_score(p) for p in args.scores],
            [load_score(p) for p in args.baselines],
        )
    except (OSError, ValueError, TypeError, KeyError) as exc:
        result = dict(
            accepted=False, reasons=[f"unreadable or invalid evidence: {exc}"]
        )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps(result))
    return 0 if result["accepted"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
