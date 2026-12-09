"""Exploration command boundaries on the recorded simulator clock."""

import math


def command_kind(record):
    command = record.get("command")
    if isinstance(command, dict):
        return command.get("type")
    payload = record.get("payload")
    return (
        command
        or record.get("type")
        or (payload.get("type") if isinstance(payload, dict) else None)
    )


def boundary_source(record):
    # Server appends echoes, per-robot fanout and results to the harness audit.
    # Only fleet root commands establish the exploration window.
    if record.get("kind") == "command_result" or record.get("robot_id"):
        return None
    if record.get("kind") == "operator_command":
        return "server"
    return "harness"


def exploration_duration(context):
    sources = {}
    for record in context.get("commands", []):
        if not isinstance(record, dict):
            continue
        kind, source = command_kind(record), boundary_source(record)
        if source is not None and kind in {"start_explore", "stop_explore"}:
            sources.setdefault(source, {}).setdefault(kind, []).append(
                record.get("sim_s")
            )
    if not sources:
        return None
    starts, stops = [], []
    for boundaries in sources.values():
        if any(
            len(boundaries.get(kind, [])) != 1
            for kind in ("start_explore", "stop_explore")
        ):
            return None
        start, stop = boundaries["start_explore"][0], boundaries["stop_explore"][0]
        if (
            any(
                type(t) not in (int, float) or not math.isfinite(t)
                for t in (start, stop)
            )
            or stop < start
        ):
            return None
        starts.append(start)
        stops.append(stop)
    start, stop = max(starts), min(stops)
    if stop < start:
        return None
    return dict(start_sim_s=start, stop_sim_s=stop, duration_s=stop - start)


def map_command_times(commands, run):
    """Always map native wall stamps, never replace missing anchors with run bounds."""
    from tools.exploration_score import _read_trajectory_strict
    from tools.replay_bundle import wall_to_sim_strict

    path = run / "trajectory.csv"
    convert = (
        wall_to_sim_strict(_read_trajectory_strict(path)[1]) if path.exists() else None
    )
    result = []
    for raw in commands:
        record = dict(raw)
        if (
            command_kind(record) in {"start_explore", "stop_explore"}
            and boundary_source(record) is not None
            and ("wall_s" in record or "t_wall" in record)
        ):
            wall = record.get("wall_s", record.get("t_wall"))
            if (
                convert is None
                or type(wall) not in (int, float)
                or not math.isfinite(wall)
            ):
                raise ValueError(
                    "exploration command requires recorded simulator clock anchors"
                )
            record["sim_s"] = convert(wall)
        result.append(record)
    return result


def robot_active_durations(score):
    result = {}
    for robot, record in score.get("robots", {}).items():
        result[robot] = {
            session: metrics.get("revisit_fraction", {}).get("active_s")
            for session, metrics in record.get("sessions", {}).items()
        }
    return result
