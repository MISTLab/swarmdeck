#!/usr/bin/env python3
"""Export one robot's replay bundle from a saved ``tools/sim_trial.py`` run.

``python3 tools/replay_bundle.py RUN --robot R --output DIR`` writes, in DIR
(new or empty):

- ``bag/``: a copy of the recorder's bag of R (``recorder/replay/R/``);
- ``events.jsonl``: R's C4a events from ``exploration_events.jsonl``, each
  with its simulated time ``sim_s``, in the replay order;
- ``manifest.json``: C5 manifest v1 with the SHA-256 of every input;
- ``events-outside-recording.jsonl``: preserved events outside the declared scope.

The common recording cutoff is the minimum of ``end.json.sim_s`` and every
recorded robot bag's end time. Missing/invalid clock metadata fails export.
Warmup and every event at or before that cutoff remain, regardless of outcome;
scenarios are derived only after this fixed scope is applied. Raw bags are
copied intact. Later log archival cannot extend timing beyond recorded inputs.

Replay order is chronological by ``sim_s``: an event's ``stamp``, or for a
null stamp its ``wall`` placed through the recorder's wall/sim pairs
(``trajectory.csv``). Simultaneous events of one process keep their ``seq``
order and different processes keep their archive order; boot UUIDs never
order anything. An event the pairs cannot place (outside them, in a gap over
``MAX_CLOCK_GAP_S`` or across a clock rewind) fails the export.

Sessions (payload ``session_id``) are never merged: ``sessions`` lists them in
order, and ``session_id`` is the only one or null. Scenario windows
``[start_s, end_s]`` per (planner process, session), where a planner
process is a boot that emits planning cycles (``CYCLE_KINDS``):

- ``cold``: the process's first session with cycles, from its first event
  to its first cycle;
- ``whole_window_invalidation``: each later session of that process (a reset
  or new objective clears the window), likewise;
- ``steady``: its second to last cycle;
- ``dense_frontier``: each run of consecutive cycles whose optional
  ``frontier_count`` is at least ``DENSE_FRONTIER_COUNT``; without the field,
  no window.
"""

from __future__ import annotations

import argparse
import bisect
import hashlib
import json
import math
import shutil
import sys
from collections import Counter, defaultdict
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
from adapters.exploration_telemetry import validate_event  # noqa: E402
from tools.sim_trial import read_trajectory  # noqa: E402

MANIFEST_VERSION = 1
MAX_CLOCK_GAP_S = 2.0
CYCLE_KINDS = ("local_plan", "selector_cycle")
DENSE_FRONTIER_COUNT = 50
MGG_UNKNOWN = "the simulation run does not record its MGG revision"
SWARMDECK_UNKNOWN = "the recorder was given no SwarmDeck revision"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


class ClockGapError(ValueError):
    """A wall time the recorder's simulated clock does not cover."""


def wall_to_sim_strict(pairs):
    """Wall seconds to simulated seconds, only between two close pairs of
    one forward-running clock; anything else raises ``ValueError``."""
    points = sorted(pairs)
    walls = [wall for wall, _ in points]
    sims = [sim for _, sim in points]

    def convert(wall: float) -> float:
        i = bisect.bisect_left(walls, wall)
        if i < len(walls) and walls[i] == wall:
            return sims[i]
        if i == 0 or i == len(walls):
            raise ValueError(f"wall {wall} is outside the recorder clock")
        w0, w1, s0, s1 = walls[i - 1], walls[i], sims[i - 1], sims[i]
        if w1 - w0 > MAX_CLOCK_GAP_S:
            raise ClockGapError(
                f"wall {wall} is in a {w1 - w0:.1f} s recorder clock gap"
            )
        if s1 < s0:
            raise ClockGapError(f"wall {wall} is across a recorder clock rewind")
        return s0 + (s1 - s0) * (wall - w0) / (w1 - w0)

    return convert


def load_events(run: Path, robot: str) -> list[dict]:
    """``robot``'s archived events, in archive order, each validated."""
    events, identities = [], set()
    with (run / "exploration_events.jsonl").open(encoding="utf-8") as stream:
        for number, line in enumerate(stream, 1):
            try:
                event = validate_event(json.loads(line))
            except ValueError as exc:
                raise ValueError(f"exploration_events.jsonl:{number}: {exc}") from exc
            identity = (event["robot_id"], event["boot"], event["seq"])
            if identity in identities:
                raise ValueError(f"duplicate exploration event {identity}")
            identities.add(identity)
            if event["robot_id"] == robot:
                events.append(event)
    return events


def replay_order(events: list[dict], to_sim) -> list[dict]:
    """Copies of ``events`` with ``sim_s``, chronological (module docstring)."""
    groups = defaultdict(list)  # archive order within each simultaneous group
    for event in events:
        sim_s = event["stamp"] if event["stamp"] is not None else to_sim(event["wall"])
        groups[sim_s].append({**event, "sim_s": sim_s})
    ordered = []
    for sim_s in sorted(groups):
        group = groups[sim_s]
        slots = defaultdict(list)
        for position, event in enumerate(group):
            slots[event["boot"]].append(position)
        for positions in slots.values():
            by_seq = sorted((group[p] for p in positions), key=lambda e: e["seq"])
            for position, event in zip(positions, by_seq):
                group[position] = event
        ordered.extend(group)
    return ordered


def _frontier_count(payload) -> int | None:
    if "frontier_count" not in payload:
        return None
    count = payload["frontier_count"]
    if type(count) is not int or count < 0:
        raise ValueError(f"invalid frontier_count {count!r}")
    return count


def scenario_windows(events: list[dict]) -> list[dict]:
    """The scenario tags of chronologically ordered events (module docstring)."""
    planners = {e["boot"] for e in events if e["kind"] in CYCLE_KINDS}
    sessions: dict[tuple[str, str], dict] = {}
    for event in events:
        session = event["payload"].get("session_id")
        if event["boot"] not in planners or session is None:
            continue
        entry = sessions.setdefault(
            (event["boot"], session), {"first": event["sim_s"], "cycles": []}
        )
        if event["kind"] in CYCLE_KINDS:
            entry["cycles"].append(event)
    windows, warm = [], set()
    for (boot, session), entry in sessions.items():
        cycles = entry["cycles"]
        if not cycles:
            continue
        tag = "whole_window_invalidation" if boot in warm else "cold"
        warm.add(boot)

        def window(tag, start, end):
            windows.append(
                {"tag": tag, "start_s": start, "end_s": end, "session_id": session}
            )

        window(tag, entry["first"], cycles[0]["sim_s"])
        if len(cycles) > 1:
            window("steady", cycles[1]["sim_s"], cycles[-1]["sim_s"])
        run = []
        for cycle in [*cycles, None]:
            count = None if cycle is None else _frontier_count(cycle["payload"])
            if count is not None and count >= DENSE_FRONTIER_COUNT:
                run.append(cycle)
                continue
            if run:
                window("dense_frontier", run[0]["sim_s"], run[-1]["sim_s"])
                run = []
    return sorted(windows, key=lambda w: (w["start_s"], w["tag"]))


def recording_cutoff(run: Path, replay: Path, robots: dict) -> dict:
    """A common, outcome-independent end before log/map archival outlives bags."""
    try:
        end = json.loads((run / "end.json").read_text())["sim_s"]
        if type(end) not in (int, float) or not math.isfinite(end) or end < 0:
            raise ValueError("invalid end.json sim_s")
        bag_ends = {}
        for robot in robots:
            path = replay / robot / "metadata.yaml"
            metadata = yaml.safe_load(path.read_text())["rosbag2_bagfile_information"]
            start = metadata["starting_time"]["nanoseconds_since_epoch"]
            duration = metadata["duration"]["nanoseconds"]
            if type(start) is not int or type(duration) is not int or duration < 0:
                raise ValueError(f"invalid bag clock: {path}")
            stop = (start + duration) * 1e-9
            if not math.isfinite(stop) or stop < 0:
                raise ValueError(f"invalid bag end: {path}")
            bag_ends[robot] = stop
        if not bag_ends:
            raise ValueError("no recorded robots")
    except (
        OSError,
        KeyError,
        TypeError,
        ValueError,
        OverflowError,
        yaml.YAMLError,
    ) as exc:
        raise ValueError(f"recording cutoff unavailable: {exc}") from exc
    return {
        "policy": "min_declared_trial_end_and_all_bag_ends",
        "trial_end_s": end,
        "bag_ends_s": bag_ends,
        "end_s": min(end, *bag_ends.values()),
    }


def export_replay_bundle(run: Path, robot: str, output: Path) -> Path:
    """Write ``robot``'s replay bundle of ``run`` to ``output``; returns the
    path of its ``manifest.json``."""
    run, output = Path(run), Path(output)
    replay = run / "recorder" / "replay"
    recorded = json.loads((replay / "robots.json").read_text())
    if robot not in recorded["robots"]:
        raise ValueError(f"{robot} was not recorded for replay")
    entry = recorded["robots"][robot]
    bag = replay / robot
    if not bag.is_dir():
        raise FileNotFoundError(f"no replay bag for {robot}: {bag}")
    files = sorted(bag.iterdir())
    for path in files:
        if path.is_symlink() or not path.is_file():
            raise ValueError(f"replay bag entry is not a regular file: {path}")
    if not any(path.suffix == ".mcap" for path in files):
        raise FileNotFoundError(f"no MCAP file in the replay bag {bag}")
    interval = recording_cutoff(run, replay, recorded["robots"])
    archived = load_events(run, robot)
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
    # Match scoring: only null-stamped events outside the trial wall window
    # are discarded; an unmappable clock inside the window still fails closed.
    wall_lower, wall_upper = start.get("wall_s", -math.inf), end.get("wall_s", math.inf)
    excluded = [
        {"reason": "outside_trial_wall_window", "event": e}
        for e in archived
        if e["stamp"] is None and not wall_lower <= e["wall"] <= wall_upper
    ]
    archived = [
        e
        for e in archived
        if e["stamp"] is not None or wall_lower <= e["wall"] <= wall_upper
    ]
    pairs = []
    if (run / "trajectory.csv").exists():
        _, pairs = read_trajectory(run / "trajectory.csv")
    ordered = replay_order(archived, wall_to_sim_strict(pairs))
    excluded.extend(
        {"reason": "after_common_recording_cutoff", "event": e}
        for e in ordered
        if e["sim_s"] > interval["end_s"]
    )
    events = [e for e in ordered if e["sim_s"] <= interval["end_s"]]
    scenarios = scenario_windows(events)
    sessions = list(
        dict.fromkeys(
            e["payload"]["session_id"] for e in events if "session_id" in e["payload"]
        )
    )

    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise ValueError(f"replay bundle output is not empty: {output}")
    (output / "bag").mkdir()
    inputs = []
    for path in files:
        copy = output / "bag" / path.name
        shutil.copyfile(path, copy)
        inputs.append(
            {"path": f"bag/{path.name}", "sha256": sha256(copy), "kind": "bag"}
        )
    with (output / "events.jsonl").open("w", encoding="utf-8") as sink:
        for event in events:
            sink.write(json.dumps(event, separators=(",", ":"), allow_nan=False) + "\n")
    inputs.append(
        {
            "path": "events.jsonl",
            "sha256": sha256(output / "events.jsonl"),
            "kind": "events",
        }
    )
    tail = output / "events-outside-recording.jsonl"
    with tail.open("w", encoding="utf-8") as sink:
        for item in excluded:
            sink.write(json.dumps(item, separators=(",", ":"), allow_nan=False) + "\n")
    interval["excluded_events"] = {
        "path": tail.name,
        "sha256": sha256(tail),
        "count": len(excluded),
        "counts_by_reason": dict(Counter(item["reason"] for item in excluded)),
        "counts_by_kind": dict(Counter(item["event"]["kind"] for item in excluded)),
    }
    manifest = {
        "version": MANIFEST_VERSION,
        "run": run.resolve().name,
        "robot": robot,
        "robot_type": entry["robot_type"],
        "session_id": sessions[0] if len(sessions) == 1 else None,
        "sessions": sessions,
        "inputs": inputs,
        "config": {
            "scenario": recorded["config"],
            "platform": entry["platform"],
            "topics": entry["topics"],
        },
        "scenarios": scenarios,
        "recording_interval": interval,
        "git": {"swarmdeck": recorded.get("swarmdeck"), "mgg": None},
        "git_reasons": {
            "mgg": MGG_UNKNOWN,
            **({} if recorded.get("swarmdeck") else {"swarmdeck": SWARMDECK_UNKNOWN}),
        },
    }
    path = output / "manifest.json"
    path.write_text(json.dumps(manifest, indent=2))
    return path


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("run", type=Path)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    print(export_replay_bundle(args.run, args.robot, args.output))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
