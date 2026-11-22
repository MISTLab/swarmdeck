#!/usr/bin/env python3
"""Full simulated exploration trial: launch, explore, record, tear down, score.

For full runs the operator's directive is: start exploration automatically,
run at most 20 simulated minutes, never wait for the operator. ``run`` does
that end to end, on the Docker host of the simulation:

1. launches the stack with ``scripts/sim-up`` (or ``--attach`` to a running
   one), passing ``SWARMDECK_MGG_TOUR`` / ``SWARMDECK_MGG_FLEET`` through;
2. starts ``tools/sim_trial_recorder.py`` in the simulation container
   (ground truth at up to 10 Hz simulated, and the simulation clock);
3. waits until every adapter is online, navigation-ready and can explore,
   then records every robot's ``/api/fleet`` state once a second to
   ``robot_states.jsonl`` (``scripts/drone_run_report.py judge`` reads it);
4. takes off every drone (the ``flight`` capability) and waits until it is
   flying; with ``--drive-to X,Y,YAW`` (a single-robot scenario; repeat it for
   a route of poses, driven in order) sends the robot a Navigate goal to that
   world pose and waits until its navigation ends (``start.json``
   ``drive_in``); then sends Explore for the fleet,
   exactly as the dashboard does. The run's time starts at the Explore;
5. every 60 simulated seconds, copies each robot's planner grid read-only
   (``tools/sim_trial_metrics.py snapshot`` in a throwaway mapping container)
   together with the fleet state;
6. after ``--minutes`` simulated minutes, stops exploration, takes the final
   snapshot and requests the archival maps;
7. with ``--home SECONDS``, the Home phase, apart from the exploration
   window: sends every robot the dashboard's Return Home and waits until
   each is back within 1 m of where it stood parked (a drone landed there),
   or every ground robot still away has ended its navigation (succeeded or
   failed), or SECONDS simulated seconds have passed, then stops whoever is
   not home (``home.json``; ``tools/subt_ground_score.py`` scores it), and
   takes one more snapshot, ``snapshots/home``;
8. saves the peer-map volume (``.staging`` excluded), every container's log
   and ``mgg.log``, tears the stack down (unless ``--keep-stack``) and writes
   ``metrics.json``.

``analyze RUN_DIR...`` recomputes the metrics of saved runs; given several
(paired runs), it also reports each run's coverage as a fraction of the
union of their final coverage.

Nothing is pruned. The only containers started are the stack itself and
``docker run --rm`` helpers with the peer-map volume mounted read-only (the
archive request touches one file per robot in the mapping container).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import datetime
import json
import math
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
import urllib.request
import warnings
from pathlib import Path

try:
    from tools import sim_trial_metrics as metrics
except ModuleNotFoundError:  # Run as tools/sim_trial.py from a checkout.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import sim_trial_metrics as metrics

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from deploy import sim_slot  # noqa: E402
from adapters.exploration_telemetry import EVENT_PREFIX, parse_event_line
from adapters.drone_diagnostics import (  # noqa: E402
    WALL_REFUSAL_PREFIX,
    WALL_REFUSAL_EVENT_BYTES,
    WALL_REFUSAL_RUN_BYTES,
)

TOOLS = Path(__file__).resolve().parent
MGG_ENV = ("SWARMDECK_MGG_TOUR", "SWARMDECK_MGG_FLEET")
MAPPING_IMAGE = "swarmdeck-mapping:mola-native"
RECORDER_CONTAINER_PATH = "/tmp/sim_trial_recorder.py"
CLOCK_WEDGE_S = 300.0
# After the stop, the products count as settled once no index or snapshot
# changed for SETTLE_S; the wait gives up after SETTLE_TIMEOUT_S.
SETTLE_S = 5.0
SETTLE_TIMEOUT_S = 60.0
# How long removing a helper container after a failed call may take.
HELPER_CLEANUP_S = 30.0
# The operator's bound for a full run, simulated minutes.
MAX_MINUTES = 20.0

# How long, in wall seconds, a drone may take to report `flying` after its
# take-off command (climb and hold take about 8 s).
TAKEOFF_TIMEOUT_S = 120.0
# Why a trial that ends exceptionally after a take-off tears the stack down
# even with --keep-stack: the stop (a hover in the air, and no automatic
# relaunch after it) may not arrive, and an emergency landing ignores it.
UNATTENDED_DRONE = "a launched drone cannot be left unattended"
# robot_states.jsonl: every robot's state from /api/fleet, this often (wall
# seconds). A drone's taking_off lasts at least 3.5 s, so 1 Hz sees it.
STATE_PERIOD_S = 1.0
# --drive-to: the robot arrived when its ground truth ends this close (m) to
# the goal. Its navigation has ended at "succeeded" or "cancelled"; a
# "failed" one farther than this is sent again (the server's own "active"
# and an adapter's "idle" may both precede the claimed goal).
DRIVE_ARRIVAL_M = 1.0
# A pose of a --drive-to route before the last is passed, and the next goal
# sent, this close (m) to it: the robot keeps driving, and 3 m is inside
# every tunnel the route's next leg starts in.
DRIVE_PASS_M = 3.0
# --home: a robot is home this close (m) to where it stood parked, a drone
# once it also reports `landed`; the phase ends when every robot has been
# home for HOME_SETTLE_S simulated seconds (tools/subt_ground_score.py then
# measures the arrivals from ground truth).
HOME_ARRIVAL_M = 1.0
HOME_SETTLE_S = 5.0
# The phase also ends once every ground robot still away has reported its
# navigation succeeded or failed for this long (simulated s): a peer stop
# or a tilt reports "failed" for up to 3 s before the route resumes.
HOME_FINISHED_S = 15.0
# The fields of a fleet state that scripts/drone_run_report.py judges, and
# the navigation failure the Home score reports.
STATE_FIELDS = (
    "robot_id",
    "online",
    "live_mapping",
    "pose",
    "navigation_transform",
    "home_pose",
    "flight",
    "peer_slam",
    "exploration_status",
    "nav_status",
    "nav_failure_reason",
)

# Runs in the server container, which has `websockets`: the dashboard's own
# socket and messages (gui_commands), as a JSON list in argv[1].
GUI_CLIENT = r"""
import asyncio, json, sys, time
import websockets
async def main():
    commands = json.loads(sys.argv[1])
    async with websockets.connect("ws://127.0.0.1:8080/ws", max_size=16 << 20) as ws:
        for command in commands:
            await ws.send(json.dumps(command))
            print(json.dumps({"wall_s": time.time(), "command": command}), flush=True)
        await asyncio.sleep(1)
asyncio.run(main())
"""


class TrialError(RuntimeError):
    """The trial cannot continue; the stack is still torn down."""


def scenario_config(container_config) -> dict:
    """The scenario the stack runs, from this checkout's ``configs/`` ({}
    when it cannot be read here)."""
    try:
        import yaml

        config = yaml.safe_load(
            (REPO / "configs" / Path(str(container_config)).name).read_text()
        )
    except (ImportError, OSError, TypeError, ValueError):
        return {}
    return config if isinstance(config, dict) else {}


def configured_simulation(container_config, key: str, default: float) -> float:
    """``simulation.<key>`` of the scenario the stack runs (``default`` when
    it sets none, or when the config cannot be read here)."""
    simulation = scenario_config(container_config).get("simulation") or {}
    try:
        return float(simulation.get(key, default))
    except (AttributeError, TypeError, ValueError):
        return default


# ------------------------------------------------------------ pure helpers


def mgg_environment(tour: str | None, fleet: str | None, base=None) -> dict:
    """The launch environment with the MGG tour/fleet switches passed through.

    A flag given on the command line wins; otherwise the caller's environment
    value, if any, is kept, and compose's default applies.
    """
    environment = dict(os.environ if base is None else base)
    for name, value in zip(MGG_ENV, (tour, fleet)):
        if value is not None:
            environment[name] = value
    return environment


def replay_recording_enabled(explicit):
    return explicit is None or bool(explicit)


def gui_commands(action: str, robots: list[str]) -> list[dict]:
    """The dashboard's messages for ``action``: ``start`` / ``stop`` explore
    (no robot: the fleet-wide Explore, which releases parked robots in turn),
    ``takeoff`` for each named drone, or ``home`` (Return Home) for each
    named robot."""
    if action in ("takeoff", "home"):
        if not robots:
            raise ValueError(f"{action} needs its robots")
        message = (
            {"type": "flight_command", "action": "takeoff"}
            if action == "takeoff"
            else {"type": "return_home"}
        )
        return [{**message, "robot_id": robot} for robot in robots]
    return [
        {"type": f"{action}_explore", **({"robot_id": robot} if robot else {})}
        for robot in (robots or [""])
    ]


def not_home(positions: dict, parked: dict, fleet: list[dict]) -> list[str]:
    """The robots of ``parked`` that are not home: farther than
    HOME_ARRIVAL_M (planar) from where they stood parked, without a
    position, or a robot with a flight state other than ``landed``."""
    flights = {
        robot.get("robot_id"): (robot.get("flight") or {}).get("state")
        for robot in fleet
    }
    away = []
    for robot, (x, y) in parked.items():
        position = positions.get(robot)
        if (
            position is None
            or math.hypot(position[0] - x, position[1] - y) > HOME_ARRIVAL_M
            or flights.get(robot) not in (None, "landed")
        ):
            away.append(robot)
    return away


def navigating(away: list[str], fleet: list[dict]) -> list[str]:
    """The robots of ``away`` still on their way: a robot that flies (it is
    home only once landed), or one whose ``nav_status`` is neither
    ``succeeded`` nor ``failed``."""
    states = {robot.get("robot_id"): robot for robot in fleet}
    return [
        robot
        for robot in away
        if (states.get(robot) or {}).get("flight")
        or (states.get(robot) or {}).get("nav_status") not in ("succeeded", "failed")
    ]


def fleet_drones(robots: list[dict]) -> list[str]:
    """The robots that fly (the adapter's ``flight`` capability)."""
    return [
        robot["robot_id"]
        for robot in robots
        if "flight" in (robot.get("capabilities") or [])
    ]


def drones_airborne(robots: list[dict], drones: list[str]) -> tuple[bool, str]:
    """Whether every drone reports ``flying``; otherwise the first one that
    does not, with its take-off refusal if it gives one."""
    by_id = {robot.get("robot_id"): robot for robot in robots}
    for drone in drones:
        if drone not in by_id:
            return False, f"{drone} not connected"
        flight = by_id[drone].get("flight") or {}
        state = flight.get("state")
        if state != "flying":
            reason = flight.get("takeoff_reason") if state == "landed" else None
            return False, f"{drone} {state}" + (f": {reason}" if reason else "")
    return True, "flying"


def robot_state_records(robots: list[dict], t: float, sim_s) -> list[dict]:
    """One robot_states.jsonl record per robot: the recording time ``t``
    (wall seconds), the simulation clock and STATE_FIELDS."""
    return [
        {
            "t": t,
            "sim_s": sim_s,
            **{field: robot.get(field) for field in STATE_FIELDS if field in robot},
        }
        for robot in robots
    ]


def extract_wall_refusals(
    lines,
    sink,
    *,
    limit_bytes=WALL_REFUSAL_RUN_BYTES,
    event_limit_bytes=WALL_REFUSAL_EVENT_BYTES,
):
    """Extract exact single-line INFO evidence, bounded per event and run.

    The cap applies to archived bytes, not poll frequency. Duplicates are
    counted separately from dropped unique events; malformed JSON is ignored.
    """
    stats = dict(written=0, dropped=0, duplicates=0, malformed=0)
    seen = set()
    for line in lines:
        if WALL_REFUSAL_PREFIX not in line:
            continue
        payload = line.split(WALL_REFUSAL_PREFIX, 1)[1].strip()
        if (
            len((WALL_REFUSAL_PREFIX + payload + "\n").encode("utf-8"))
            > event_limit_bytes
        ):
            stats["dropped"] += 1
            continue
        try:
            event = json.loads(payload)
            key = (event["robot_id"], event["at_s"], event["sequence"])
            if not isinstance(event["cells"], list):
                raise ValueError("cells are not a list")
            hash(key)
        except (ValueError, KeyError, TypeError):
            stats["malformed"] += 1
            continue
        if key in seen:
            stats["duplicates"] += 1
            continue
        seen.add(key)
        archived = json.dumps(event) + "\n"
        if sink.tell() + len(archived.encode("utf-8")) > limit_bytes:
            stats["dropped"] += 1
        else:
            sink.write(archived)
            stats["written"] += 1
    sink.flush()
    return stats


def container_env(inspect_env: list[str]) -> dict[str, str]:
    """``docker inspect`` ``Config.Env`` lines as a dictionary."""
    return dict(line.split("=", 1) for line in inspect_env if "=" in line)


def fleet_ready(robots: list[dict], expected: list[str]) -> tuple[bool, str]:
    """Whether every expected robot is online, navigation-ready and can explore."""
    by_id = {robot.get("robot_id"): robot for robot in robots}
    missing = [robot for robot in expected if robot not in by_id]
    if missing:
        return False, f"not connected: {', '.join(missing)}"
    for robot in expected:
        state = by_id[robot]
        if not state.get("online"):
            return False, f"{robot} offline"
        if not state.get("navigation_ready"):
            return False, f"{robot} navigation not ready"
        if "explore" not in (state.get("capabilities") or []):
            return False, f"{robot} cannot explore"
        if not state.get("live_mapping"):
            return False, f"{robot} has no mapping authority"
    return True, "ready"


def se2_of(matrix) -> tuple[float, float, float, float]:
    """``(x, y, yaw, z)`` of a 4x4 transform."""
    return (
        float(matrix[0][3]),
        float(matrix[1][3]),
        math.atan2(float(matrix[1][0]), float(matrix[0][0])),
        float(matrix[2][3]),
    )


def compose_se2(a, b):
    ax, ay, ayaw, az = a
    bx, by, byaw, bz = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return (ax + c * bx - s * by, ay + s * bx + c * by, ayaw + byaw, az + bz)


def invert_se2(a):
    x, y, yaw, z = a
    c, s = math.cos(yaw), math.sin(yaw)
    return (-(c * x + s * y), -(-s * x + c * y), -yaw, -z)


def world_from_navigation(ground_truth_row, navigation_pose):
    """The robot's navigation frame in the world, from a parked robot's
    ground-truth pose and its navigation-frame pose at the same moment."""
    _, _, x, y, z, yaw = ground_truth_row[:6]
    pose = (
        float(navigation_pose["x"]),
        float(navigation_pose["y"]),
        float(navigation_pose.get("yaw", 0.0)),
        float(navigation_pose.get("z", 0.0)),
    )
    return compose_se2((x, y, yaw, z), invert_se2(pose))


def navigation_pose(state: dict) -> dict:
    """A fleet state's pose in the robot's own navigation frame.

    ``/api/fleet`` (``state.robot_state``) shows an unmerged robot's pose in
    the dashboard's shared frame and names the placement it applied as
    ``navigation_transform`` (x, y, z, yaw); this undoes it. A robot already
    in the merged frame carries no transform.
    """
    pose = state["pose"]
    shown = (
        float(pose["x"]),
        float(pose["y"]),
        float(pose.get("yaw", 0.0)),
        float(pose.get("z", 0.0)),
    )
    transform = state.get("navigation_transform")
    if transform:
        placement = tuple(
            float(transform.get(key, 0.0)) for key in ("x", "y", "yaw", "z")
        )
        shown = compose_se2(invert_se2(placement), shown)
    return dict(zip(("x", "y", "yaw", "z"), shown))


def calibrate_world_from_navigation(ground_truth_row, fleet_state):
    """World <- navigation for a parked robot, from its ground truth and its
    ``/api/fleet`` state at the same moment."""
    return world_from_navigation(ground_truth_row, navigation_pose(fleet_state))


def world_from_component(world_from_nav, component_from_navigation):
    """A robot's current component in the world: world <- nav <- component."""
    return compose_se2(world_from_nav, invert_se2(se2_of(component_from_navigation)))


def wait_settled(
    read_state,
    *,
    settle_s: float = SETTLE_S,
    timeout_s: float = SETTLE_TIMEOUT_S,
    clock=time.monotonic,
    sleep=time.sleep,
    poll_s: float = 1.0,
):
    """``(settled, state)``: poll ``read_state`` until it is unchanged for
    ``settle_s``, or ``timeout_s`` has passed. A failed read counts as a
    change."""
    started = clock()
    try:
        state = read_state()
    except Exception:
        state = None
    stable_since = clock()
    while True:
        now = clock()
        if state is not None and now - stable_since >= settle_s:
            return True, state
        if now - started >= timeout_s:
            return False, state
        sleep(poll_s)
        try:
            current = read_state()
        except Exception:
            current = None
        if current is None or current != state:
            state, stable_since = current, clock()


def archive_operator_commands(lines, sink):
    """Preserve server-observed clicks and outcomes, not just trial commands."""
    count = 0
    for line in lines:
        if "[operator-command] " not in line:
            continue
        try:
            record = json.loads(line.split("[operator-command] ", 1)[1])
        except (ValueError, TypeError):
            continue
        if isinstance(record, dict):
            sink.write(json.dumps({**record, "source": "server"}) + "\n")
            count += 1
    return count


def archive_published(robots, targets: dict, after: dict) -> dict:
    """Per expected robot, whether its archival product is current.

    ``targets`` is each robot's snapshot digest when the archive was
    requested. A robot counts once its archival index was built from that
    snapshot, or from the newer one it holds now; a build from an older
    snapshot finishing late does not. A robot missing from ``after`` or
    without a target stays False.
    """
    result = {}
    for robot in robots:
        now = after.get(robot) or {}
        archive = now.get("archive") or {}
        source = archive.get("source_sha256")
        target = targets.get(robot)
        result[robot] = bool(target and source) and source in (
            target,
            now.get("snapshot_sha256"),
        )
    return result


def all_published(published: dict) -> bool:
    """True only for a non-empty set of robots all published."""
    return bool(published) and all(published.values())


def read_trajectory(path: Path):
    """``(rows, clock_pairs)``: ``(sim_s, robot, x, y, z, yaw, roll, pitch)``
    samples and the recorder's ``(wall_s, sim_s)`` pairs. ``roll`` and
    ``pitch`` are None in a recording from before the recorder wrote them
    (1 Hz, until sd-run13); it now samples at up to 10 Hz."""

    def angle(record, key):
        value = record.get(key)
        return None if value in (None, "") else float(value)

    rows, pairs = [], []
    with path.open(newline="") as stream:
        for record in csv.DictReader(stream):
            try:
                sim_s, wall_s = float(record["sim_s"]), float(record["wall_s"])
                row = (
                    sim_s,
                    record["robot"],
                    float(record["x"]),
                    float(record["y"]),
                    float(record["z"]),
                    float(record.get("yaw") or 0.0),
                    angle(record, "roll"),
                    angle(record, "pitch"),
                )
            except (KeyError, TypeError, ValueError):
                continue
            rows.append(row)
            pairs.append((wall_s, sim_s))
    return rows, pairs


def robot_placement(robot, fleet: dict, summary: dict, start: dict):
    """``(placement, points file, None)`` for a robot in one snapshot, or
    ``(None, None, reason)`` when its grid cannot be placed in the world."""
    if fleet.get("error"):
        return None, None, f"fleet read failed: {fleet['error']}"
    state = next(
        (r for r in fleet.get("robots", []) if r.get("robot_id") == robot), None
    )
    if state is None:
        return None, None, "not in the fleet"
    live = state.get("live_mapping") or {}
    component = live.get("component_id")
    if not component:
        return None, None, "no mapping authority"
    if live.get("T_component_navigation") is None:
        return None, None, "no T_component_navigation"
    nav = start.get("world_from_navigation", {}).get(robot)
    if nav is None:
        return None, None, "no start calibration"
    entry = summary.get("robots", {}).get(robot)
    if entry is None:
        return None, None, "not in the snapshot"
    if entry.get("error"):
        return None, None, f"no product: {entry['error']}"
    info = entry.get("components", {}).get(component)
    if info is None:
        return None, None, f"{component} not in the snapshot"
    return world_from_component(nav, live["T_component_navigation"]), info, None


def coverage_series(run: Path, start: dict):
    """Per snapshot: simulated time since the start, world floor columns.

    Every expected robot (``start["robots"]``) and every robot in the
    snapshot is either placed (``placed_robots``; zero floor points is a
    legitimate zero) or listed in ``unplaced_robots`` with the reason its
    grid could not be placed.
    """
    import numpy as np

    series = []
    for directory in sorted((run / "snapshots").glob("[0-9]*")):
        try:
            clock = json.loads((directory / "clock.json").read_text())
            summary = json.loads((directory / "summary.json").read_text())
            fleet = json.loads((directory / "fleet.json").read_text())
        except (OSError, ValueError):
            continue
        columns, placed, unplaced = set(), [], {}
        robots = sorted(set(start.get("robots") or []) | set(summary.get("robots", {})))
        for robot in robots:
            placement, info, reason = robot_placement(robot, fleet, summary, start)
            if reason is not None:
                unplaced[robot] = reason
                continue
            points = np.load(directory / robot / info["file"])
            columns |= metrics.floor_columns(points, metrics.se2_matrix(*placement))
            placed.append(robot)
        series.append(
            {
                "snapshot": directory.name,
                "sim_s": clock["sim_s"] - start["sim_s"],
                "cells": len(columns),
                "area_m2": round(len(columns) * metrics.RESOLUTION_M**2, 2),
                "placed_robots": placed,
                "unplaced_robots": unplaced,
                "columns": columns,
            }
        )
    return series


def validate_snapshot(directory: Path, robots) -> str | None:
    """Why a snapshot is unusable, or None: its helper failed, it has no
    summary, or an expected robot has no placed product in it."""
    try:
        status = json.loads((directory / "status.json").read_text())
    except (OSError, ValueError):
        status = {}
    if status.get("error"):
        return f"snapshot {directory.name}: {status['error']}"
    if status.get("returncode", 0) != 0:
        return f"snapshot {directory.name}: helper exited {status['returncode']}"
    try:
        summary = json.loads((directory / "summary.json").read_text())
    except (OSError, ValueError):
        return f"snapshot {directory.name}: no summary"
    entries = summary.get("robots", {})
    for robot in robots:
        entry = entries.get(robot)
        if entry is None:
            return f"snapshot {directory.name}: {robot} missing"
        if entry.get("error") or not entry.get("components"):
            reason = entry.get("error") or "no component"
            return f"snapshot {directory.name}: {robot} {reason}"
    return None


def final_snapshot_name(run: Path, end: dict) -> str | None:
    """The final snapshot's name: as recorded in ``end.json``, else the
    highest-numbered snapshot directory."""
    if end.get("final_snapshot"):
        return end["final_snapshot"]
    names = sorted(p.name for p in (run / "snapshots").glob("[0-9]*"))
    return names[-1] if names else None


def drone_report_module():
    """scripts/drone_run_report.py, the drone run's judge (not a package)."""
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "drone_run_report", REPO / "scripts" / "drone_run_report.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def drone_flags(run: Path, start: dict) -> dict:
    """Per drone of the run, the judge's flags (drone blocked while
    airborne, landed with no recharge) from robot_states.jsonl. Not its
    believed distance to remembered wall cells: the trial has the truth
    (``drone_wall_clearance``)."""
    drones = start.get("drones") or []
    states = run / "robot_states.jsonl"
    if not drones or not states.exists():
        return {}
    judge = drone_report_module()
    records = judge.load_records(states)
    result = {}
    for drone in drones:
        flags = judge.drone_flags(records, drone)
        believed = judge.wall_cells_flag(flags["min_wall_clearance_m"])
        flags["flags"] = [flag for flag in flags["flags"] if flag != believed]
        result[drone] = flags
    return result


def drone_wall_clearance(run: Path, start: dict, rows) -> dict:
    """Per drone of a SubT Finals run, its ground-truth wall clearance
    exploring and in Home (tools/drone_clearance.py), or the reason there is
    none. (The adapter's 0.11 m in fleet6-integ6-r1 was 0.26 m in truth.)"""
    drones = start.get("drones") or []
    config = (start.get("parameters") or {}).get("SWARMDECK_CONFIG")
    if not drones or scenario_config(config).get("world") != "subt_finals":
        return {}
    try:
        from tools.drone_clearance import run_clearance

        return run_clearance(run, drones, rows)
    except (ImportError, OSError) as error:
        return {drone: {"error": str(error)} for drone in drones}


def map_products_stopped(run: Path, start: dict) -> dict:
    """Per robot whose map product the mapping worker could no longer build
    by the end of the run (the fleet state's ``peer_slam.product_error``):
    the simulated seconds into the trial at which it stopped for good, and
    the worker's reason. Its planner's global map is as it was then. (The
    drone's stopped at the voxel budget 20 s before Return Home and it
    never came home; only the mapping log said so: fleet6-integ4-r1.)"""
    states = run / "robot_states.jsonl"
    if not states.exists():
        return {}
    stopped: dict = {}
    for line in states.read_text().splitlines():
        try:
            record = json.loads(line)
        except ValueError:
            continue
        robot = record.get("robot_id")
        error = (record.get("peer_slam") or {}).get("product_error")
        if not robot or "sim_s" not in record:
            continue
        if not error:
            stopped.pop(robot, None)
        elif robot not in stopped:
            stopped[robot] = {
                "sim_s": round(record["sim_s"] - start.get("sim_s", 0.0), 1),
                "error": error,
            }
        else:
            stopped[robot]["error"] = error
    return stopped


def drone_departure_separation(run: Path, start: dict, rows, to_sim) -> dict:
    """First-minute ground-truth separation, anchored to recorded fleet Explore.

    start.json precedes take-off, so it is not the departure clock. The GUI
    command timestamp is a send-time proxy, converted with the recorder clock.
    """
    drones = start.get("drones") or []
    if not drones:
        return {}
    command_path = run / "commands.jsonl"
    explore_sim_s = None
    if command_path.exists():
        for line in command_path.read_text().splitlines():
            if not line.strip():
                continue
            record = json.loads(line)
            command = record.get("command") or {}
            wall_s = record.get("wall_s")
            if (
                command.get("type") == "start_explore"
                and not command.get("robot_id")
                and isinstance(wall_s, (int, float))
                and math.isfinite(wall_s)
            ):
                explore_sim_s = to_sim(wall_s)
                break
    ground = [robot for robot in start["robots"] if robot not in drones]
    return {
        drone: metrics.drone_departure_separation(rows, drone, ground, explore_sim_s)
        for drone in drones
    }


def extract_exploration_events(run: Path) -> dict:
    """Archive native events once per identity; fail closed on corrupt evidence.

    Only an incomplete final event-bearing line may be a truncated tail.
    Docker may append a newline and shutdown logs after that partial record.
    A schema-invalid record, conflicting duplicate or corrupt middle always fails.
    """
    output = run / "exploration_events.jsonl"
    stats_path = run / "exploration_events_stats.json"
    output.unlink(missing_ok=True)
    stats_path.unlink(missing_ok=True)
    events = {}
    canonical = {}
    warning_count = 0

    def truncated(path):
        nonlocal warning_count
        warning_count += 1
        warnings.warn(f"truncated exploration event tail in {path.name}", stacklevel=3)

    def event_lines(stream):
        # One-record lookahead identifies the final event even if ordinary
        # shutdown messages follow it. Do not retain the whole container log.
        pending = None
        for raw_line in stream:
            offset = raw_line.find(EVENT_PREFIX.encode())
            if offset >= 0:
                if pending is not None:
                    yield pending, False
                pending = raw_line[offset:].rstrip(b"\r\n")
        if pending is not None:
            yield pending, True

    for path in sorted((run / "logs").glob("*.log")):
        if not path.resolve().is_relative_to(run.resolve()):
            raise ValueError(f"exploration log escapes run: {path}")
        with path.open("rb") as stream:
            for raw_line, is_last_event in event_lines(stream):
                try:
                    line = raw_line.decode("utf-8")
                except UnicodeDecodeError as exc:
                    if is_last_event and exc.reason == "unexpected end of data":
                        truncated(path)
                        continue
                    raise ValueError(
                        f"corrupt exploration event in {path.name}"
                    ) from exc
                try:
                    event = parse_event_line(line)
                except json.JSONDecodeError as exc:
                    body = line.split(EVENT_PREFIX, 1)[1].rstrip()
                    suffix = body[exc.pos :]
                    incomplete = (
                        exc.pos >= len(body)
                        or exc.msg.startswith("Unterminated string")
                        or (
                            exc.msg == "Expecting value"
                            and any(
                                token.startswith(suffix)
                                for token in ("true", "false", "null", "-0")
                            )
                        )
                        or (
                            exc.msg == "Expecting ',' delimiter"
                            and exc.pos > 0
                            and body[exc.pos - 1].isdigit()
                            and suffix in (".", "e", "E", "e+", "e-", "E+", "E-")
                        )
                    )
                    if is_last_event and incomplete:
                        truncated(path)
                        continue
                    raise ValueError(
                        f"corrupt exploration event in {path.name}"
                    ) from exc
                if event is None:
                    continue
                identity = (event["robot_id"], event["boot"], event["seq"])
                serialized = json.dumps(
                    event, sort_keys=True, separators=(",", ":"), allow_nan=False
                )
                if identity in canonical and canonical[identity] != serialized:
                    raise ValueError(f"conflicting exploration event {identity}")
                canonical[identity] = serialized
                events[identity] = event
    with output.open("w", encoding="utf-8") as sink:
        for event in events.values():
            sink.write(json.dumps(event, separators=(",", ":"), allow_nan=False) + "\n")
    stats = {"event_count": len(events), "warning_count": warning_count}
    stats_path.write_text(json.dumps(stats, indent=2))
    return stats


def analyze(run: Path) -> dict:
    """Every metric of one saved run; writes ``metrics.json`` and returns it
    with the final floor columns (``_final_columns``) for paired analysis."""
    extract_exploration_events(run)
    start = json.loads((run / "start.json").read_text())
    end = json.loads((run / "end.json").read_text())
    rows, pairs = read_trajectory(run / "trajectory.csv")
    to_sim = metrics.wall_to_sim(pairs)
    window = [row[:5] for row in rows if start["sim_s"] <= row[0] <= end["sim_s"]]
    # Re-driving and stuck minutes are defined on 1 Hz ground truth; tilt
    # trips are placed on the full-rate track.
    per_second = metrics.per_second(window)
    per_robot = metrics.redriven(per_second)
    logs = run / "logs"
    sim_log = next(iter(sorted(logs.glob("*-sim-1.log"))), None)
    sim_lines = (
        metrics.window_lines(
            sim_log.read_text(errors="replace").splitlines(),
            start["wall_s"],
            end["wall_s"],
        )
        if sim_log
        else []
    )
    mgg_log = run / "mgg.log"
    mgg_lines = (
        metrics.window_lines(
            mgg_log.read_text(errors="replace").splitlines(),
            start["wall_s"],
            end["wall_s"],
        )
        if mgg_log.exists()
        else []
    )
    peer_lines = sorted(
        timed
        for peer_log in sorted(logs.glob("*-peer*.log"))
        for timed in metrics.window_lines(
            peer_log.read_text(errors="replace").splitlines(),
            start["wall_s"],
            end["wall_s"],
        )
    )
    mgg_events = metrics.window_events(
        run / "exploration_events.jsonl",
        start["wall_s"],
        end["wall_s"],
        metrics.PLANNING_EVENT_KINDS,
    )
    departures = metrics.departures(mgg_events, to_sim)
    stuck = metrics.stuck_robot_minutes(
        per_second, start["sim_s"], end["sim_s"], departures=departures
    )
    trips = metrics.tilt_trips(sim_lines, to_sim, window)
    for trip in trips:
        trip["sim_s"] = round(trip["sim_s"] - start["sim_s"], 1)
    planning = metrics.planning_stats(metrics.planning_times_ms(mgg_events, mgg_lines))
    targets = metrics.coverage_targets(mgg_lines)
    events = metrics.adapter_events(sim_lines)
    no_map = metrics.no_map_refusals(mgg_lines)
    coverage = coverage_series(run, start)
    final_columns = coverage[-1]["columns"] if coverage else set()
    final_name = final_snapshot_name(run, end)
    expected = start.get("robots") or []
    final_error = (
        "no final snapshot"
        if final_name is None
        else validate_snapshot(run / "snapshots" / final_name, expected)
    )
    if final_error is None and (not coverage or coverage[-1]["snapshot"] != final_name):
        final_error = f"snapshot {final_name}: no coverage"
    if final_error is None:
        # Complete only if every expected robot's grid was placed: a failed
        # fleet read or a missing transform is not zero coverage.
        unplaced = coverage[-1]["unplaced_robots"]
        missing = [robot for robot in expected if robot in unplaced]
        if missing:
            final_error = f"snapshot {final_name}: " + "; ".join(
                f"{robot} placement: {unplaced[robot]}" for robot in missing
            )
    outcome_path = run / "outcome.json"
    outcome = json.loads(outcome_path.read_text()) if outcome_path.exists() else {}
    result = {
        "run": run.name,
        "mission": start.get("mission"),
        "complete": final_error is None and outcome.get("completed", True),
        "incomplete_reason": (
            outcome.get("error") or "run not completed"
            if not outcome.get("completed", True)
            else final_error
        ),
        "coverage_stale": final_error is not None,
        "final_snapshot": final_name,
        "final_snapshot_error": final_error,
        "final_coverage_snapshot": coverage[-1]["snapshot"] if coverage else None,
        "parameters": start.get("parameters", {}),
        "sim_duration_s": end["sim_s"] - start["sim_s"],
        "realtime_factor": metrics.realtime_factor(
            pairs,
            start.get("exploration_start_sim_s", start["sim_s"]),
            end["sim_s"],
            (start.get("parameters") or {}).get("realtime_factor", 1.0),
        ),
        "wall_duration_s": end["wall_s"] - start["wall_s"],
        "coverage": [
            {k: v for k, v in sample.items() if k != "columns"} for sample in coverage
        ],
        "final_area_m2": coverage[-1]["area_m2"] if coverage else None,
        "redriven_m": round(sum(v["redriven_m"] for v in per_robot.values()), 1),
        "distance_m": round(sum(v["distance_m"] for v in per_robot.values()), 1),
        "per_robot": {
            robot: {
                **{k: round(v, 2) for k, v in values.items()},
                "stuck_minutes": stuck.get(robot, 0),
                # Simulated seconds after the start; None when never released.
                "departure_s": (
                    round(departures[robot] - start["sim_s"], 1)
                    if robot in departures
                    else None
                ),
            }
            for robot, values in sorted(per_robot.items())
        },
        "stuck_robot_minutes": sum(stuck.values()),
        "tilt_trip_count": len(trips),
        "tilt_trips": trips,
        "coverage_target_count": sum(v["taken"] for v in targets.values()),
        "coverage_targets": targets,
        "yield_count": sum(v["yields"] for v in events.values()),
        "priority_wait_count": sum(v["priority_waits"] for v in events.values()),
        "reservation_invalidation_count": sum(
            v["reservation_invalidations"] for v in events.values()
        ),
        "adapter_events": events,
        "tick_gaps": metrics.tick_gaps(sim_lines, to_sim),
        "no_map_refusal_count": sum(no_map.values()),
        "no_map_refusals": no_map,
        "cslam_gate": metrics.cslam_gate_decisions(peer_lines),
        "planning": planning,
        "drone_flags": drone_flags(run, start),
        "drone_wall_clearance": drone_wall_clearance(run, start, rows),
        "map_products_stopped": map_products_stopped(run, start),
        "drone_departure_separation": drone_departure_separation(
            run, start, rows, to_sim
        ),
    }
    from tools.exploration_score import score_run
    from tools.replay_bundle import ClockGapError

    # An event the recorder's clock does not cover has no simulated time, so
    # the exploration score cannot be computed; the rest of the run still is.
    try:
        result["exploration_v2"] = score_run(run)
    except ClockGapError as error:
        result["exploration_v2"] = {"unavailable": str(error)}
    (run / "metrics.json").write_text(json.dumps(result, indent=2))
    result["_final_columns"] = final_columns
    result["_coverage_columns"] = [sample["columns"] for sample in coverage]
    return result


def paired_fractions(results: list[dict]) -> dict:
    """Each run's coverage as a fraction of the union of all final coverage."""
    union = set().union(*(r["_final_columns"] for r in results)) if results else set()
    fractions = {}
    for result in results:
        fractions[result["run"]] = [
            {
                "sim_s": sample["sim_s"],
                "fraction": (len(columns & union) / len(union)) if union else None,
            }
            for sample, columns in zip(result["coverage"], result["_coverage_columns"])
        ]
    return {"union_area_m2": len(union) * metrics.RESOLUTION_M**2, "runs": fractions}


def planning_note(planning) -> str:
    """The summary's fleet-wide p50/p95 of each MGG planning stage."""
    stages = [
        f"{stage.replace('_', ' ')} p50 {stats['p50_ms']} / p95 {stats['p95_ms']} ms "
        f"({stats['count']})"
        for stage, stats in (
            (stage, planning[stage]["fleet"])
            for stage in metrics.PLANNING_STAGES
            if stage in planning
        )
    ]
    return "planning " + ("; ".join(stages) if stages else "not timed (no MGG events)")


def realtime_factor_note(rtf) -> str:
    """The summary's real-time factor, flagged when minutes missed the
    configured one."""
    if not rtf or rtf.get("overall") is None:
        return ""
    note = f", real-time factor {rtf['overall']:.2f} of {rtf['configured']:g}"
    for word, minutes in (("BELOW", rtf["below"]), ("ABOVE", rtf["above"])):
        if minutes:
            note += f" ({word} it in minutes {','.join(map(str, minutes))}: rerun)"
    return note


def tick_gap_note(stalls) -> str:
    """The summary's executor ticks that came late, flagged when one came
    more than ``TICK_GAP_SPOILS_S`` late."""
    missed = (stalls or {}).get("missed_s") or {}
    if not missed:
        return ""
    robot = max(missed, key=missed.get)
    count = sum(gap["robot"] == robot for gap in stalls["gaps"])
    longest = max(gap["gap_s"] for gap in stalls["gaps"])
    if longest <= metrics.TICK_GAP_SPOILS_S:
        return f", executor ticks late {len(stalls['gaps'])} times, {longest:.1f} s at most"
    return (
        f", executor ticks STALLED {missed[robot]:.0f} s ({robot}, {count} gaps): rerun"
    )


def wall_clearance_note(clearance: dict) -> str:
    """The summary's ground-truth wall clearance of a drone, per phase, and
    the seconds it spent within its rotor circle."""
    if "error" in clearance:
        return f"ground-truth wall clearance not measured ({clearance['error']})"
    phases = [
        f"{phase} {c['min_m']:.2f} m at {c['t_s']:.0f} s"
        + (
            f" ({c['within_rotor_s']:g} s within the rotor circle)"
            if c["within_rotor_s"]
            else ""
        )
        for phase, c in clearance.items()
    ]
    return "ground-truth wall clearance: " + (", ".join(phases) or "never airborne")


def exploration_note(score) -> str:
    """The summary's flag for an exploration score the recorder's clock could
    not place on simulated time."""
    reason = (score or {}).get("unavailable")
    return f", exploration score UNAVAILABLE ({reason}): rerun" if reason else ""


def summary_line(result: dict) -> str:
    gate = result.get("cslam_gate") or {}
    stale = (
        f" (STALE: {result['final_snapshot_error']})"
        if result.get("coverage_stale")
        else (
            f" (INCOMPLETE: {result['incomplete_reason']})"
            if result.get("complete") is False
            else ""
        )
    )
    return (
        f"{result['run']}: area {result['final_area_m2']} m²{stale}, re-driven "
        f"{result['redriven_m']} m of {result['distance_m']} m, stuck "
        f"{result['stuck_robot_minutes']} robot-min, tilt trips "
        f"{result['tilt_trip_count']}, coverage targets "
        f"{result['coverage_target_count']}, "
        f"yields {result['yield_count']}, priority waits "
        f"{result['priority_wait_count']}, reservation invalidations "
        f"{result['reservation_invalidation_count']}, no-map refusals "
        f"{result['no_map_refusal_count']}, C-SLAM gate refused "
        f"{gate.get('refused', 0)} / admitted {gate.get('admitted', 0)}, "
        f"{planning_note(result['planning'])}"
        + realtime_factor_note(result.get("realtime_factor"))
        + tick_gap_note(result.get("tick_gaps"))
        + exploration_note(result.get("exploration_v2"))
        + "".join(
            f"; {drone} {flag}"
            for drone, flags in sorted((result.get("drone_flags") or {}).items())
            for flag in flags["flags"]
        )
        + "".join(
            f"; {drone} {wall_clearance_note(clearance)}"
            for drone, clearance in sorted(
                (result.get("drone_wall_clearance") or {}).items()
            )
        )
        + "".join(
            f"; {robot} map product STOPPED at {stop['sim_s']:.0f} s "
            f"({stop['error']}): its planner's global map is frozen from then"
            for robot, stop in sorted((result.get("map_products_stopped") or {}).items())
        )
    )


# ------------------------------------------------------------------ trial


class Trial:
    def __init__(self, args):
        self.args = args
        self.project = os.environ.get("COMPOSE_PROJECT", "swarmdeck")
        self.label = args.label or datetime.datetime.now().strftime(
            "trial-%Y%m%dT%H%M%S"
        )
        self.run = Path(args.run_dir) if args.run_dir else None
        self.recorder_dir: Path | None = None
        # Snapshots run here, one at a time, so a slow or hung copy never
        # holds up the stop at the deadline.
        self.snapshot_worker = concurrent.futures.ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="sim-trial-snapshot"
        )
        self.pending_snapshot: concurrent.futures.Future | None = None
        self.recorder_container_dir = ""
        self.robots: list[str] = []
        self.mission = ""
        self.phases: dict[str, str] = {}
        self.exploring = False
        self.maps_report: dict = {}
        self.helper_count = 0
        self.publishers_stopped = False
        self.publishers_reason = "publishers not stopped: stop not confirmed"
        self.state_recorder: threading.Thread | None = None
        # Drones sent a take-off: an exceptional exit stops (hovers) them.
        self.drones_launched: list[str] = []
        # Where each robot stood parked (world x, y), and whether Return
        # Home was sent: an exceptional exit then stops every robot.
        self.parked: dict[str, tuple[float, float]] = {}
        self.homing = False
        # Set when the stack must go even with --keep-stack.
        self.teardown_reason: str | None = None
        self.state_recorder_stop = threading.Event()

    # ---- docker
    def container(self, service: str) -> str:
        return f"{self.project}-{service}-1"

    def docker(self, *arguments, log=None, check=True, capture=False, **kw):
        command = ["docker", *arguments]
        if capture:
            return subprocess.run(
                command, check=check, capture_output=True, text=True, **kw
            ).stdout
        if log is None:
            return subprocess.run(command, check=check, **kw)
        with (self.run / log).open("a") as stream:
            return subprocess.run(
                command, check=check, stdout=stream, stderr=subprocess.STDOUT, **kw
            )

    def inspect_env(self, service: str) -> dict[str, str]:
        raw = self.docker(
            "inspect",
            "-f",
            "{{json .Config.Env}}",
            self.container(service),
            capture=True,
        )
        return container_env(json.loads(raw))

    def sessions_mount(self) -> Path:
        mounts = json.loads(
            self.docker(
                "inspect", "-f", "{{json .Mounts}}", self.container("sim"), capture=True
            )
        )
        for mount in mounts:
            if mount.get("Destination") == "/app/sessions":
                return Path(mount["Source"])
        raise TrialError("the simulation container has no /app/sessions mount")

    def fleet(self) -> list[dict]:
        with urllib.request.urlopen(
            self.args.server_url + "/api/fleet", timeout=10
        ) as r:
            return json.load(r)["robots"]

    def gui(self, action: str, log: str, robots: list[str] | None = None):
        if robots is None:
            robots = self.robots if self.args.per_robot_explore else []
        return self.docker(
            "exec",
            self.container("server"),
            "python",
            "-c",
            GUI_CLIENT,
            json.dumps(gui_commands(action, robots)),
            log=log,
        )

    def clock(self) -> dict:
        return json.loads((self.recorder_dir / "clock.json").read_text())

    # ---- phases
    def launch(self):
        if self.args.attach:
            return
        environment = mgg_environment(self.args.mgg_tour, self.args.mgg_fleet)
        if replay_recording_enabled(self.args.record_replay):
            environment["SWARMDECK_RECORD_CONTROLLER_GOALS"] = "1"
        command = [
            str(REPO / "scripts" / "sim-up"),
            "--scenario",
            self.args.scenario,
            "--render",
            self.args.render,
            "--odometry",
            self.args.odometry,
            "--robot-poses",
            self.args.robot_poses,
            "--build" if self.args.build else "--no-build",
        ]
        with (self.run / "startup.log").open("a") as stream:
            subprocess.run(
                command,
                cwd=REPO,
                env=environment,
                check=True,
                stdout=stream,
                stderr=subprocess.STDOUT,
            )

    def describe_stack(self):
        sim_env = self.inspect_env("sim")
        mgg_env = self.inspect_env("mgg")
        self.mission = sim_env["SWARMDECK_MISSION_ID"]
        count = int(sim_env.get("SWARMDECK_ROBOT_COUNT") or 4)
        names = mgg_env.get("SWARMDECK_PEER_NAMES")
        self.robots = (
            json.loads(names) if names else [f"robot_{i}" for i in range(count)]
        )
        effective = {name: mgg_env.get(name, "(compose default)") for name in MGG_ENV}
        for name, wanted in zip(MGG_ENV, (self.args.mgg_tour, self.args.mgg_fleet)):
            if wanted is not None and effective[name] != wanted:
                raise TrialError(
                    f"the running stack has {name}={effective[name]}, not {wanted}; "
                    "relaunch instead of --attach"
                )
        return {
            **effective,
            "SWARMDECK_ODOMETRY": sim_env.get("SWARMDECK_ODOMETRY"),
            "SWARMDECK_CONFIG": sim_env.get("SWARMDECK_CONFIG"),
            "realtime_factor": configured_simulation(
                sim_env.get("SWARMDECK_CONFIG"), "realtime_factor", 1.0
            ),
            # 0: the drift odometry dead-reckons the true motion.
            "odometry_drift_percent": configured_simulation(
                sim_env.get("SWARMDECK_CONFIG"), "odometry_drift_percent", 0.0
            ),
            "SWARMDECK_ROBOT_POSES": mgg_env.get("SWARMDECK_ROBOT_POSES"),
            "attach": self.args.attach,
            "minutes": self.args.minutes,
            "snapshot_interval_s": self.args.snapshot_interval,
            "explore": "per-robot" if self.args.per_robot_explore else "fleet",
        }

    def start_recorder(self):
        sessions = self.sessions_mount()
        relative = Path("sim-trials") / self.label / "recorder"
        self.recorder_dir = sessions / relative
        self.recorder_container_dir = f"/app/sessions/{relative.as_posix()}"
        self.docker(
            "cp",
            str(TOOLS / "sim_trial_recorder.py"),
            f"{self.container('sim')}:{RECORDER_CONTAINER_PATH}",
            log="recorder.log",
        )
        # The replay bundle's SwarmDeck revision (tools/replay_bundle.py):
        # the full commit, "-dirty" with local changes, never a tag name.
        described = subprocess.run(
            ["git", "-C", str(REPO), "describe", "--always", "--dirty"]
            + ["--abbrev=40", "--exclude=*"],
            capture_output=True,
            text=True,
            check=False,
        )
        revision = described.stdout.strip() if described.returncode == 0 else ""
        record_replay = replay_recording_enabled(self.args.record_replay)
        script = (
            "source /opt/ros/jazzy/setup.bash && exec python3 "
            f"{RECORDER_CONTAINER_PATH} {self.recorder_container_dir} "
            f"--robots {' '.join(self.robots)}"
            + (" --replay" if record_replay else "")
            + (f" --swarmdeck-revision {shlex.quote(revision)}" if revision else "")
        )
        self.docker(
            "exec",
            "-d",
            self.container("sim"),
            "bash",
            "-c",
            script,
            log="recorder.log",
        )

    def stop_recorder(self):
        # The recorder exits within a second once this exists; created in
        # the container, which owns the directory.
        self.docker(
            "exec",
            self.container("sim"),
            "touch",
            f"{self.recorder_container_dir}/stop",
            log="recorder.log",
            check=False,
        )
        time.sleep(3)

    def wait_ready(self):
        deadline = time.monotonic() + self.args.ready_timeout
        reason = "no answer"
        while time.monotonic() < deadline:
            try:
                clock = self.clock()
                if set(clock.get("robots", {})) >= set(self.robots):
                    ready, reason = fleet_ready(self.fleet(), self.robots)
                    if ready:
                        return
                else:
                    reason = "no ground truth for every robot yet"
            except (OSError, ValueError, KeyError) as exc:
                reason = str(exc)
            time.sleep(5)
        raise TrialError(
            f"stack not ready in {self.args.ready_timeout:.0f} s: {reason}"
        )

    def take_off_drones(
        self,
        drones: list[str],
        sleep=time.sleep,
        clock=time.monotonic,
        poll_s: float = 2.0,
    ) -> list[str]:
        """Launch `drones` from their pads and wait until they are flying, so
        the fleet-wide Explore finds them airborne (a landed drone refuses to
        fly a route). Returns them; TrialError after TAKEOFF_TIMEOUT_S."""
        if not drones:
            return []
        # Before sending: a take-off that fails half-way may have arrived.
        self.drones_launched = list(drones)
        self.gui("takeoff", "commands.jsonl", drones)
        deadline = clock() + TAKEOFF_TIMEOUT_S
        reason = "no answer"
        while clock() < deadline:
            try:
                airborne, reason = drones_airborne(self.fleet(), drones)
            except (OSError, ValueError, KeyError) as exc:
                airborne, reason = False, str(exc)
            if airborne:
                return drones
            sleep(poll_s)
        raise TrialError(
            f"drones not flying {TAKEOFF_TIMEOUT_S:.0f} s after take-off: {reason}"
        )

    def stop_drones(self):
        """The operator's stop for every launched drone
        (``POST /api/robot/<id>/stop``): the drone hovers where it is, from
        a take-off, a flight or a return; it is never landed here. The
        endpoint answers 200 either way and lists the robots it did not
        reach under ``undelivered``: such a drone, or an answer that cannot
        be read, fails the phase."""
        failed = []
        for drone in self.drones_launched:
            request = urllib.request.Request(
                f"{self.args.server_url}/api/robot/{drone}/stop",
                data=b"",
                method="POST",
            )
            try:
                with urllib.request.urlopen(request, timeout=10) as response:
                    answer = json.loads(response.read())
                undelivered = answer["undelivered"]
            except (OSError, ValueError, TypeError, KeyError) as exc:
                failed.append(f"{drone}: no readable answer ({exc})")
                continue
            if drone in undelivered:
                failed.append(f"{drone}: undelivered")
        if failed:
            raise TrialError("drone stop not delivered: " + "; ".join(failed))

    def stop_robots(self, robots: list[str] | None = None):
        """The operator's stop for each robot (all by default): a ground
        robot's navigation ends, a drone hovers."""
        failed = []
        for robot in self.robots if robots is None else robots:
            try:
                self.post(f"/api/robot/{robot}/stop")
            except (OSError, ValueError) as exc:
                failed.append(f"{robot}: {exc}")
        if failed:
            raise TrialError("stop not delivered: " + "; ".join(failed))

    def home(self, sleep=time.sleep) -> dict:
        """The Home phase: send every robot the dashboard's Return Home and
        wait until all of them have been home (``not_home``) for
        HOME_SETTLE_S, or none still away has been navigating
        (``navigating``) for HOME_FINISHED_S once it set off, or ``--home``
        simulated seconds have passed; then stop the robots that are not
        home. Returns and saves ``home.json``."""
        clock = self.clock()
        record = {
            "command_sim_s": clock["sim_s"],
            "command_wall_s": time.time(),
            "timeout_s": self.args.home,
            "robots": self.robots,
        }
        # Before sending: a Return Home that fails half-way may have arrived.
        self.homing = True
        self.gui("home", "commands.jsonl", self.robots)
        print(f"{self.label}: Return Home from sim {clock['sim_s']:.0f} s")
        ended, away, home_since = "timeout", list(self.robots), None
        # A robot's last navigation before Home may have ended "failed".
        set_off, finished_since = set(), None
        last_sim, progressed = clock["sim_s"], time.monotonic()
        while clock["sim_s"] - record["command_sim_s"] < self.args.home:
            sleep(1.0)
            clock = self.clock()
            if clock["sim_s"] > last_sim:
                last_sim, progressed = clock["sim_s"], time.monotonic()
            if time.monotonic() - progressed > CLOCK_WEDGE_S:
                raise TrialError("simulation clock stopped for 300 wall seconds")
            try:
                fleet = self.fleet()
            except (OSError, ValueError, KeyError):
                continue
            positions = {
                robot: row[2:4] for robot, row in clock.get("robots", {}).items()
            }
            away = not_home(positions, self.parked, fleet)
            busy = navigating(away, fleet)
            set_off.update(busy)
            if away:
                home_since = None
            elif home_since is None:
                home_since = clock["sim_s"]
            elif clock["sim_s"] - home_since >= HOME_SETTLE_S:
                ended = "all home"
                break
            if not away or busy or not set_off.issuperset(away):
                finished_since = None
            elif finished_since is None:
                finished_since = clock["sim_s"]
            elif clock["sim_s"] - finished_since >= HOME_FINISHED_S:
                ended = "all finished"
                break
        if away:
            self.stop_robots(away)
        self.homing = False
        end = self.clock()
        record.update(
            end_sim_s=end["sim_s"], end_wall_s=time.time(), ended=ended, away=away
        )
        (self.run / "home.json").write_text(json.dumps(record, indent=2))
        print(f"{self.label}: Home phase ended: {ended}, not home: {away or 'none'}")
        return record

    def post(self, path: str, body: dict | None = None) -> dict:
        request = urllib.request.Request(
            self.args.server_url + path,
            data=json.dumps(body or {}).encode(),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(request, timeout=10) as response:
            return json.loads(response.read())

    def drive_in(self, world_from_navigation: dict, sleep=time.sleep) -> dict:
        """Drive the trial's one robot through the ``--drive-to`` poses (world
        x, y, yaw) in order, each a Navigate goal (``explore_if_unknown``,
        the map is empty). A pose before the last is passed, and the next
        goal sent, once the robot's ground truth is within DRIVE_PASS_M of
        it; the last waits until its navigation succeeds, or fails within
        DRIVE_ARRIVAL_M. A navigation that ends anywhere else sends its goal
        again. After ``--drive-timeout`` simulated seconds, for the whole
        drive, the robot is stopped. Returns ``start.json``'s ``drive_in``:
        arrived means its ground truth ended within DRIVE_ARRIVAL_M of the
        last pose."""
        if len(self.robots) != 1:
            raise TrialError("--drive-to needs a single-robot scenario")
        (robot,) = self.robots
        poses = list(self.args.drive_to)
        frame = invert_se2(world_from_navigation[robot])

        def goal_of(pose):
            gx, gy, gyaw, _ = compose_se2(frame, (*pose, 0.0))
            return {"x": gx, "y": gy, "yaw": gyaw, "explore_if_unknown": True}

        passed = 0
        x, y, yaw = poses[0]
        goal = goal_of(poses[0])
        clock = self.clock()
        sent = clock["sim_s"]
        # A goal after the first counts as ended only once seen under way:
        # until then the status is still the goal before it.
        status, sends, under_way = None, 0, True

        def distance():
            _, _, rx, ry = clock["robots"][robot][:4]
            return math.hypot(rx - x, ry - y)

        def send():
            nonlocal sends
            self.post(f"/api/robot/{robot}/goal", goal)
            sends += 1

        try:
            send()
            print(
                f"{self.label}: driving in to ({x:.2f}, {y:.2f}) from sim {sent:.0f} s"
                + (f", {len(poses)} poses" if len(poses) > 1 else "")
            )
            while True:
                sleep(1.0)
                clock = self.clock()
                previous, status = (
                    status,
                    next(
                        (
                            s.get("nav_status")
                            for s in self.fleet()
                            if s.get("robot_id") == robot
                        ),
                        None,
                    ),
                )
                under_way = under_way or status == "active"
                ended = under_way and status in ("succeeded", "cancelled", "failed")
                if passed < len(poses) - 1:
                    if distance() <= DRIVE_PASS_M:
                        passed += 1
                        x, y, yaw = poses[passed]
                        goal = goal_of(poses[passed])
                        under_way = False
                        send()
                        continue
                elif ended and (status != "failed" or distance() <= DRIVE_ARRIVAL_M):
                    break
                if clock["sim_s"] - sent >= self.args.drive_timeout:
                    self.post(f"/api/robot/{robot}/stop")
                    status = "timeout"
                    break
                if ended and previous != status:
                    send()
        except BaseException:
            try:
                self.post(f"/api/robot/{robot}/stop")
            except (OSError, ValueError) as exc:
                print(f"{self.label}: drive-in stop failed: {exc}", file=sys.stderr)
            raise
        return {
            "goal_world": [x, y, yaw],
            "goal_navigation": goal,
            "poses": len(poses),
            "passed": passed,
            "sent_sim_s": sent,
            "ended_sim_s": clock["sim_s"],
            "nav_status": status,
            "goals_sent": sends,
            "distance_m": round(distance(), 2),
            "arrived": passed == len(poses) - 1 and distance() <= DRIVE_ARRIVAL_M,
        }

    def record_states(self, stop: threading.Event, period_s: float = STATE_PERIOD_S):
        """Append every robot's state to ``robot_states.jsonl`` each period
        until ``stop``. A failed read skips that period: the thread must not
        end before the trial does."""
        started = time.monotonic()
        with (self.run / "robot_states.jsonl").open("a") as sink:
            while True:
                try:
                    robots = self.fleet()
                    try:
                        sim_s = self.clock().get("sim_s")
                    except Exception:
                        sim_s = None
                    t = round(time.monotonic() - started, 2)
                    records = robot_state_records(robots, t, sim_s)
                    for record in records:
                        sink.write(json.dumps(record) + "\n")
                    sink.flush()
                except Exception:
                    pass
                if stop.wait(period_s):
                    return

    def start_state_recorder(self):
        self.state_recorder_stop.clear()
        self.state_recorder = threading.Thread(
            target=self.record_states,
            args=(self.state_recorder_stop,),
            name="sim-trial-states",
            daemon=True,
        )
        self.state_recorder.start()

    def stop_state_recorder(self):
        self.state_recorder_stop.set()
        self.state_recorder.join(timeout=30)
        if self.state_recorder.is_alive():
            raise TrialError("the robot state recorder did not stop")

    def snapshot(self, name: str, keep_grids: bool = False):
        directory = self.run / "snapshots" / name
        directory.mkdir(parents=True, exist_ok=True)
        clock = self.clock()
        command = [
            "python3",
            "/trial/sim_trial_metrics.py",
            "snapshot",
            self.mission,
            "/out",
        ]
        if keep_grids:
            command.append("--keep-grids")
        status = {"name": name}
        try:
            result = self.helper(
                "snapshot",
                *command,
                out=directory,
                log="snapshots.log",
                check=False,
                timeout=self.args.snapshot_timeout,
            )
            status["returncode"] = result.returncode
        except subprocess.TimeoutExpired:
            status["error"] = f"timed out after {self.args.snapshot_timeout:.0f} s"
        (directory / "status.json").write_text(json.dumps(status))
        (directory / "clock.json").write_text(json.dumps(clock))
        try:
            fleet = {"robots": self.fleet(), "wall_s": time.time()}
        except (OSError, ValueError) as exc:
            fleet = {"robots": [], "error": str(exc)}
        (directory / "fleet.json").write_text(json.dumps(fleet))

    def explore(self, start_sim: float) -> dict:
        """Explore until ``--minutes`` simulated minutes have passed, then
        stop; returns and saves ``end.json``.

        Periodic snapshots run on the snapshot worker. A sample that finds
        the previous snapshot still running is skipped and listed, so the
        stop is never later than one loop period after the deadline.
        """
        duration = self.args.minutes * 60.0
        next_sample = self.args.snapshot_interval
        skipped = []
        last_sim, progressed = start_sim, time.monotonic()
        while True:
            now = self.clock()
            elapsed = now["sim_s"] - start_sim
            if now["sim_s"] > last_sim:
                last_sim, progressed = now["sim_s"], time.monotonic()
            if time.monotonic() - progressed > CLOCK_WEDGE_S:
                raise TrialError("simulation clock stopped for 300 wall seconds")
            if elapsed >= duration:
                break
            if elapsed >= next_sample:
                name = f"{int(next_sample):04d}"
                if self.pending_snapshot is None or self.pending_snapshot.done():
                    self.pending_snapshot = self.snapshot_worker.submit(
                        self.snapshot, name
                    )
                    print(f"{self.label}: {elapsed / 60:.1f} min")
                else:
                    skipped.append(name)
                next_sample += self.args.snapshot_interval
            time.sleep(0.5)
        self.gui("stop", "commands.jsonl")
        self.exploring = False
        end = self.clock()
        end["wall_s"] = time.time()
        end["skipped_snapshots"] = skipped
        (self.run / "end.json").write_text(json.dumps(end, indent=2))
        return end

    def wait_for_snapshot(self):
        """Let a periodic snapshot still running finish, within its timeout."""
        if self.pending_snapshot is not None:
            try:
                self.pending_snapshot.result(timeout=self.args.snapshot_timeout + 30)
            except Exception as exc:  # recorded; the final snapshot follows
                print(f"{self.label}: periodic snapshot failed: {exc}")

    def helper(
        self,
        role: str,
        *command,
        out: Path | None = None,
        timeout=60.0,
        user: str | None = None,
        **kw,
    ):
        """``docker run --rm`` in the mapping image, peer maps read-only,
        ``out`` (default: the run directory) at ``/out``. It runs as the host
        user unless ``user`` says otherwise.

        The container is named, so when the call times out or fails (the
        Docker CLI dies, not necessarily its container) it is force-removed
        with a bounded ``docker rm -f``; the original error is re-raised.
        """
        self.helper_count += 1
        name = f"sim-trial-{role}-{os.getpid()}-{self.helper_count}"
        try:
            return self.docker(
                "run",
                "--rm",
                "--name",
                name,
                "--network",
                "none",
                "-u",
                user or f"{os.getuid()}:{os.getgid()}",
                "-v",
                f"{self.project}_peer_maps:/maps:ro",
                "-v",
                f"{TOOLS}:/trial:ro",
                "-v",
                f"{(out or self.run).resolve()}:/out",
                self.args.mapping_image,
                *command,
                timeout=timeout,
                **kw,
            )
        except BaseException:
            self.remove_helper(name)
            raise

    def remove_helper(self, name: str):
        """Best effort, bounded: never raises."""
        try:
            self.docker(
                "rm", "-f", name, check=False, capture=True, timeout=HELPER_CLEANUP_S
            )
        except Exception as exc:
            print(f"{self.label}: could not remove helper {name}: {exc}")

    def product_state(self) -> dict:
        raw = self.helper(
            "products",
            "python3",
            "/trial/sim_trial_metrics.py",
            "products",
            self.mission,
            capture=True,
        )
        return json.loads(raw)

    def settle_products(self) -> bool:
        """Wait until no product changes for SETTLE_S (at most
        SETTLE_TIMEOUT_S); recorded in ``maps.json``."""
        settled, _ = wait_settled(self.product_state)
        self.maps_report.setdefault("settled", []).append(settled)
        return settled

    def request_archive(self, sleep=time.sleep):
        """Ask the throttled archival loop for a current ``<peer>/mola`` and
        check, for every expected robot, that it was built from the snapshot
        it had at the request (or a newer one), within ``--archive-wait``."""
        before = self.product_state()
        targets = {
            robot: (before.get(robot) or {}).get("snapshot_sha256")
            for robot in self.robots
        }
        self.maps_report["archive_targets"] = targets
        self.docker(
            "exec",
            self.container("mapping"),
            "sh",
            "-c",
            'for d in /maps/"$SWARMDECK_MISSION_ID"/*/mola; do '
            'touch "$d/archive.request"; done',
            log="archive.log",
            timeout=60,
        )
        deadline = time.monotonic() + self.args.archive_wait
        published = archive_published(self.robots, targets, before)
        while not all_published(published) and time.monotonic() < deadline:
            sleep(2.0)
            try:
                published = archive_published(
                    self.robots, targets, self.product_state()
                )
            except (subprocess.SubprocessError, ValueError) as exc:
                print(f"{self.label}: product state unavailable: {exc}")
        self.maps_report["archive_published"] = published

    def stop_publishers(self):
        """Stop the mapping and peer services, so nothing replaces or prunes
        a product while the maps are archived (the stack is torn down next;
        with ``--keep-stack`` they stay stopped).

        Each container must then be confirmed stopped (``docker inspect``
        ``State.Running`` false); one that is running or cannot be found
        raises TrialError, and the archive and the run are not accepted.
        """
        self.publishers_stopped = False
        try:
            self._stop_and_confirm_publishers()
        except TrialError:
            raise
        except Exception as exc:
            self.publishers_reason = (
                f"publishers not stopped: {type(exc).__name__}: {exc}"
            )
            raise
        self.publishers_stopped = True

    def _stop_and_confirm_publishers(self):
        publishers = [self.container("mapping")] + [
            self.container(f"peer{index}") for index in range(len(self.robots))
        ]
        try:
            self.docker(
                "stop",
                "-t",
                "30",
                *publishers,
                log="maps.log",
                check=False,
                timeout=120,
            )
        except subprocess.TimeoutExpired:
            pass  # what matters is what inspect confirms
        not_stopped = []
        for name in publishers:
            try:
                state = self.docker(
                    "inspect",
                    "-f",
                    "{{.State.Running}}",
                    name,
                    capture=True,
                    check=False,
                    timeout=30,
                ).strip()
            except subprocess.SubprocessError:
                state = ""
            if state != "false":
                not_stopped.append(
                    f"{name} {'running' if state == 'true' else 'not found'}"
                )
        if not_stopped:
            self.publishers_reason = "publishers not stopped: " + ", ".join(not_stopped)
            raise TrialError(self.publishers_reason)

    def save_maps(self):
        """Archive the mission's peer maps, with the publishers stopped, and
        check that every archived product index has its members and its own
        generation's ``source.json``. Raises TrialError otherwise;
        ``maps.json`` records the result."""
        target = self.run / f"peer_maps-{self.mission}.tgz"
        try:
            # The mapping workers write root-only (0600) epoch files, so tar
            # runs as root and then hands the archive to the host user; tar's
            # own status decides.
            archive = f"/out/{target.name}"
            result = self.helper(
                "tar",
                "sh",
                "-c",
                f"tar czf {archive} --exclude='.staging*' -C /maps"
                f" {shlex.quote(self.mission)}; status=$?;"
                f" chown {os.getuid()}:{os.getgid()} {archive};"
                ' exit "$status"',
                user="0:0",
                log="maps.log",
                check=False,
                timeout=600,
            )
            problems = (
                metrics.archive_problems(target, self.mission)
                if result.returncode == 0
                else None
            )
            self.maps_report["archive"] = {
                "returncode": result.returncode,
                "problems": problems,
            }
            self.maps_report["ok"] = result.returncode == 0 and not problems
            if self.maps_report["ok"] and not self.publishers_stopped:
                # Copied best effort, but a publisher may have written into it.
                self.maps_report["ok"] = False
                self.maps_report["reason"] = self.publishers_reason
                raise TrialError(self.publishers_reason)
            if not self.maps_report["ok"]:
                raise TrialError(
                    f"peer maps not saved coherently: {self.maps_report['archive']}"
                )
        finally:
            (self.run / "maps.json").write_text(json.dumps(self.maps_report, indent=2))

    def save_logs(self):
        logs = self.run / "logs"
        logs.mkdir(exist_ok=True)
        names = self.docker(
            "ps",
            "-a",
            "--filter",
            f"label=com.docker.compose.project={self.project}",
            "--format",
            "{{.Names}}",
            capture=True,
            check=False,
        ).split()
        for name in names:
            with (logs / f"{name}.log").open("w") as stream:
                subprocess.run(
                    ["docker", "logs", "--timestamps", name],
                    stdout=stream,
                    stderr=subprocess.STDOUT,
                    check=False,
                )

        def evidence_lines():
            for path in sorted(logs.glob("*.log")):
                with path.open(errors="replace") as stream:
                    yield from stream

        with (self.run / "commands.jsonl").open("a") as sink:
            archive_operator_commands(evidence_lines(), sink)
        with (self.run / "obstacle_cells.jsonl").open("w") as sink:
            stats = extract_wall_refusals(evidence_lines(), sink)
        (self.run / "obstacle_cells_stats.json").write_text(json.dumps(stats, indent=2))
        mgg = logs / f"{self.container('mgg')}.log"
        if mgg.exists():
            shutil.copy2(mgg, self.run / "mgg.log")
        # Fail loudly only after preserving the independent run evidence.
        extract_exploration_events(self.run)

    def teardown(self):
        if self.args.keep_stack and self.teardown_reason is None:
            return
        with (self.run / "down.log").open("a") as stream:
            if self.args.keep_stack:
                note = f"tearing the stack down despite --keep-stack: {self.teardown_reason}"
                print(f"{self.label}: {note}", file=sys.stderr)
                stream.write(note + "\n")
                stream.flush()
            subprocess.run(
                [str(REPO / "scripts" / "sim-up"), "--down"],
                cwd=REPO,
                stdout=stream,
                stderr=subprocess.STDOUT,
                check=False,
            )
            self.remove_networks_and_volumes(stream)

    def remove_networks_and_volumes(self, stream) -> None:
        """A trial that started its stack removes that stack's Compose
        network and volumes when it tears it down, unless the project is the
        operator's default (``swarmdeck``, in any slot). The peer maps are in
        the run directory by then (save_maps). A failure is written to
        ``stream`` (down.log), never raised: thirty-six left-over networks
        exhausted Docker's address pools on 2026-11-18."""
        if self.args.attach or re.fullmatch(r"swarmdeck(-slot\d+)?", self.project):
            return
        for kind in ("network", "volume"):
            try:
                listed = subprocess.run(
                    ["docker", kind, "ls", "-q", "--filter"]
                    + [f"label=com.docker.compose.project={self.project}"],
                    capture_output=True,
                    text=True,
                    check=True,
                    timeout=60,
                ).stdout.split()
                if listed:
                    subprocess.run(
                        ["docker", kind, "rm", *listed],
                        stdout=stream,
                        stderr=subprocess.STDOUT,
                        check=True,
                        timeout=120,
                    )
            except (OSError, subprocess.SubprocessError) as exc:
                stream.write(f"{self.project}: {kind}s not removed: {exc}\n")
                stream.flush()

    def phase(self, name: str, action) -> bool:
        """Run one cleanup phase; a failure is recorded, never raised."""
        try:
            action()
        except Exception as exc:
            self.phases[name] = f"failed: {type(exc).__name__}: {exc}"
            print(f"{self.label}: {name} {self.phases[name]}", file=sys.stderr)
            return False
        self.phases[name] = "ok"
        return True

    def copy_trajectory(self):
        if (self.recorder_dir / "trajectory.csv").exists():
            shutil.copy2(self.recorder_dir / "trajectory.csv", self.run)
        # The default run directory is the recorder's parent; any other gets
        # a copy of the replay recording at the same relative path.
        replay = self.recorder_dir / "replay"
        target = self.run / "recorder" / "replay"
        if replay.is_dir() and replay.resolve() != target.resolve():
            shutil.copytree(replay, target, dirs_exist_ok=True)

    def run_trial(self):
        """Launch, wait, explore and take the final snapshot."""
        self.launch()
        parameters = self.describe_stack()
        print(f"{self.label}: mission {self.mission}, robots {self.robots}")
        self.start_recorder()
        self.wait_ready()
        self.start_state_recorder()
        parked = {robot["robot_id"]: robot for robot in self.fleet()}
        clock = self.clock()
        start = {
            "sim_s": clock["sim_s"],
            "wall_s": time.time(),
            "mission": self.mission,
            "robots": self.robots,
            "parameters": parameters,
            "world_from_navigation": {
                robot: calibrate_world_from_navigation(
                    clock["robots"][robot], parked[robot]
                )
                for robot in self.robots
            },
        }
        self.parked = {
            robot: tuple(clock["robots"][robot][2:4]) for robot in self.robots
        }
        self.snapshot("0000")
        # After the parked calibration: a drone leaves its pad first.
        start["drones"] = self.take_off_drones(fleet_drones(list(parked.values())))
        (self.run / "start.json").write_text(json.dumps(start, indent=2))
        if self.args.drive_to:
            start["drive_in"] = self.drive_in(start["world_from_navigation"])
            (self.run / "start.json").write_text(json.dumps(start, indent=2))
            print(f"{self.label}: drive-in {start['drive_in']}")
        # From here until the stop, an exceptional exit must stop the fleet.
        self.exploring = True
        self.gui("start", "commands.jsonl")
        # The parked snapshot remains the map/calibration baseline. Takeoff,
        # the drive-in and preparation must not consume the exploration time.
        exploration_start = self.clock()["sim_s"]
        start["exploration_start_sim_s"] = exploration_start
        start["exploration_start_wall_s"] = time.time()
        (self.run / "start.json").write_text(json.dumps(start, indent=2))
        print(f"{self.label}: exploring from sim {exploration_start:.0f} s")
        self.explore(exploration_start)
        self.wait_for_snapshot()
        self.settle_products()
        duration = self.args.minutes * 60.0
        final = f"{int(duration):04d}"
        self.snapshot(final, keep_grids=True)
        # Required: without it the trial is incomplete and its coverage stale.
        error = validate_snapshot(self.run / "snapshots" / final, self.robots)
        end = json.loads((self.run / "end.json").read_text())
        end.update(final_snapshot=final, final_snapshot_error=error)
        (self.run / "end.json").write_text(json.dumps(end, indent=2))
        if error:
            print(f"{self.label}: trial incomplete: {error}", file=sys.stderr)
        # A stale archival product is reported in maps.json, not fatal.
        self.phase("request_archive", self.request_archive)
        if self.args.home:
            self.home()
            # The map the robots came home on (snapshots/home), with its grids.
            self.snapshot("home", keep_grids=True)

    def execute(self) -> dict:
        """The whole trial. Whatever fails, the artifacts are saved phase by
        phase and the stack is torn down; ``outcome.json`` says what failed."""
        if self.run is None:
            self.run = REPO / "sessions" / "sim-trials" / self.label
        self.run.mkdir(parents=True, exist_ok=False)
        self.phases: dict[str, str] = {}
        self.exploring = False
        error = None
        # Reasons the run cannot count as complete although it ran through.
        incomplete: list[str] = []
        try:
            try:
                self.run_trial()
            except BaseException as exc:
                error = f"{type(exc).__name__}: {exc}"
                if self.drones_launched:
                    # Latched before any stop is sent: an interrupt while a
                    # stop is pending must not leave the stack up.
                    self.teardown_reason = UNATTENDED_DRONE
                if self.exploring:
                    # Even with --keep-stack, the robots must not keep going.
                    self.phase(
                        "stop_explore", lambda: self.gui("stop", "commands.jsonl")
                    )
                if self.homing:
                    self.phase("stop_robots", self.stop_robots)
                if self.drones_launched:
                    # Nor a drone, from its take-off on: its flight
                    # controller carries on without the trial. Stop it
                    # before the lengthy cleanup (the stop also cancels
                    # its automatic relaunch); the stack goes
                    # whatever --keep-stack says (UNATTENDED_DRONE).
                    self.phase("stop_drones", self.stop_drones)
                raise
            finally:
                if self.state_recorder is not None:
                    self.phase("stop_state_recorder", self.stop_state_recorder)
                if self.recorder_dir is not None:
                    self.phase("stop_recorder", self.stop_recorder)
                    self.phase("copy_trajectory", self.copy_trajectory)
                if self.mission:
                    if not self.phase("stop_publishers", self.stop_publishers):
                        incomplete.append(self.publishers_reason)
                    self.phase("save_maps", self.save_maps)
                self.phase("save_logs", self.save_logs)
        finally:
            self.phase("teardown", self.teardown)
            self.snapshot_worker.shutdown(wait=False)
            outcome = {
                "completed": error is None and not incomplete,
                "error": error or (incomplete[0] if incomplete else None),
                "incomplete_reasons": incomplete,
                "teardown_reason": self.teardown_reason,
                "phases": self.phases,
            }
            self.phase(
                "outcome",
                lambda: (self.run / "outcome.json").write_text(
                    json.dumps(outcome, indent=2)
                ),
            )
        result = analyze(self.run)
        print(summary_line(result))
        return result


# -------------------------------------------------------------------- cli


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    commands = result.add_subparsers(dest="command", required=True)
    run = commands.add_parser("run", help="launch (or attach), explore, score")
    run.add_argument("--attach", action="store_true", help="use the running stack")
    run.add_argument("--scenario", default="subt_finals")
    run.add_argument("--render", default="gpu")
    run.add_argument("--odometry", default="fast_livo2")
    run.add_argument("--robot-poses", default="cslam")
    run.add_argument("--build", action="store_true", help="let sim-up build images")
    run.add_argument(
        "--record-replay",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="record replay bags (default: on)",
    )
    run.add_argument(
        "--mgg-tour",
        choices=("0", "1"),
        help="SWARMDECK_MGG_TOUR for the launch (default: environment, then 1)",
    )
    run.add_argument(
        "--mgg-fleet",
        choices=("0", "1"),
        help="SWARMDECK_MGG_FLEET for the launch (default: environment, then 0)",
    )
    run.add_argument(
        "--minutes",
        type=float,
        default=MAX_MINUTES,
        help=f"simulated minutes, at most {MAX_MINUTES:g}",
    )
    run.add_argument("--snapshot-interval", type=float, default=60.0)
    run.add_argument("--snapshot-timeout", type=float, default=120.0)
    run.add_argument("--ready-timeout", type=float, default=900.0)
    run.add_argument("--archive-wait", type=float, default=60.0)
    run.add_argument(
        "--drive-to",
        action="append",
        type=lambda text: tuple(float(v) for v in text.split(",")),
        metavar="X,Y,YAW",
        help="Navigate the (single) robot to this world pose before Explore; "
        "repeat for a route of poses, driven in order",
    )
    run.add_argument(
        "--drive-timeout",
        type=float,
        default=180.0,
        help="simulated s, for the whole drive",
    )
    run.add_argument(
        "--home",
        type=float,
        default=0.0,
        metavar="SECONDS",
        help="after the exploration, send Return Home to every robot and wait "
        "up to this many simulated seconds (0: no Home phase)",
    )
    run.add_argument("--per-robot-explore", action="store_true")
    run.add_argument("--keep-stack", action="store_true")
    run.add_argument("--label")
    run.add_argument("--run-dir", help="default: sessions/sim-trials/<label>")
    run.add_argument(
        "--server-url",
        default=sim_slot.server_url(sim_slot.sim_slot()),
        help="default: the server of this SWARMDECK_SIM_SLOT",
    )
    run.add_argument("--mapping-image", default=MAPPING_IMAGE)
    again = commands.add_parser("analyze", help="recompute the metrics of saved runs")
    again.add_argument("runs", nargs="+", type=Path)
    return result


def validate_timings(args) -> None:
    """Every timing option finite and bounded; SystemExit otherwise."""
    bounds = {
        "minutes": (0.0, MAX_MINUTES, False),
        "snapshot_interval": (0.0, 600.0, False),
        "snapshot_timeout": (0.0, 600.0, False),
        "ready_timeout": (0.0, 3600.0, False),
        "archive_wait": (0.0, 600.0, True),
        "drive_timeout": (0.0, MAX_MINUTES * 60.0, False),
        "home": (0.0, MAX_MINUTES * 60.0, True),
    }
    for name, (low, high, zero_allowed) in bounds.items():
        value = getattr(args, name)
        above = value >= low if zero_allowed else value > low
        if not (math.isfinite(value) and above and value <= high):
            flag = "--" + name.replace("_", "-")
            lowest = f"at least {low:g}" if zero_allowed else f"above {low:g}"
            raise SystemExit(f"{flag} must be {lowest} and at most {high:g}: {value}")
    for pose in args.drive_to or ():
        if len(pose) != 3 or not all(map(math.isfinite, pose)):
            raise SystemExit(
                f"--drive-to must be three finite numbers X,Y,YAW: {pose}"
            )


def _interrupt(number, frame):
    raise KeyboardInterrupt(f"signal {number}")


def interrupt_on_signals():
    """SIGINT and SIGTERM interrupt the run, so its save and teardown phases
    still run. A job started in the background by a non-interactive shell
    inherits SIGINT as ignored, and SIGTERM would otherwise end it at once."""
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)


def main(argv=None) -> int:
    args = parser().parse_args(argv)
    if args.command == "run":
        validate_timings(args)
        interrupt_on_signals()
        result = Trial(args).execute()
        return 0 if result.get("complete") else 1
    results = [analyze(run) for run in args.runs]
    for result in results:
        print(summary_line(result))
    if len(results) > 1:
        paired = paired_fractions(results)
        (args.runs[0].parent / "paired-coverage.json").write_text(
            json.dumps(paired, indent=2)
        )
        print(f"union of final coverage: {paired['union_area_m2']:.1f} m²")
        for name, series in paired["runs"].items():
            final = series[-1]["fraction"] if series else None
            print(f"  {name}: final fraction {final}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (TrialError, subprocess.CalledProcessError) as exc:
        print(f"sim_trial: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc
