"""Read simulation fleet geometry once per second through the operator tunnel."""

import argparse
from collections import Counter
from http.client import HTTPConnection, HTTPException
import json
import os
from pathlib import Path
import re
import time
from uuid import UUID

from ideas_map_geometry import checked_mapping, number, unique
from autonomy.slam_status import peer_status

PORT = 5273
MAX_SECONDS = 86400
MAX_BYTES = 4 * 1024 * 1024
FATAL = {
    "foreign_mission",
    "non_simulation",
    "fleet_changed",
    "invalid_fleet",
    "redirect",
}


class Rejected(Exception):
    """Only fixed reason codes, never untrusted response text."""


def read_fleet(port):
    # Direct HTTPConnection neither uses HTTP_PROXY nor follows redirects.
    if port != PORT:
        raise Rejected("invalid_port")
    connection = HTTPConnection("127.0.0.1", port, timeout=0.9)
    try:
        connection.request("GET", "/api/fleet", headers={"Cache-Control": "no-cache"})
        with connection.getresponse() as response:
            if 300 <= response.status < 400:
                raise Rejected("redirect")
            if response.status != 200:
                raise Rejected("http_status")
            body = response.read(MAX_BYTES + 1)
            if len(body) > MAX_BYTES:
                raise Rejected("oversize")
            return body
    finally:
        connection.close()


def rows_for(frame, mission, expected):
    robots = frame["robots"]
    if not isinstance(robots, list) or not 2 <= len(robots) <= 6:
        raise Rejected("invalid_fleet")
    names = {f"robot_{i}" for i in range(len(robots))}
    if (
        any(
            not isinstance(r, dict) or not isinstance(r.get("robot_id"), str)
            for r in robots
        )
        or {r["robot_id"] for r in robots} != names
    ):
        raise Rejected("invalid_fleet")
    if expected is not None and expected != names:
        raise Rejected("fleet_changed")
    # Verify the whole fleet before reading geometry. An offline first robot
    # must never hide evidence that another robot belongs to a different run.
    for robot in robots:
        adapter = robot.get("adapter")
        if not isinstance(adapter, str) or not adapter.startswith("adapter_sim/"):
            raise Rejected("non_simulation")
        for key in ("live_mapping", "peer_slam"):
            field = robot.get(key)
            if field is not None and (
                not isinstance(field, dict)
                or field.get("mission_id") != mission
                or field.get("robot_id") != robot["robot_id"]
            ):
                raise Rejected("foreign_mission")
    rows = {}
    for robot in robots:
        name = robot["robot_id"]
        if robot.get("online") is not True:
            raise Rejected("offline")
        mapping = robot.get("live_mapping")
        if mapping is None:
            raise Rejected("missing_mapping")
        live = checked_mapping(mapping, name, mission)
        if not re.fullmatch(r"component:[0-9a-f]{24}", live["component_id"]):
            raise Rejected("invalid_component")
        # Only protocol-validated scalars, poses and transforms, never path
        # history, operator data, camera URLs or raw peer/error records.
        row = {
            k: live[k]
            for k in (
                "robot_id",
                "mission_id",
                "component_id",
                "navigation_frame",
                "robot_map_epoch",
                "run_id",
                "map_epoch",
                "mapping_graph_revision",
                "solution_order",
                "T_component_navigation",
                "authority_age_s",
                "pose",
                "home",
                "goal",
            )
            if k in live
        }
        row.update(
            online=True,
            t_wall=number(robot["t_wall"]),
            telemetry_age_s=mapping["telemetry_age_s"],
        )
        if row["t_wall"] < 0:
            raise Rejected("invalid_timestamp")
        if robot.get("nav_status") in (
            "idle",
            "active",
            "succeeded",
            "failed",
            "cancelled",
        ):
            row["nav_status"] = robot["nav_status"]
        if robot.get("peer_slam") is not None:
            peer = peer_status(robot["peer_slam"], name, mission)
            if peer["run_id"] != live["run_id"]:
                raise Rejected("peer_epoch_mismatch")
            row["stats"] = {
                k: peer[k]
                for k in ("verified", "rejected", "keyframes", "closure_total")
                if k in peer
            }
        rows[name] = row
    return rows


def sample(port, mission, expected):
    start = time.monotonic()
    try:
        body = read_fleet(port)
        utc = time.time_ns() // 1_000_000
        rtt = time.monotonic() - start
        try:
            frame = json.loads(body, object_pairs_hook=unique)
        except (ValueError, RecursionError):
            raise Rejected("invalid_json") from None
        return dict(utc=utc, rtt=rtt, rows=rows_for(frame, mission, expected))
    except Rejected as exc:
        code = str(exc)
    except (OSError, HTTPException):
        code = "transport"
    except (KeyError, ValueError, TypeError, IndexError, AttributeError, OverflowError):
        code = "invalid_telemetry"
    return dict(utc=time.time_ns() // 1_000_000, error=code)


def collect(path, mission, seconds, port):
    if (
        str(UUID(mission)) != mission
        or type(seconds) is not int
        or not 1 <= seconds <= MAX_SECONDS
        or port != PORT
    ):
        raise ValueError("invalid mission, duration or port")
    expected = None
    counts = Counter()
    with path.open("x", encoding="utf-8") as stream:
        start = time.monotonic()
        for tick in range(seconds):
            wait = start + tick - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            # Never burst-poll to catch up after a slow response.
            if time.monotonic() >= start + tick + 1:
                counts["missed_slot"] += 1
                continue
            row = sample(port, mission, expected)
            if "rows" in row:
                expected = set(row["rows"])
            stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
            stream.flush()
            outcome = row.get("error", "sampled")
            counts[outcome] += 1
            if outcome in FATAL:
                break
        os.fsync(stream.fileno())
    return counts


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--mission", required=True)
    cli.add_argument("--seconds", type=int, required=True)
    cli.add_argument("--port", type=int, choices=[PORT], default=PORT)
    args = cli.parse_args(argv)
    try:
        counts = collect(args.output, args.mission, args.seconds, args.port)
    except (ValueError, OSError) as exc:
        cli.error(str(exc))
    print(json.dumps(counts))
    return 0 if counts["sampled"] and not counts.keys() & FATAL else 1


if __name__ == "__main__":
    raise SystemExit(main())
