#!/usr/bin/env python3
"""Record a live drone scout run and judge it against the success criteria.

Drone scout design §1: on the SubT simulation with 4 ground robots + 1 drone,
the drone explores ahead of the ground robots and its map merges with
theirs; it returns home and lands automatically with at least the reserve
left, recharges and relaunches; no collisions.

The judge reads robot_state records, one JSON object per line with the
recording time `t`: `tools/sim_trial.py run --scenario subt_drone` writes
them to `<run>/robot_states.jsonl`; `record` below writes them from the
dashboard socket for a stack brought up by hand.

    # record 20 min from the dashboard server, launching the drone first
    python3 scripts/drone_run_report.py record --url ws://localhost:8080/ws \
        --out sessions/drone-run.jsonl --duration 1200 --drone robot_4
    # judge it
    python3 scripts/drone_run_report.py judge sessions/drone-run.jsonl \
        --drone robot_4 --ground robot_0 robot_1 robot_2 robot_3

Tracking error at 3 and 5 m/s and EGO's rates are measured by
swarmdeck_sim/nodes/drone_flight_check.py (docs/operations/drone-scout.md).
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
import time
from pathlib import Path

# Checks of the run that cannot be made; reported, never failed.
SKIPPED = {
    "fleet_award": (
        "N/A (blocked): MGG's fleet auction is off (SWARMDECK_MGG_FLEET=0) "
        "until SwarmDeck stops leasing MGG exploration targets, so no fleet "
        "award can list or omit the drone"
    ),
}


def load_records(path) -> list[dict]:
    return [
        json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()
    ]


def _of(records, robot_id):
    return [r for r in records if r.get("robot_id") == robot_id]


def _xy(record):
    pose = record.get("pose") or {}
    try:
        x, y = float(pose["x"]), float(pose["y"])
    except (KeyError, TypeError, ValueError):
        return None
    return (x, y) if math.isfinite(x) and math.isfinite(y) else None


def farthest_from_start(records, robot_id) -> float:
    """Farthest horizontal distance from the robot's first recorded pose.

    The dashboard shows poses in its shared frame, where the fleet starts in
    the hangar, not at the origin."""
    start = None
    best = 0.0
    for r in _of(records, robot_id):
        xy = _xy(r)
        if xy is None:
            continue
        if start is None:
            start = xy
        best = max(best, math.hypot(xy[0] - start[0], xy[1] - start[1]))
    return best


def _states(records, robot_id):
    return [
        (r["t"], r["flight"])
        for r in _of(records, robot_id)
        if isinstance(r.get("flight"), dict)
    ]


def landings(records, robot_id) -> list[dict]:
    """Each touchdown (-> landed), whether it followed a low-battery return,
    and the flight time left at it."""
    out = []
    previous = None
    returning = False
    for t, flight in _states(records, robot_id):
        codes = {a.get("code") for a in flight.get("alerts") or []}
        if flight["state"] == "returning" or "low_battery_return" in codes:
            returning = True
        if flight["state"] == "landed" and previous not in (None, "landed"):
            out.append(
                {"t": t, "automatic": returning, "remaining_s": flight["remaining_s"]}
            )
            returning = False
        previous = flight["state"]
    return out


def relaunched_after_recharge(records, robot_id) -> bool:
    """A take-off after a recharge. taking_off lasts at least the climb and
    the 2 s hold (3.5 s to 1.2 m), which a 1 Hz recording sees."""
    recharging = False
    for _t, flight in _states(records, robot_id):
        if (
            flight["state"] == "landed"
            and (flight.get("recharge_remaining_s") or 0) > 0
        ):
            recharging = True
        if recharging and flight["state"] == "taking_off":
            return True
    return False


def collision_alerts(records, robot_id) -> int:
    count = 0
    active = False
    for _t, flight in _states(records, robot_id):
        now = any(a.get("code") == "collision" for a in flight.get("alerts") or [])
        count += int(now and not active)
        active = now
    return count


def _closure_peers(records, robot_id) -> set[str]:
    peers = set()
    for r in _of(records, robot_id):
        by_peer = (r.get("peer_slam") or {}).get("by_peer") or {}
        peers |= {peer for peer, count in by_peer.items() if count}
    return peers


def merged_with(records, robot_id, others=()) -> set[str]:
    """Robots with a verified closure to `robot_id`, as either side reports
    it: a closure is counted by the peer that registered it."""
    peers = _closure_peers(records, robot_id)
    peers |= {other for other in others if robot_id in _closure_peers(records, other)}
    return peers


def run_report(records, drone, ground, reserve_s) -> dict:
    ground_far = max((farthest_from_start(records, g) for g in ground), default=0.0)
    automatic = [
        landing for landing in landings(records, drone) if landing["automatic"]
    ]
    return {
        "drone_farthest_m": farthest_from_start(records, drone),
        "ground_farthest_m": ground_far,
        "merged_with": sorted(merged_with(records, drone, ground) & set(ground)),
        "automatic_landings": automatic,
        "reserve_s": reserve_s,
        "relaunched": relaunched_after_recharge(records, drone),
        "collisions": collision_alerts(records, drone),
        "skipped": dict(SKIPPED),
    }


def report_failures(report) -> list[str]:
    failures = []
    if not report["drone_farthest_m"] > report["ground_farthest_m"]:
        failures.append("the drone did not explore ahead of the ground robots")
    if not report["merged_with"]:
        failures.append("the drone's map did not merge with a ground robot's")
    landed = report["automatic_landings"]
    if not landed:
        failures.append("no automatic return and landing")
    elif any(landing["remaining_s"] < report["reserve_s"] for landing in landed):
        failures.append("an automatic landing used the reserve")
    if not report["relaunched"]:
        failures.append("no relaunch after recharging")
    if report["collisions"]:
        failures.append(f"{report['collisions']} collision(s)")
    return failures


async def record(url, path, duration_s, drone) -> None:
    """Record every robot_state; launch the drone and start it exploring."""
    import websockets

    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    launched = exploring = False
    async with websockets.connect(url, max_size=None) as ws:
        with out.open("w") as sink:
            while time.monotonic() - start < duration_s:
                try:
                    raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
                except asyncio.TimeoutError:
                    continue
                msg = json.loads(raw)
                robots = (
                    msg.get("robots", [])
                    if msg.get("type") == "fleet_change"
                    else [msg]
                )
                for robot in robots:
                    if robot.get("type", "robot_state") != "robot_state":
                        continue
                    t = round(time.monotonic() - start, 2)
                    sink.write(json.dumps({"t": t, **robot}) + "\n")
                    if robot.get("robot_id") != drone:
                        continue
                    flight = robot.get("flight") or {}
                    if not launched and flight.get("state") == "landed":
                        await ws.send(
                            json.dumps(
                                {
                                    "type": "flight_command",
                                    "robot_id": drone,
                                    "action": "takeoff",
                                }
                            )
                        )
                        launched = True
                    if launched and not exploring and flight.get("state") == "flying":
                        await ws.send(
                            json.dumps({"type": "start_explore", "robot_id": drone})
                        )
                        exploring = True


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="command", required=True)
    rec = sub.add_parser("record")
    rec.add_argument("--url", default="ws://localhost:8080/ws")
    rec.add_argument("--out", required=True)
    rec.add_argument("--duration", type=float, default=1200.0)
    rec.add_argument("--drone", default="robot_4")
    judge = sub.add_parser("judge")
    judge.add_argument("path")
    judge.add_argument("--drone", default="robot_4")
    judge.add_argument(
        "--ground", nargs="+", default=["robot_0", "robot_1", "robot_2", "robot_3"]
    )
    judge.add_argument("--reserve-s", type=float, default=120.0)
    args = ap.parse_args(argv)
    if args.command == "record":
        asyncio.run(record(args.url, args.out, args.duration, args.drone))
        return 0
    result = run_report(
        load_records(args.path), args.drone, args.ground, args.reserve_s
    )
    result["failures"] = report_failures(result)
    print(json.dumps(result, indent=2))
    return 2 if result["failures"] else 0


if __name__ == "__main__":
    sys.exit(main())
