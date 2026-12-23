"""Run the requested autonomous exploration interval on a simulated fleet."""

from __future__ import annotations

import argparse
import asyncio
import json
import signal
import urllib.request
from typing import Any
from uuid import uuid4


def fleet_ready(frame: dict[str, Any], robot_ids: set[str]) -> bool:
    """Whether every expected robot is online with fresh same-mission mapping."""
    robots = frame.get("robots")
    if not isinstance(robots, list):
        return False
    by_id = {r.get("robot_id"): r for r in robots if isinstance(r, dict)}
    ready = all(
        (robot := by_id.get(robot_id))
        and robot.get("online") is True
        and "explore" in robot.get("capabilities", [])
        and isinstance(robot.get("live_mapping"), dict)
        and robot["live_mapping"].get("mission_id")
        and type(robot["live_mapping"].get("telemetry_age_s")) in (int, float)
        and 0 <= robot["live_mapping"]["telemetry_age_s"] <= 3.0
        and isinstance(robot.get("peer_slam"), dict)
        and robot["peer_slam"].get("mission_id", robot["live_mapping"]["mission_id"])
        == robot["live_mapping"]["mission_id"]
        and type(robot["live_mapping"].get("robot_map_epoch")) is int
        and type(robot["peer_slam"].get("robot_map_epoch")) is int
        and robot["live_mapping"].get("robot_map_epoch")
        == robot["peer_slam"]["robot_map_epoch"]
        for robot_id in robot_ids
    )
    if not ready:
        return False
    missions = {by_id[robot_id]["live_mapping"]["mission_id"] for robot_id in robot_ids}
    return len(missions) == 1


def read_fleet(url: str) -> dict[str, Any]:
    with urllib.request.urlopen(url, timeout=5) as response:
        payload = json.loads(response.read())
    return payload if isinstance(payload, dict) else {}


def command_correlates(frame: dict[str, Any], command_id: str, robot_id: str) -> bool:
    return (
        frame.get("type") == "command_result"
        and (
            frame.get("command_id") == command_id
            or frame.get("request_id") == command_id
        )
        and frame.get("robot_id") == robot_id
        and frame.get("command") == "explore"
    )


def command_accepted(frame: dict[str, Any], command_id: str, robot_id: str) -> bool:
    return (
        command_correlates(frame, command_id, robot_id)
        and frame.get("outcome") == "accepted"
    )


async def start_robot(ws: Any, robot_id: str, stopped: asyncio.Event) -> bool:
    """Retry transient MGG service-start races until the robot admits Explore."""
    attempts = 24
    for attempt in range(attempts):
        if stopped.is_set():
            return False
        command_id = str(uuid4())
        await ws.send(
            json.dumps(
                {
                    "type": "start_explore",
                    "robot_id": robot_id,
                    "command_id": command_id,
                }
            )
        )
        refused = False
        deadline = asyncio.get_running_loop().time() + 10
        while not stopped.is_set() and asyncio.get_running_loop().time() < deadline:
            try:
                raw = await asyncio.wait_for(ws.recv(), timeout=1)
            except asyncio.TimeoutError:
                continue
            try:
                result = json.loads(raw)
            except (TypeError, ValueError):
                continue
            if not isinstance(result, dict) or not command_correlates(
                result, command_id, robot_id
            ):
                continue
            if command_accepted(result, command_id, robot_id):
                print(f"[sim] exploration accepted by {robot_id}", flush=True)
                return True
            if result.get("type") == "command_result":
                print(
                    f"[sim] exploration attempt {attempt + 1} refused by "
                    f"{robot_id}: {result.get('reason', 'unknown reason')}",
                    flush=True,
                )
                refused = True
                break
        if attempt + 1 < attempts and not stopped.is_set():
            await asyncio.sleep(5 if refused else 1)
    return False


async def drain_until(ws, stopped, duration):
    """Keep reading fleet broadcasts so a full receive queue cannot starve pongs."""

    async def consume():
        while True:
            await ws.recv()

    reader = asyncio.create_task(consume())
    shutdown = asyncio.create_task(stopped.wait())
    try:
        done, _ = await asyncio.wait(
            {reader, shutdown}, timeout=duration, return_when=asyncio.FIRST_COMPLETED
        )
        if reader in done:
            reader.result()
    finally:
        reader.cancel()
        shutdown.cancel()
        await asyncio.gather(reader, shutdown, return_exceptions=True)


async def send_stops(ws, pending):
    for robot_id in sorted(pending):
        await ws.send(json.dumps({"type": "stop_explore", "robot_id": robot_id}))
        pending.remove(robot_id)
    print("[sim] sent fleet exploration stops", flush=True)


async def run(ws_url: str, duration: float, robot_ids: set[str]) -> None:
    import websockets

    stopped = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, stopped.set)

    pending = set()
    mission = None
    finished = False
    stop_deadline = None
    fleet_url = ws_url.replace("ws://", "http://", 1).removesuffix("/ws") + "/api/fleet"
    while pending or (not finished and not stopped.is_set()):
        if pending:
            if stop_deadline is None:
                stop_deadline = loop.time() + 10
            if loop.time() >= stop_deadline:
                raise RuntimeError(
                    f"Could not deliver exploration stops: {sorted(pending)}"
                )
        try:
            # Do not subscribe to an unread telemetry stream while waiting
            # through the startup delay. Re-check authority before reconnecting.
            frame = await asyncio.to_thread(read_fleet, fleet_url)
            if pending:
                # Stale map authority must not prevent stopping the original
                # mission. Never start again on this recovery connection.
                owners = {
                    r.get("robot_id"): (r.get("live_mapping") or {}).get("mission_id")
                    for r in frame.get("robots", [])
                    if isinstance(r, dict)
                }
                if any(owners.get(r) != mission for r in pending):
                    await asyncio.sleep(1)
                    continue
            elif not fleet_ready(frame, robot_ids):
                await asyncio.sleep(1)
                continue
            current = next(
                r["live_mapping"]["mission_id"]
                for r in frame["robots"]
                if r.get("robot_id") in (pending or robot_ids)
            )
            if mission is not None and current != mission:
                print("[sim] mission changed, leaving the new fleet alone", flush=True)
                return
            mission = current
            async with websockets.connect(
                ws_url, open_timeout=5, ping_interval=20
            ) as ws:
                if pending:
                    await send_stops(ws, pending)
                    return
                try:
                    for robot_id in sorted(robot_ids):
                        if not await start_robot(ws, robot_id, stopped):
                            raise RuntimeError(
                                f"exploration was not accepted by {robot_id}"
                            )
                        pending.add(robot_id)
                    finished = True
                    print(
                        f"[sim] all robots accepted exploration for {duration:g}s",
                        flush=True,
                    )
                    await drain_until(ws, stopped, duration)
                finally:
                    if pending:
                        await send_stops(ws, pending)
                return
        except Exception as exc:
            if pending or (not finished and not stopped.is_set()):
                print(f"[sim] exploration control reconnecting: {exc}", flush=True)
                await asyncio.sleep(2)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", required=True)
    parser.add_argument("--duration", required=True, type=float)
    parser.add_argument("--robots", required=True, type=int)
    parser.add_argument("--prefix", default="robot_")
    args = parser.parse_args()
    if args.duration <= 0 or args.robots <= 0:
        parser.error("duration and robot count must be positive")
    try:
        asyncio.run(
            run(
                args.url,
                args.duration,
                {f"{args.prefix}{i}" for i in range(args.robots)},
            )
        )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
