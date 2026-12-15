"""Run the requested autonomous exploration interval on a simulated fleet."""

from __future__ import annotations

import argparse
import asyncio
import json
import signal
from typing import Any


def fleet_ready(frame: dict[str, Any], robot_ids: set[str]) -> bool:
    """Whether the latest GUI fleet snapshot has every capable robot online."""
    if frame.get("type") != "fleet_change":
        return False
    robots = frame.get("robots")
    if not isinstance(robots, list):
        return False
    by_id = {r.get("robot_id"): r for r in robots if isinstance(r, dict)}
    return all(
        (robot := by_id.get(robot_id))
        and robot.get("online") is True
        and "explore" in robot.get("capabilities", [])
        for robot_id in robot_ids
    )


async def run(ws_url: str, duration: float, robot_ids: set[str]) -> None:
    import websockets

    stopped = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, stopped.set)

    while not stopped.is_set():
        try:
            async with websockets.connect(ws_url, open_timeout=5, ping_interval=20) as ws:
                print(
                    f"[sim] waiting for exploration-capable fleet: {sorted(robot_ids)}",
                    flush=True,
                )
                while not stopped.is_set():
                    try:
                        frame = json.loads(await asyncio.wait_for(ws.recv(), timeout=5))
                    except asyncio.TimeoutError:
                        continue
                    if isinstance(frame, dict) and fleet_ready(frame, robot_ids):
                        await ws.send(json.dumps({"type": "start_explore", "robot_id": ""}))
                        print(f"[sim] started fleet exploration for {duration:g}s", flush=True)
                        try:
                            await asyncio.wait_for(stopped.wait(), timeout=duration)
                        except asyncio.TimeoutError:
                            pass
                        await ws.send(json.dumps({"type": "stop_explore", "robot_id": ""}))
                        print("[sim] stopped fleet exploration", flush=True)
                        return
        except Exception as exc:
            if not stopped.is_set():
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
