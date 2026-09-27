#!/usr/bin/env python3
"""Ground truth and the simulation clock for ``tools/sim_trial.py``.

Runs inside the simulation container (``docker exec -d``), which has ROS and
the simulator's topics. It writes, under ``OUTPUT``:

- ``trajectory.csv``: ``sim_s,robot,x,y,z,yaw,wall_s``, the first
  ``/<robot>/ground_truth`` message of each simulated second per robot;
- ``clock.json``: the latest ``/clock`` second with its wall time and each
  robot's latest row, replaced atomically once per simulated second.

It exits within a second once ``OUTPUT/stop`` exists, or once ``/clock``
passes ``--until-sim-s`` (when given).
Ground truth stays out of the adapters' wire contract; this is only a
measurement tap, like ``scripts/record_ground_truth.py``.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--robots", nargs="+", required=True)
    parser.add_argument("--until-sim-s", type=float, default=math.inf)
    args = parser.parse_args()

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("sim_trial_recorder")
    stream = (args.output / "trajectory.csv").open("a", buffering=1, newline="")
    writer = csv.writer(stream)
    if stream.tell() == 0:
        writer.writerow(["sim_s", "robot", "x", "y", "z", "yaw", "wall_s"])
    last_second, latest = {}, {}
    state = {"clock_second": None, "done": False}

    def ground_truth(message, robot):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if int(stamp) <= last_second.get(robot, -1):
            return
        last_second[robot] = int(stamp)
        pose = message.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))
        row = [
            round(stamp, 3),
            robot,
            pose.position.x,
            pose.position.y,
            pose.position.z,
            yaw,
            round(time.time(), 3),
        ]
        writer.writerow(row)
        latest[robot] = row

    def clock(message):
        now = message.clock.sec + message.clock.nanosec * 1e-9
        if int(now) == state["clock_second"]:
            return
        state["clock_second"] = int(now)
        temporary = args.output / "clock.tmp"
        temporary.write_text(
            json.dumps({"sim_s": now, "wall_s": time.time(), "robots": latest})
        )
        temporary.replace(args.output / "clock.json")
        if now >= args.until_sim_s:
            state["done"] = True

    subscriptions = [
        node.create_subscription(
            Odometry,
            f"/{robot}/ground_truth",
            lambda message, robot=robot: ground_truth(message, robot),
            qos_profile_sensor_data,
        )
        for robot in args.robots
    ]
    subscriptions.append(
        node.create_subscription(Clock, "/clock", clock, qos_profile_sensor_data)
    )
    stop, checked = args.output / "stop", 0.0
    try:
        while not state["done"]:
            rclpy.spin_once(node, timeout_sec=0.5)
            if time.monotonic() - checked >= 1.0:
                checked = time.monotonic()
                state["done"] = stop.exists()
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
