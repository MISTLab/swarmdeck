#!/usr/bin/env python3
"""Ground truth and the simulation clock for ``tools/sim_trial.py``.

Runs inside the simulation container (``docker exec -d``), which has ROS and
the simulator's topics. It writes, under ``OUTPUT``:

- ``trajectory.csv``: ``sim_s,robot,x,y,z,yaw,wall_s,roll,pitch``, the
  first ``/<robot>/ground_truth`` message of each ``1/--rate-hz`` simulated
  seconds per robot: 10 Hz by default, the ARGoS bridge's exchange rate
  (``EXCHANGE_HZ``), so every message, and every message of a slower
  simulator. Positions are rounded to 0.1 mm and angles (radians) to
  1e-5, about 45 KB per robot-minute at 10 Hz. diag-run13: at 1 Hz, braking
  and closest approaches carried 0.1 to 0.3 m of interpolation error;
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

COLUMNS = ["sim_s", "robot", "x", "y", "z", "yaw", "wall_s", "roll", "pitch"]
DEFAULT_RATE_HZ = 10.0


class GroundTruthSampler:
    """Keeps the first ground-truth message of each sampling period, per robot.

    Periods are counted in integer nanoseconds of the message stamp, so a
    stamp on a period boundary is never lost to floating-point rounding.
    """

    def __init__(self, rate_hz: float = DEFAULT_RATE_HZ):
        if not (math.isfinite(rate_hz) and rate_hz > 0.0):
            raise ValueError(f"sampling rate must be positive, not {rate_hz!r}")
        self.period_ns = max(1, round(1e9 / rate_hz))
        self.last_period: dict[str, int] = {}

    def keep(self, robot: str, stamp_ns: int) -> bool:
        period = stamp_ns // self.period_ns
        if period <= self.last_period.get(robot, -1):
            return False
        self.last_period[robot] = period
        return True


def stamp_ns(message) -> int:
    return int(message.header.stamp.sec) * 1_000_000_000 + int(
        message.header.stamp.nanosec
    )


def trajectory_row(message, robot: str, wall_s: float) -> list:
    """One ``COLUMNS`` row of a ``nav_msgs/Odometry`` ground-truth message."""
    pose = message.pose.pose
    q = pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x**2 + q.y**2))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return [
        round(stamp_ns(message) * 1e-9, 3),
        robot,
        round(pose.position.x, 4),
        round(pose.position.y, 4),
        round(pose.position.z, 4),
        round(yaw, 5),
        round(wall_s, 3),
        round(roll, 5),
        round(pitch, 5),
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--robots", nargs="+", required=True)
    parser.add_argument("--until-sim-s", type=float, default=math.inf)
    parser.add_argument(
        "--rate-hz",
        type=float,
        default=DEFAULT_RATE_HZ,
        help="ground-truth samples per simulated second and robot, at most",
    )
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
        writer.writerow(COLUMNS)
    sampler, latest = GroundTruthSampler(args.rate_hz), {}
    state = {"clock_second": None, "done": False}

    def ground_truth(message, robot):
        if not sampler.keep(robot, stamp_ns(message)):
            return
        row = trajectory_row(message, robot, time.time())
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
                if stop.exists():
                    state["done"] = True
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
