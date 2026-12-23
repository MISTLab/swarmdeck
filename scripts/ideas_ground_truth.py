#!/usr/bin/env python3
"""Stream ARGoS world positions to the experimenter on stdout only.

Run from the Linux checkout, with SIM_CONTAINER naming the isolated sim service
of a generated IDEaS scenario (the stock 4robot scenario is rejected):

    docker exec -i "$SIM_CONTAINER" bash -c 'source /opt/ros/jazzy/setup.bash && exec python3 -u -' < scripts/ideas_ground_truth.py

Each NDJSON line is one complete fleet at one simulation timestamp in metres.
The receiver must match the active mission UUID and the SHA-256 of session.yaml.
Incomplete steps can be skipped. Stream silence cannot certify a final position.
Stop the reader and rebind it after a simulator reset. No dashboard events,
participant identifiers, package labels or scoring rules enter this process.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from functools import partial
from pathlib import Path
from uuid import UUID

import yaml

NANOSECONDS = 1_000_000_000
MAX_PENDING = 32


def robot_ids(config):
    """Accept only the generated procedural IDEaS fleet and its named topics."""
    if not isinstance(config, dict):
        raise ValueError("Expected an IDEaS session")
    fleet = config.get("fleet")
    room = config.get("map")
    if not isinstance(fleet, dict) or not isinstance(room, dict):
        raise ValueError("Missing fleet or map")
    scene = room.get("ideas")
    if not isinstance(scene, dict):
        raise ValueError("Missing IDEaS layout")
    layout = scene.get("layout")
    count = fleet.get("robot_count")
    if (
        type(layout) is not int
        or layout not in range(1, 7)
        or type(count) is not int
        or count not in range(1, 7)
        or config.get("name") != f"ideas-{layout}-{count}"
        or scene.get("version") != 5
        or not isinstance(scene.get("objects"), list)
        or config.get("world", "procedural") != "procedural"
        or config.get("environment", "procedural") != "procedural"
        or fleet.get("robot_prefix") != "robot_"
        or fleet.get("robot_type") != "bunker"
        or fleet.get("robot_types")
    ):
        raise ValueError("Expected an IDEaS simulation configuration")
    ids = tuple(f"robot_{i}" for i in range(count))
    starts = room.get("start_poses")
    if not isinstance(starts, dict) or set(starts) != set(ids):
        raise ValueError("Configured start poses disagree with the fleet")
    return ids


class FleetSteps:
    """Join by exact ROS nanoseconds before converting time to seconds."""

    def __init__(self, env):
        self.mission = env.get("SWARMDECK_MISSION_ID", "")
        if not self.mission or str(UUID(self.mission)) != self.mission:
            raise ValueError("Missing or invalid simulator mission UUID")
        raw = Path(env["SWARMDECK_CONFIG"]).read_bytes()
        self.digest = hashlib.sha256(raw).hexdigest()
        self.robots = robot_ids(yaml.safe_load(raw))
        override = env.get("SWARMDECK_ROBOT_COUNT")
        if override and override != str(len(self.robots)):
            raise ValueError("The runtime fleet differs from the IDEaS session")
        self.pending = {}
        self.last = -1

    def observe(self, robot, msg):
        stamp = msg.header.stamp
        point = msg.pose.pose.position
        if (
            robot not in self.robots
            or msg.header.frame_id != "world"
            or msg.child_frame_id != f"{robot}/base_link"
            or stamp.sec < 0
            or not 0 <= stamp.nanosec < NANOSECONDS
            or not math.isfinite(point.x)
            or not math.isfinite(point.y)
        ):
            raise ValueError("Invalid ARGoS world pose")
        tick = stamp.sec * NANOSECONDS + stamp.nanosec
        if tick <= self.last:
            return
        step = self.pending.setdefault(tick, {})
        xy = [point.x, point.y]
        if robot in step and step[robot] != xy:
            raise ValueError("Conflicting poses for one simulator tick")
        step[robot] = xy
        if len(step) != len(self.robots):
            if len(self.pending) > MAX_PENDING:
                del self.pending[min(self.pending)]
            return
        self.last = tick
        self.pending = {t: p for t, p in self.pending.items() if t > tick}
        print(
            json.dumps(
                dict(
                    mission_id=self.mission,
                    config_sha256=self.digest,
                    sim_s=tick / NANOSECONDS,
                    poses={name: step[name] for name in self.robots},
                ),
                allow_nan=False,
                separators=(",", ":"),
            ),
            flush=True,
        )


def guard_reader(shutdown):
    """Retire a managed reader when its experimenter connection disappears."""
    import select
    import sys

    while select.select([sys.stdin], [], [], 15)[0] and os.read(0, 1) == b".":
        pass
    shutdown()


def main():
    try:
        steps = FleetSteps(os.environ)
        # sim-up mounts this ARGoS runtime into the simulation service.
        if not (Path(os.environ["RUNTIME_DIR"]) / "session.argos").is_file():
            raise ValueError("Missing ARGoS runtime")
    except (KeyError, OSError, ValueError, yaml.YAMLError):
        # A YAML parser exception can include the source text.
        raise SystemExit("A running IDEaS ARGoS simulation is required") from None

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init(args=[])
    if os.environ.get("IDEAS_READER_HEARTBEAT") == "1":
        import threading

        threading.Thread(
            target=guard_reader, args=(rclpy.try_shutdown,), daemon=True
        ).start()
    node = rclpy.create_node(
        "ideas_ground_truth",
        enable_rosout=False,
        use_global_arguments=False,
        start_parameter_services=False,
    )
    try:
        for robot in steps.robots:
            node.create_subscription(
                Odometry,
                f"/{robot}/ground_truth",
                partial(steps.observe, robot),
                qos_profile_sensor_data,
            )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, BrokenPipeError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
