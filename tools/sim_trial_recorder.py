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
  robot's latest row, replaced atomically once per simulated second;
- with ``--replay``, ``replay/<robot>/``: one rosbag2 (MCAP) per robot of
  its ``replay_topics``, serialized as received, stamped with the latest
  ``/clock`` (simulated nanoseconds, 0 before the first), and
  ``replay/robots.json``: each robot's type, platform and topics, the
  scenario config and its C3 architecture (``tools/replay_bundle.py`` reads
  them). A topic is subscribed once it has a publisher, with that
  publisher's durability, so a transient-local topic (``tf_static``) brings
  its latched values.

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
import os
import sys
import time
from pathlib import Path

COLUMNS = ["sim_s", "robot", "x", "y", "z", "yaw", "wall_s", "roll", "pitch"]
DEFAULT_RATE_HZ = 10.0
# The simulation container's checkout (the recorder itself runs from /tmp).
SIM_APP = Path("/app")
REPLAY_STORAGE_ID = "mcap"
REPLAY_QUEUE_DEPTH = 100
# C4b/C5a: ground robots replay the sensor-frame scan with stamped TF; only
# aerial robots have the odom-frame scan and its origin. The ground local
# replay also feeds the guidance and no-go topics (the local planner's remap
# targets) and the executor's feedback, which drives splicing.
GROUND_REPLAY_TOPICS = (
    "scan/points",
    "mgg/local_planner/depth_image_used",
    "camera/camera_info",
    "tf",
    "tf_static",
    "odom",
    "mgg/global_guidance",
    "mgg/no_go_zones",
    "mgg/local_planner/local_path_feedback",
    "mgg/local_planner/local_path",
    "mgg/local_planner/local_path_invalidation",
    "mgg/local_planner/status",
    # Preserve the real controller workload, not only planner inputs or
    # smoothed commands. These are the production Nav2 source/remap topics.
    "controller_goal_evidence",
    "cmd_vel_nav",
    "nav_scan",
    "nav_proximity_scan",
    "mgg/local_planner/traversability",
    "local_costmap/costmap",
    "local_costmap/costmap_updates",
    "local_costmap/costmap_raw",
    "local_costmap/costmap_raw_updates",
    "local_costmap/published_footprint",
    "follow_path/_action/status",
    "follow_path/_action/feedback",
    "plan",
    "cmd_vel_adapter",
    "cmd_vel",
    "transformed_global_plan",
    "optimal_trajectory",
)
AERIAL_REPLAY_TOPICS = (
    # Keep raw landing/contact state alongside planning outcomes. A collision
    # boolean alone cannot identify the contacted surface.
    "flight/collision",
    "flight/armed",
    "mgg/flight_state",
    "ground_truth",
    # Separate the planned spline, EGO setpoint, and adapter-owned recovery
    # from the relay's actual target; these are passive diagnostic inputs.
    "ego/planning/bspline",
    "flight/position_cmd",
    "flight/adapter_setpoint",
    "flight/setpoint_source",
    "flight/setpoint_status",
    "flight/target_pose",
    "ego/command",
    "ego/planning/command_state",
    "ego/planning/attempt_outcome",
    "ego/grid_map/flight_band",
    "mgg/command_path_identified",
    "mgg/status",
    "mgg/viewpoint_selector/status",
    "scan/points_odom",
    "scan/origin_odom",
    "odom",
    "mgg/scouting_exclusions",
    "mgg/no_go_zones",
    "mgg/no_go_discs",
)

# Authority and outcomes explain decisions in both robot families. Preserve
# them alongside raw replay inputs; native runners consume only their inputs.
PLANNING_EVIDENCE_TOPICS = (
    "mgg/mapping_snapshot",
    "mgg/planning_status",
    "mgg/coverage_attempts",
    "mgg/coverage_failures",
    "mgg/coverage_peer_state",
    "mgg/coverage_drone_attempt",
    "mgg/home_connectivity",
)


def replay_topics(robot: str, aerial: bool) -> list[str]:
    """The absolute topics recorded for replaying ``robot``'s planners."""
    topics = AERIAL_REPLAY_TOPICS if aerial else GROUND_REPLAY_TOPICS
    return [f"/{robot}/{topic}" for topic in (*topics, *PLANNING_EVIDENCE_TOPICS)]


def replay_robots(robots: list[str], config_path: Path, *, app: Path = SIM_APP):
    """``robots.json``: each robot's type from the scenario config, by the
    spawner's own platform table, and the config's C3 architecture."""
    import yaml

    for path in (
        app / "adapters" / "protocol",
        app / "swarmdeck_ros" / "src" / "swarmdeck_sim" / "scenario",
        app,
    ):
        if str(path) not in sys.path:
            sys.path.insert(0, str(path))
    from adapters.exploration_architecture import exploration_architecture
    from spawn_fleet import is_aerial, robot_types

    config = yaml.safe_load(Path(config_path).read_text()) or {}
    fleet = config.get("fleet") or {}
    prefix = fleet.get("robot_prefix", "robot_")
    names = [f"{prefix}{index}" for index in range(len(robots))]
    if list(robots) != names:
        raise ValueError(f"robots {robots} are not the config's fleet {names}")
    result = {}
    for robot, platform in zip(robots, robot_types(fleet, len(robots), prefix)):
        aerial = is_aerial(platform)
        result[robot] = {
            "robot_type": "aerial" if aerial else "ground",
            "platform": platform,
            "topics": replay_topics(robot, aerial),
        }
    return {
        "version": 1,
        "config": str(config_path),
        "architecture": exploration_architecture(config),
        "robots": result,
    }


def publisher_qos(publishers) -> tuple[bool, bool]:
    """``(reliable, transient_local)`` matching every publisher: reliable or
    transient-local only when all of them are (rosbag2's own rule)."""
    reliable = all(p.qos_profile.reliability.name == "RELIABLE" for p in publishers)
    latched = all(
        p.qos_profile.durability.name == "TRANSIENT_LOCAL" for p in publishers
    )
    return reliable, latched


class ReplayRecorder:
    """Writes each robot's replay topics, serialized, to that robot's bag.

    ``node`` is the rclpy node (graph queries and raw subscriptions); the
    factories build the message class, QoS and rosbag2 topic metadata, and
    ``now_ns`` gives each message's bag timestamp.
    """

    def __init__(
        self, node, writers, topics, *, message_type, qos, topic_metadata, now_ns
    ):
        self.node, self.writers = node, writers
        self.message_type, self.qos = message_type, qos
        self.topic_metadata, self.now_ns = topic_metadata, now_ns
        self.wanted = {topic: robot for robot in topics for topic in topics[robot]}
        self.subscriptions = {}
        self.topic_ids = {robot: 0 for robot in writers}

    def discover(self) -> None:
        """Subscribe every wanted topic that now has a publisher."""
        types = dict(self.node.get_topic_names_and_types())
        for topic, robot in self.wanted.items():
            if topic in self.subscriptions or topic not in types:
                continue
            publishers = self.node.get_publishers_info_by_topic(topic)
            if not publishers:
                continue
            if len(types[topic]) != 1:
                raise ValueError(f"{topic} has several types: {types[topic]}")
            kind = types[topic][0]
            writer = self.writers[robot]
            writer.create_topic(self.topic_metadata(self.topic_ids[robot], topic, kind))
            self.topic_ids[robot] += 1

            def record(data, topic=topic, writer=writer):
                writer.write(topic, data, self.now_ns())

            self.subscriptions[topic] = self.node.create_subscription(
                self.message_type(kind),
                topic,
                record,
                self.qos(*publisher_qos(publishers)),
                raw=True,
            )

    def close(self) -> None:
        for writer in self.writers.values():
            writer.close()


def start_replay(node, args, state) -> ReplayRecorder:
    """Write ``replay/robots.json`` and open one MCAP bag per robot."""
    import rosbag2_py
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from rosidl_runtime_py.utilities import get_message

    directory = args.output / "replay"
    directory.mkdir(exist_ok=True)
    config = Path(os.environ.get("SWARMDECK_CONFIG", "/app/configs/4robot.yaml"))
    robots = replay_robots(args.robots, config)
    robots["swarmdeck"] = args.swarmdeck_revision
    temporary = directory / "robots.tmp"
    temporary.write_text(json.dumps(robots, indent=2))
    temporary.replace(directory / "robots.json")
    writers = {}
    for robot in args.robots:
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(
                uri=str(directory / robot), storage_id=REPLAY_STORAGE_ID
            ),
            rosbag2_py.ConverterOptions("cdr", "cdr"),
        )
        writers[robot] = writer

    def qos(reliable, transient_local):
        return QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=REPLAY_QUEUE_DEPTH,
            reliability=(
                ReliabilityPolicy.RELIABLE
                if reliable
                else ReliabilityPolicy.BEST_EFFORT
            ),
            durability=(
                DurabilityPolicy.TRANSIENT_LOCAL
                if transient_local
                else DurabilityPolicy.VOLATILE
            ),
        )

    return ReplayRecorder(
        node,
        writers,
        {robot: robots["robots"][robot]["topics"] for robot in args.robots},
        message_type=get_message,
        qos=qos,
        topic_metadata=lambda topic_id, name, kind: rosbag2_py.TopicMetadata(
            id=topic_id, name=name, type=kind, serialization_format="cdr"
        ),
        now_ns=lambda: state["clock_ns"] or 0,
    )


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
    parser.add_argument(
        "--replay",
        action="store_true",
        help="also record every robot's replay topics to replay/<robot>/",
    )
    parser.add_argument(
        "--swarmdeck-revision", help="the trial's checkout, for robots.json"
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
    state = {"clock_second": None, "done": False, "clock_ns": None}

    def ground_truth(message, robot):
        if not sampler.keep(robot, stamp_ns(message)):
            return
        row = trajectory_row(message, robot, time.time())
        writer.writerow(row)
        latest[robot] = row

    def clock(message):
        state["clock_ns"] = message.clock.sec * 1_000_000_000 + message.clock.nanosec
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
    replay = start_replay(node, args, state) if args.replay else None
    stop, checked, discovered = args.output / "stop", 0.0, 0.0
    try:
        while not state["done"]:
            if replay is not None and time.monotonic() - discovered >= 1.0:
                discovered = time.monotonic()
                replay.discover()
            rclpy.spin_once(node, timeout_sec=0.5)
            if time.monotonic() - checked >= 1.0:
                checked = time.monotonic()
                if stop.exists():
                    state["done"] = True
    except KeyboardInterrupt:
        pass
    finally:
        if replay is not None:
            replay.close()
        stream.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
