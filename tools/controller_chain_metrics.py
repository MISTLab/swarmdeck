#!/usr/bin/env python3
"""Passive MPPI/fence recorder; observed transport rates are not compute deadlines."""

from __future__ import annotations
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import time


def proc_sample(text, ticks_per_second):
    """Linux proc stat: comm may contain spaces and parentheses."""
    fields = text[text.rfind(")") + 2 :].split()
    if len(fields) < 20 or ticks_per_second <= 0:
        raise ValueError("invalid process stat")
    return {
        "cpu_s": (int(fields[11]) + int(fields[12])) / ticks_per_second,
        "start_ticks": int(fields[19]),
    }


def summarize(rows):
    failures = []
    samples = [r for r in rows if r.get("kind") == "cpu"]
    intervals = []
    for a, b in zip(samples, samples[1:]):
        dt = b["wall_s"] - a["wall_s"]
        dc = b["cpu_s"] - a["cpu_s"]
        if (
            a["start_ticks"] != b["start_ticks"]
            or dt <= 0
            or dc < 0
            or not math.isfinite(dt + dc)
        ):
            failures.append("CPU clock/counter reset or process restart")
        else:
            intervals.append((dt, 100 * dc / dt))
    if not intervals:
        failures.append("missing controller interval CPU evidence")
    cpu = None
    if intervals:
        ordered = sorted(v for _, v in intervals)
        cpu = {
            "mean_percent_one_core": sum(dt * v for dt, v in intervals)
            / sum(dt for dt, _ in intervals),
            "p95_percent_one_core": ordered[math.ceil(0.95 * len(ordered)) - 1],
            "window_wall_s": sum(dt for dt, _ in intervals),
            "intervals": len(intervals),
        }
    topics = {}
    for topic in sorted({r.get("topic") for r in rows if r.get("kind") == "message"}):
        stamps = [r["wall_s"] for r in rows if r.get("topic") == topic]
        gaps = [b - a for a, b in zip(stamps, stamps[1:])]
        if any(not math.isfinite(g) or g <= 0 for g in gaps):
            failures.append(f"{topic}: nonmonotonic receipt timestamps")
        topics[topic] = {
            "messages": len(stamps),
            "observed_wall_rate_hz": (
                (len(stamps) - 1) / (stamps[-1] - stamps[0])
                if len(stamps) > 1 and stamps[-1] > stamps[0]
                else None
            ),
            "maximum_receipt_gap_s": max(gaps) if gaps else None,
        }
    clocks = [
        r for r in rows if r.get("kind") == "message" and r.get("topic") == "/clock"
    ]
    if len(clocks) < 2:
        failures.append("missing simulation clock evidence")
    elif any(b["sim_s"] < a["sim_s"] for a, b in zip(clocks, clocks[1:])):
        failures.append("simulation clock reversed")
    warnings = [
        r
        for r in rows
        if r.get("topic") == "/rosout"
        and any(
            s in str(r.get("message", {}).get("msg", "")).lower()
            for s in (
                "missed its desired rate",
                "failed to make progress",
                "controller patience exceeded",
                "no valid trajectories",
            )
        )
    ]
    return {
        "qualified": False,
        "recording_valid": not failures,
        "failures": failures,
        "controller_process_cpu": cpu,
        "topic_receipt_metrics": topics,
        "controller_warning_records": warnings,
        "limitation": "Receipt cadence is transport evidence, not compute duration or proof of zero deadline misses. CPU includes all work in the dedicated controller_server process, including its costmap. No braking bound or qualification sidecar is generated.",
    }


def collect(pid, robot, duration):
    # Passive only: this tool creates no command publisher or action client.
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from rcl_interfaces.msg import Log
    from action_msgs.msg import GoalStatusArray
    from mgg_msgs.msg import LocalPath, LocalPathInvalidation, LocalPathFeedback

    cmdline = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode()
    if Path(cmdline.split()[0]).name != "controller_server":
        raise ValueError(
            "dedicated controller_server PID required, not composed process"
        )
    rclpy.init()
    node = rclpy.create_node("p1_controller_chain_recorder")
    state = {"sim_s": None}
    hz = os.sysconf("SC_CLK_TCK")

    def emit(kind, **values):
        print(
            json.dumps({"kind": kind, "wall_s": time.monotonic(), **values}), flush=True
        )

    emit(
        "recorder_start",
        pid=pid,
        cmdline=cmdline,
        machine=os.uname().machine,
        ticks_per_second=hz,
    )
    topics = [
        ("/clock", Clock),
        ("/rosout", Log),
        (f"/{robot}/cmd_vel_nav", Twist),
        (f"/{robot}/cmd_vel_adapter", Twist),
        (f"/{robot}/cmd_vel", Twist),
        (f"/{robot}/ground_truth", Odometry),
        (f"/{robot}/odom", Odometry),
        (f"/{robot}/follow_path/_action/status", GoalStatusArray),
        (f"/{robot}/mgg/local_planner/local_path", LocalPath),
        (f"/{robot}/mgg/local_planner/local_path_invalidation", LocalPathInvalidation),
        (f"/{robot}/mgg/local_planner/local_path_feedback", LocalPathFeedback),
    ]
    subscriptions = []
    for topic, cls in topics:

        def callback(msg, info, topic=topic):
            if topic == "/clock":
                state["sim_s"] = msg.clock.sec + msg.clock.nanosec * 1e-9
            emit(
                "message",
                topic=topic,
                sim_s=state["sim_s"],
                source_timestamp=info.get("source_timestamp"),
                publication_sequence_number=info.get("publication_sequence_number"),
                message=message_to_ordereddict(msg),
            )

        subscriptions.append(
            node.create_subscription(cls, topic, callback, qos_profile_sensor_data)
        )
    start = time.monotonic()
    next_cpu = start
    try:
        while time.monotonic() - start < duration:
            rclpy.spin_once(node, timeout_sec=0.01)
            if time.monotonic() >= next_cpu:
                emit("cpu", **proc_sample(Path(f"/proc/{pid}/stat").read_text(), hz))
                next_cpu = time.monotonic() + 0.1
    finally:
        emit("recorder_end")
        node.destroy_node()
        rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="mode", required=True)
    c = sub.add_parser("collect")
    c.add_argument("--pid", type=int, required=True)
    c.add_argument("--robot", default="robot_0")
    c.add_argument("--duration", type=float, default=30)
    a = sub.add_parser("analyze")
    a.add_argument("raw", type=Path)
    args = p.parse_args()
    if args.mode == "collect":
        if args.pid <= 0 or not 1 <= args.duration <= 300:
            raise ValueError("bounded duration/PID required")
        collect(args.pid, args.robot, args.duration)
    else:
        print(
            json.dumps(
                summarize([json.loads(s) for s in args.raw.read_text().splitlines()]),
                indent=2,
            )
        )


if __name__ == "__main__":
    main()
