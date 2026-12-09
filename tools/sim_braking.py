#!/usr/bin/env python3
"""Simulator actuator-braking measurements; never produces qualification.json.

Run only in a pre-launched, reviewed, network-none braking sandbox. This uses
an exclusive simulator cmd_vel publisher, not MPPI or the production fence.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time

LIMITS = {"bunker": (0.6, 0.15), "scout_mini": (0.6, 0.15), "spot": (0.6, 0.15)}


def validate_target(info, project, image, robot, platform):
    if not re.fullmatch(r"p1-brake-[a-z0-9-]+", project):
        raise ValueError("dedicated p1-brake-* project required")
    if not re.fullmatch(r"robot_[0-9]+", robot) or platform not in LIMITS:
        raise ValueError("simulated robot/platform required")
    labels = info.get("Config", {}).get("Labels", {}) or {}
    host = info.get("HostConfig", {})
    expected = {
        "com.docker.compose.project": project,
        "com.docker.compose.service": "sim",
        "swarmdeck.braking.sandbox": "actuator-only",
        "swarmdeck.braking.robot": robot,
        "swarmdeck.braking.platform": platform,
    }
    if any(labels.get(k) != v for k, v in expected.items()):
        raise ValueError("sandbox/project/robot/platform labels do not match")
    if not re.fullmatch(r"sha256:[0-9a-f]{64}", image) or info.get("Image") != image:
        raise ValueError("exact reviewed image ID required")
    if not info.get("State", {}).get("Running"):
        raise ValueError("sandbox is not running")
    if (
        host.get("NetworkMode") != "none"
        or host.get("Privileged")
        or host.get("Devices")
        or host.get("DeviceRequests")
        or host.get("PidMode") == "host"
    ):
        raise ValueError("network-none, unprivileged, device-free sandbox required")
    for mount in info.get("Mounts", []):
        source = mount.get("Source", "")
        if source == "/" or source.startswith(("/dev", "/run", "/var/run")):
            raise ValueError("host devices/sockets/root mounts forbidden")
    env = dict(
        v.split("=", 1) for v in info.get("Config", {}).get("Env", []) if "=" in v
    )
    if env.get("ROS_LOCALHOST_ONLY") != "1" or env.get("ROS_DISTRO") != "jazzy":
        raise ValueError("reviewed Jazzy localhost-only ROS sandbox required")


def analyze(records, platform, direction, max_gap_s=0.15, rest_s=0.5):
    """Sampled travel and speed-response measurements, not safety bounds."""
    limit = LIMITS[platform][direction == "reverse"]
    sign = -1 if direction == "reverse" else 1
    failures = []
    samples = [r for r in records if r.get("kind") == "truth"]
    stops = [r for r in records if r.get("kind") == "stop"]
    commands = [r for r in records if r.get("kind") == "command"]
    if len(stops) != 1 or len(samples) < 3:
        return {
            "measurement_valid": False,
            "failures": ["one stop and at least three truth samples required"],
        }
    for r in samples:
        if any(
            type(r.get(k)) not in (int, float) or not math.isfinite(r[k])
            for k in ("t", "x", "y", "speed", "forward_speed")
        ):
            return {"measurement_valid": False, "failures": ["invalid truth sample"]}
    stamps = [r["t"] for r in samples]
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    if any(g <= 0 or g > max_gap_s + 1e-9 for g in gaps):
        failures.append("truth timestamp reversal/duplicate/gap")
    stop = stops[0].get("t")
    if type(stop) not in (int, float) or not math.isfinite(stop):
        return {"measurement_valid": False, "failures": ["invalid stop timestamp"]}
    before = [r for r in samples if r["t"] <= stop]
    after = [r for r in samples if r["t"] > stop]
    if not before or not after or stop - before[-1]["t"] > max_gap_s:
        return {
            "measurement_valid": False,
            "failures": failures + ["stop is not bracketed by fresh truth"],
        }
    if not any(abs(r.get("vx", 0) - sign * limit) < 1e-9 for r in commands):
        failures.append("required signed speed was not commanded")
    cruise = [r for r in before if stop - 0.5 <= r["t"] <= stop]
    if (
        len(cruise) < 2
        or cruise[-1]["t"] - cruise[0]["t"] < 0.4 - 1e-9
        or min(sign * r["forward_speed"] for r in cruise) < limit
    ):
        failures.append("required signed speed was not reached and held before stop")
    if any(r.get("kind") == "abort" for r in records):
        failures.append("collector aborted")
    zero = [r for r in commands if r.get("t", -math.inf) >= stop and r.get("vx") == 0]
    if not zero or zero[0]["t"] - stop > max_gap_s:
        failures.append("stop command missing or delayed")
    if any(
        abs(r.get("vx", 0)) > 1e-9 for r in commands if r.get("t", -math.inf) >= stop
    ):
        failures.append("nonzero command after stop")
    received_zero = [
        r
        for r in records
        if r.get("kind") == "topic_command_observation"
        and isinstance(r.get("t"), (int, float))
        and r["t"] >= stop
        and r.get("vx") == 0
    ]
    if not received_zero or received_zero[0]["t"] - stop > max_gap_s:
        failures.append("zero command topic observation missing or delayed")
    rest_start = None
    stopped = None
    confirmed = None
    for r in after:
        if r["speed"] <= 0.005:
            rest_start = r if rest_start is None else rest_start
            if r["t"] - rest_start["t"] >= rest_s - 1e-9:
                stopped = rest_start
                confirmed = r
                break
        else:
            rest_start = None
    if stopped is None:
        return {
            "measurement_valid": False,
            "failures": failures + ["sustained stop not observed"],
        }
    segment = [before[-1]] + [r for r in after if r["t"] <= confirmed["t"]]
    distance = sum(
        math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        for a, b in zip(segment, segment[1:])
    )
    v0 = before[-1]["speed"]
    first_drop = next((r for r in after if r["speed"] < v0 - 0.005), None)
    rates = [
        (a["speed"] - b["speed"]) / (b["t"] - a["t"])
        for a, b in zip(segment, segment[1:])
        if b["t"] > a["t"] and a["speed"] > 0.005 and a["speed"] > b["speed"]
    ]
    return {
        "measurement_valid": not failures,
        "failures": failures,
        "scope": "simulator_direct_cmd_vel_actuator_only",
        "qualified": False,
        "platform": platform,
        "direction": direction,
        "requested_speed_mps": limit,
        "tested_speed_mps": v0,
        "stop_command_sim_s": stop,
        "rest_sim_s": stopped["t"],
        "rest_confirmed_sim_s": confirmed["t"],
        "sampled_stop_distance_m": distance,
        "sampled_distance_start_sim_s": segment[0]["t"],
        "sampled_distance_end_sim_s": segment[-1]["t"],
        "stop_bracketing_samples_sim_s": [before[-1]["t"], after[0]["t"]],
        "distance_semantics": "Sum of XY sample chords including the preceding sample; not an upper bound on continuous travel.",
        "command_observation_scope": "Collector subscriber on cmd_vel; not actuator acceptance or acknowledgement.",
        "stop_position_uncertainty_s": stop - before[-1]["t"],
        "first_observed_speed_drop_delay_s": (
            first_drop["t"] - stop if first_drop else None
        ),
        "observed_min_positive_deceleration_mps2": min(rates) if rates else None,
        "max_truth_gap_s": max(gaps),
        "samples": len(samples),
        "limitation": "Sampled actuator measurement; not fitted guaranteed braking bounds, fence validation or MPPI CPU qualification.",
    }


class CommandCadence:
    """Bound test publisher refresh; changes (especially zero) are immediate."""

    def __init__(self):
        self.last_value = None
        self.last_wall = float("-inf")

    def due(self, value, now):
        if value == self.last_value and now - self.last_wall < 0.05:
            return False
        self.last_value, self.last_wall = value, now
        return True


def truth_sample(msg, robot):
    if msg.header.frame_id != "world" or msg.child_frame_id != f"{robot}/base_link":
        raise ValueError("ground-truth world/body frame contract mismatch")
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    v = msg.twist.twist.linear
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    row = dict(
        t=msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec,
        x=p.x,
        y=p.y,
        z=p.z,
        vx=v.x,
        vy=v.y,
        vz=v.z,
        speed=math.hypot(v.x, v.y),
        forward_speed=v.x,
        velocity_frame="body",
        yaw=yaw,
    )
    return row


def collect(config):
    # Executed only inside the verified network-none simulator container.
    import rclpy
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock

    rclpy.init()
    node = rclpy.create_node("p1_braking_measurement")
    node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    topic = f"/{config['robot']}/cmd_vel"
    pub = node.create_publisher(Twist, topic, 10)
    state = {"clock": None, "truth": None, "clock_wall": 0, "truth_wall": 0}

    def emit(kind, **values):
        print(
            json.dumps({"kind": kind, "wall_monotonic_s": time.monotonic(), **values}),
            flush=True,
        )

    def clock(msg):
        state.update(
            clock=msg.clock.sec + 1e-9 * msg.clock.nanosec, clock_wall=time.monotonic()
        )

    def truth(msg):
        row = truth_sample(msg, config["robot"])
        state.update(truth=row, truth_wall=time.monotonic())
        emit("truth", **row)

    node.create_subscription(Clock, "/clock", clock, 10)
    node.create_subscription(Odometry, f"/{config['robot']}/ground_truth", truth, 100)
    node.create_subscription(
        Twist,
        topic,
        lambda m: emit(
            "topic_command_observation", t=state["clock"], vx=m.linear.x, wz=m.angular.z
        ),
        100,
    )
    speed = LIMITS[config["platform"]][config["direction"] == "reverse"] * (
        -1 if config["direction"] == "reverse" else 1
    )
    started = time.monotonic()
    begin = None
    stop = None
    origin = None
    ready_since = None

    cadence = CommandCadence()

    def send(v):
        if not cadence.due(v, time.monotonic()):
            return
        m = Twist()
        m.linear.x = v
        pub.publish(m)
        emit("command", t=state["clock"], vx=v)

    try:
        while time.monotonic() - started < 35:
            rclpy.spin_once(node, timeout_sec=0.02)
            if (
                state["clock"] is None
                or state["truth"] is None
                or pub.get_subscription_count() < 2
            ):
                if time.monotonic() - started > 15:
                    raise RuntimeError("clock/truth unavailable")
                continue
            if (
                time.monotonic() - state["truth_wall"] > 0.5
                or time.monotonic() - state["clock_wall"] > 0.5
            ):
                raise RuntimeError("clock/truth stalled")
            if node.count_publishers(topic) != 1:
                raise RuntimeError("cmd_vel publisher is not exclusive")
            now = state["clock"]
            if begin is None:
                if state["truth"]["speed"] > 0.005 or abs(state["truth"]["vz"]) > 0.01:
                    ready_since = None
                    send(0.0)
                    continue
                ready_since = now if ready_since is None else ready_since
                if now - ready_since < 0.5:
                    send(0.0)
                    continue
                begin = now
                origin = state["truth"]
                emit("start", t=now, config=config)
            if (
                math.hypot(
                    state["truth"]["x"] - origin["x"], state["truth"]["y"] - origin["y"]
                )
                > 3
            ):
                raise RuntimeError("three-metre travel bound")
            if now - begin >= 4 and stop is None:
                stop = now
                emit("stop", t=now)
            send(speed if stop is None else 0.0)
            if stop is not None and now - stop >= 3:
                return
        raise RuntimeError("wall-time deadline")
    except Exception as exc:
        emit("abort", t=state["clock"], reason=str(exc))
        raise
    finally:
        end = time.monotonic() + 1
        while time.monotonic() < end:
            send(0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_node()
        rclpy.shutdown()


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--collect":
        collect(json.loads(sys.argv[2]))
        return 0
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--argos-container", required=True)
    parser.add_argument("--argos-image-id", required=True)
    parser.add_argument("--container", required=True)
    parser.add_argument("--project", required=True)
    parser.add_argument("--image-id", required=True)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--platform", choices=LIMITS, required=True)
    parser.add_argument("--direction", choices=("forward", "reverse"), required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    info = json.loads(
        subprocess.check_output(["docker", "inspect", args.container], text=True)
    )[0]
    validate_target(info, args.project, args.image_id, args.robot, args.platform)
    processes = subprocess.check_output(
        ["docker", "top", args.container, "-eo", "pid,args"], text=True
    )
    if "swarmdeck_argos_bridge.py" not in processes:
        raise ValueError("simulator bridge must run in reviewed sandbox")
    argos = json.loads(
        subprocess.check_output(["docker", "inspect", args.argos_container], text=True)
    )[0]
    # Apply the same physical isolation checks; ARGoS itself does not use ROS.
    argos_check = json.loads(json.dumps(argos))
    argos_check.setdefault("Config", {})["Env"] = [
        "ROS_LOCALHOST_ONLY=1",
        "ROS_DISTRO=jazzy",
    ]
    argos_check["Config"].setdefault("Labels", {})["com.docker.compose.service"] = "sim"
    if (
        argos.get("Config", {}).get("Labels", {}).get("com.docker.compose.service")
        != "argos"
    ):
        raise ValueError("reviewed ARGoS service required")
    validate_target(
        argos_check, args.project, args.argos_image_id, args.robot, args.platform
    )
    argos_processes = subprocess.check_output(
        ["docker", "top", args.argos_container, "-eo", "pid,args"], text=True
    )
    if "argos3" not in argos_processes:
        raise ValueError("ARGoS is not running")
    mounts = lambda item: {
        m.get("Source")
        for m in item.get("Mounts", [])
        if m.get("Destination") == "/brake"
    }
    if len(mounts(info)) != 1 or mounts(info) != mounts(argos):
        raise ValueError("simulator socket workspace must match")
    args.output.mkdir(parents=True, exist_ok=False)
    source = Path(__file__).read_bytes()
    (args.output / "harness.py").write_bytes(source)
    (args.output / "target.json").write_text(
        json.dumps(
            {
                "inspect": info,
                "argos_inspect": argos,
                "processes": processes,
                "argos_processes": argos_processes,
                "harness_sha256": hashlib.sha256(source).hexdigest(),
                "scope": "actuator-only",
            },
            indent=2,
        )
    )
    config = {
        "robot": args.robot,
        "platform": args.platform,
        "direction": args.direction,
    }
    command = [
        "docker",
        "exec",
        "-i",
        args.container,
        "bash",
        "-lc",
        'source /opt/ros/jazzy/setup.bash && exec python3 - --collect "$1"',
        "braking",
        json.dumps(config),
    ]
    with (
        (args.output / "raw.jsonl").open("wb") as out,
        (args.output / "stderr.log").open("wb") as err,
    ):
        result = subprocess.run(
            command, input=source, stdout=out, stderr=err, timeout=60
        )
    records = [
        json.loads(line)
        for line in (args.output / "raw.jsonl").read_text().splitlines()
    ]
    report = analyze(records, args.platform, args.direction)
    if result.returncode:
        report["measurement_valid"] = False
        report["failures"].append("collector process failed")
    report["raw_sha256"] = hashlib.sha256(
        (args.output / "raw.jsonl").read_bytes()
    ).hexdigest()
    (args.output / "measurement.json").write_text(json.dumps(report, indent=2))
    return 0 if report["measurement_valid"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
