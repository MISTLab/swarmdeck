#!/usr/bin/env python3
"""Prepare/run a network-isolated real MGG→MPPI→production-fence simulator test."""

from __future__ import annotations
import argparse
import copy
import hashlib
import json
import os
import re
from pathlib import Path
import subprocess
import sys
import time
import uuid

SERVICES = ("sim", "server", "mediamtx", "argos", "mgg", "peer0", "mapping")


def isolate(model, output, platform, trace_image):
    if not re.fullmatch(r"sha256:[0-9a-f]{64}", trace_image):
        raise ValueError("immutable trace image required")
    out = {
        "name": output.name,
        "services": {},
        "volumes": {
            k: {"name": f"{output.name}_{k}"} for k in model.get("volumes", {})
        },
    }
    for name in SERVICES:
        s = copy.deepcopy(model["services"][name])
        if not str(s.get("image", "")).startswith("sha256:"):
            raise ValueError(f"{name}: immutable image required")
        for key in (
            "build",
            "ports",
            "networks",
            "profiles",
            "depends_on",
            "devices",
            "deploy",
            "extra_hosts",
        ):
            s.pop(key, None)
        s.update(
            network_mode="none" if name in ("sim", "argos") else "service:sim",
            restart="no",
            privileged=False,
        )
        s["labels"] = {
            "swarmdeck.braking.sandbox": "controller-chain",
            "swarmdeck.braking.robot": "robot_0",
            "swarmdeck.braking.platform": platform,
        }
        env = s.setdefault("environment", {})
        env.update(
            SWARMDECK_CONFIG="/brake/config.json",
            SWARMDECK_ROBOT_COUNT="1",
            SWARMDECK_PEER_NAMES='["robot_0"]',
            SWARMDECK_ODOMETRY="drift",
            SWARMDECK_TARGETS="0",
            EXPLORE_SECONDS="0",
            BACKEND_HOST="127.0.0.1",
            MEDIA_HOST="127.0.0.1",
            SWARMDECK_SERVER_URL="http://127.0.0.1:8080",
            SWARMDECK_EXPLORATION_ARCHITECTURE="v2",
            SWARMDECK_ROBOT_POSES="ground_truth",
            SWARMDECK_SOFTWARE_RENDER="true",
            ADAPTER_DELAY="5",
            ROS_LOCALHOST_ONLY="1",
            ROS_DOMAIN_ID="192",
            P1_BRAKE_TRACE="1",
        )
        volumes = []
        for v in s.get("volumes", []):
            if v.get("type") == "bind":
                target = v["target"]
                if target == "/app/sessions":
                    v["source"] = str(output / "sessions")
                if target in ("/run/swarmdeck-reset", "/app/sessions/simulation-reset"):
                    v["source"] = str(output / "sessions/simulation-reset")
                if target.startswith(("/dev", "/var/run", "/run/docker")):
                    raise ValueError("unsafe mount")
            volumes.append(v)
        volumes += [
            {"type": "bind", "source": str(output), "target": "/brake"},
        ]
        s["volumes"] = volumes
        if name == "server":
            cmd = s["command"]
            cmd[cmd.index("--config") + 1] = "/brake/config.json"
        if name == "argos":
            s["image"] = trace_image
        out["services"][name] = s
    return out


def invalidation_revision(admitted_revision):
    """An equal revision is intentionally stale under the real splicer contract."""
    value = int(admitted_revision)
    if not 0 <= value < (1 << 64) - 1:
        raise ValueError("cannot form newer test withdrawal revision")
    return value + 1


def wait_for_driver(process, output, pause_planner, timeout=210):
    """Host alone can pause its own planner; no Docker socket enters the sandbox."""
    deadline = time.monotonic() + timeout
    paused = False
    while process.poll() is None:
        if time.monotonic() >= deadline:
            raise TimeoutError("bounded controller driver deadline")
        if not paused and (output / "pause-planner.request").exists():
            pause_planner()
            paused = True
            (output / "pause-planner.ack").write_text(str(time.monotonic()))
        time.sleep(0.02)
    if process.returncode:
        raise RuntimeError(f"controller driver exited {process.returncode}")


def inside(case):
    """Real objective/Stop HTTP path; only optional current-lineage invalidation is injected."""
    import urllib.request
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from mgg_msgs.msg import LocalPath, LocalPathFeedback, LocalPathInvalidation

    rclpy.init()
    node = rclpy.create_node("p1_controller_chain_driver")
    data = {"truth": None, "feedback": None, "paths": {}}

    def log(kind, **values):
        print(
            json.dumps({"kind": kind, "wall_s": time.monotonic(), **values}), flush=True
        )

    def truth(msg):
        from sim_braking import truth_sample

        truth_sample(msg, "robot_0")
        data["truth"] = (time.monotonic(), msg)

    def path(msg):
        data["paths"][(msg.session_id, msg.epoch, msg.sequence_id)] = msg

    def feedback(msg):
        data["feedback"] = msg

    node.create_subscription(
        Odometry, "/robot_0/ground_truth", truth, qos_profile_sensor_data
    )
    node.create_subscription(
        LocalPath, "/robot_0/mgg/local_planner/local_path", path, 100
    )
    node.create_subscription(
        LocalPathFeedback,
        "/robot_0/mgg/local_planner/local_path_feedback",
        feedback,
        100,
    )
    pub = node.create_publisher(
        LocalPathInvalidation, "/robot_0/mgg/local_planner/local_path_invalidation", 10
    )

    def http(endpoint, payload):
        body = json.dumps(payload).encode()
        request = urllib.request.Request(
            "http://127.0.0.1:8080/api/robot/robot_0/" + endpoint,
            data=body,
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(request, timeout=3) as r:
            return json.load(r)

    origin = None
    sent = False
    moving_since = None
    stopped_since = None
    trigger = None
    start = time.monotonic()
    try:
        while time.monotonic() - start < 180:
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            if not data["truth"]:
                continue
            at, msg = data["truth"]
            p = msg.pose.pose.position
            v = msg.twist.twist.linear
            if now - at > 0.5:
                raise RuntimeError("stale physical truth")
            if origin is None:
                origin = (p.x, p.y)
            if ((p.x - origin[0]) ** 2 + (p.y - origin[1]) ** 2) ** 0.5 > 3:
                raise RuntimeError("3m travel boundary reached")
            if not sent:
                try:
                    response = http(
                        "goal",
                        {"x": 2.5, "y": 0, "yaw": 0, "explore_if_unknown": False},
                    )
                    sent = True
                    log("objective", response=response)
                except Exception:
                    if now - start > 120:
                        raise RuntimeError("real planner/adapter readiness timeout")
                    time.sleep(0.2)
                continue
            f = data["feedback"]
            key = (f.session_id, f.epoch, f.sequence_id) if f else None
            admitted = data["paths"].get(key)
            if trigger is None:
                if f and f.state == "executing" and admitted and abs(v.x) >= 0.1:
                    if f.speed_cap_mps > 0.300001:
                        raise RuntimeError("normal unqualified fence cap not retained")
                    moving_since = now if moving_since is None else moving_since
                    if now - moving_since >= 1:
                        trigger = now
                        log(
                            "stop_trigger",
                            case=case,
                            session_id=f.session_id,
                            epoch=f.epoch,
                            sequence_id=f.sequence_id,
                            speed_mps=v.x,
                            commit_length_m=admitted.commit_length_m,
                        )
                        if case == "stop":
                            log("stop_response", response=http("stop", {}))
                        elif case == "expiry":
                            Path("/brake/pause-planner.request").write_text(str(now))
                            log("planner_pause_requested")
                        else:
                            invalid = LocalPathInvalidation()
                            invalid.header = admitted.header
                            invalid.session_id = f.session_id
                            invalid.epoch = f.epoch
                            invalid.sequence_id = f.sequence_id
                            invalid.map_revision = invalidation_revision(
                                admitted.map_revision
                            )
                            invalid.reason = "isolated qualification test withdrawal"
                            pub.publish(invalid)
                else:
                    moving_since = None
            else:
                speed = (v.x * v.x + v.y * v.y) ** 0.5
                if speed <= 0.005:
                    stopped_since = now if stopped_since is None else stopped_since
                    if now - stopped_since >= 0.5:
                        log("rest_confirmed", elapsed_wall_s=now - trigger)
                        return
                else:
                    stopped_since = None
                if (
                    case == "expiry"
                    and now - trigger > 3
                    and not Path("/brake/pause-planner.ack").exists()
                ):
                    raise RuntimeError("isolated planner pause not acknowledged")
                if now - trigger > (12 if case == "expiry" else 5):
                    raise RuntimeError(
                        "production stop chain failed to reach sustained rest"
                    )
        raise RuntimeError("bounded chain test deadline")
    finally:
        try:
            log("finally_stop", response=http("stop", {}))
        finally:
            node.destroy_node()
            rclpy.shutdown()


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "inside":
        return inside(sys.argv[2])
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--runtime", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument(
        "--platform", choices=["bunker", "scout_mini", "spot"], default="bunker"
    )
    p.add_argument("--trace-image", required=True)
    p.add_argument("--trace-bridge", type=Path, required=True)
    p.add_argument("--case", choices=["stop", "invalidation", "expiry"], default="stop")
    p.add_argument("--run", action="store_true")
    a = p.parse_args()
    a.output = a.output.resolve()
    a.runtime = a.runtime.resolve()
    if not a.output.name.startswith("p1-brake-"):
        raise ValueError("dedicated project required")
    a.output.mkdir(parents=True, exist_ok=False)
    (a.output / "sessions/simulation-reset").mkdir(parents=True)
    env = {**os.environ, "SWARMDECK_MISSION_ID": str(uuid.uuid4())}
    model = json.loads(
        subprocess.check_output(
            [
                "docker",
                "compose",
                "--profile",
                "argos",
                "-f",
                str(a.runtime / "deploy/compose/docker-compose.yml"),
                "config",
                "--format",
                "json",
            ],
            env=env,
            text=True,
        )
    )
    # CPU attribution requires separate controller_server, not a composition container.
    launch = a.runtime / "swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py"
    (a.output / "session.launch.py").write_text(
        launch.read_text().replace(
            '"use_composition": "true"', '"use_composition": "false"'
        )
    )
    world = a.runtime / "swarmdeck_ros/src/swarmdeck_sim/scenario/make_argos_world.py"
    s = world.read_text()
    s = s.replace(
        'if __name__ == "__main__":',
        'LAYOUT=[(-12,-12,-11.8,12),(11.8,-12,12,12),(-12,-12,12,-11.8),(-12,11.8,12,12)]\nFURNITURE=[]\n\nif __name__ == "__main__":',
    )
    (a.output / "make_argos_world.py").write_text(s)
    config = {
        "name": a.output.name,
        "exploration_architecture": "v2",
        "seed": 20261008,
        "fleet": {
            "robot_count": 1,
            "robot_prefix": "robot_",
            "robot_type": a.platform,
            "odometry": "drift",
            "lidar": {"profile": "vlp16", "h_samples": 900},
        },
        "map": {"start_poses": {"robot_0": {"x": 0.0, "y": 0.0, "yaw": 0.0}}},
        "simulation": {
            "realtime_factor": 1,
            "mesh": {
                "range": "unlimited",
                "cap_bandwidth": False,
                "base_station": {"position": [0, 0, 0.15]},
            },
        },
        "video": {"width": 320, "height": 240, "fps": 5},
    }
    (a.output / "config.json").write_text(json.dumps(config, indent=2))
    (a.output / "swarmdeck_argos_bridge.py").write_bytes(a.trace_bridge.read_bytes())
    spec = isolate(model, a.output, a.platform, a.trace_image)
    spec["services"]["sim"]["volumes"].append(
        {
            "type": "bind",
            "source": str(a.output / "swarmdeck_argos_bridge.py"),
            "target": "/app/swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_argos_bridge.py",
            "read_only": True,
        }
    )
    spec["services"]["sim"]["volumes"] += [
        {
            "type": "bind",
            "source": str(a.output / name),
            "target": target,
            "read_only": True,
        }
        for name, target in [
            (
                "session.launch.py",
                "/app/swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py",
            ),
            (
                "make_argos_world.py",
                "/app/swarmdeck_ros/src/swarmdeck_sim/scenario/make_argos_world.py",
            ),
        ]
    ]
    for name in (
        "sim_controller_chain.py",
        "controller_chain_metrics.py",
        "sim_braking.py",
    ):
        (a.output / name).write_bytes(Path(__file__).with_name(name).read_bytes())
    (a.output / "compose.json").write_text(json.dumps(spec, indent=2))
    (a.output / "provenance.json").write_text(
        json.dumps(
            {
                "runtime": str(a.runtime),
                "qualified": False,
                "scope": "actual controller/fence at normal unqualified limits",
                "files": {
                    str(f.relative_to(a.output)): hashlib.sha256(
                        f.read_bytes()
                    ).hexdigest()
                    for f in a.output.rglob("*")
                    if f.is_file()
                },
            },
            indent=2,
        )
    )
    if not a.run:
        return
    compose = [
        "docker",
        "compose",
        "-p",
        a.output.name,
        "-f",
        str(a.output / "compose.json"),
    ]
    record = None
    record_log = None
    driver = None
    planner_paused = False
    try:
        subprocess.run(compose + ["up", "-d", "--no-build"], check=True)
        cid = subprocess.check_output(compose + ["ps", "-q", "sim"], text=True).strip()
        # Wait for the real standalone controller; never profile another process.
        probe = "import glob,pathlib; print(' '.join(p.split('/')[2] for p in glob.glob('/proc/[0-9]*/cmdline') if pathlib.Path(p).read_bytes().split(bytes([0]))[0].split(b'/')[-1]==b'controller_server'))"
        pid = None
        for _ in range(120):
            result = subprocess.run(
                ["docker", "exec", cid, "python3", "-c", probe],
                capture_output=True,
                text=True,
            )
            found = result.stdout.strip().split()
            if len(found) == 1:
                pid = found[0]
                break
            if len(found) > 1:
                raise RuntimeError("ambiguous controller process")
            time.sleep(1)
        if pid is None:
            raise RuntimeError("standalone controller did not start")
        record_log = (a.output / "controller-raw.jsonl").open("w")
        record = subprocess.Popen(
            [
                "docker",
                "exec",
                cid,
                "bash",
                "-lc",
                f"source /opt/ros/jazzy/setup.bash && source /app/swarmdeck_ros/install/setup.bash && exec python3 /brake/controller_chain_metrics.py collect --pid {pid} --duration 240",
            ],
            stdout=record_log,
            stderr=subprocess.STDOUT,
        )
        shell = 'source /opt/ros/jazzy/setup.bash && source /app/swarmdeck_ros/install/setup.bash && exec python3 /brake/sim_controller_chain.py inside "$1"'
        with (a.output / "driver.jsonl").open("w") as log:
            driver = subprocess.Popen(
                ["docker", "exec", cid, "bash", "-lc", shell, "chain", a.case],
                stdout=log,
                stderr=subprocess.STDOUT,
            )

            def pause_planner():
                nonlocal planner_paused
                subprocess.run(compose + ["pause", "mgg"], check=True)
                planner_paused = True

            wait_for_driver(driver, a.output, pause_planner)
    finally:
        if planner_paused:
            subprocess.run(compose + ["unpause", "mgg"], check=True)
        if driver is not None and driver.poll() is None:
            driver.terminate()
            driver.wait(timeout=5)
        if record is not None and record.poll() is None:
            record.terminate()
            try:
                record.wait(timeout=5)
            except subprocess.TimeoutExpired:
                record.kill()
                record.wait()
        if record_log is not None:
            record_log.close()
        with (a.output / "containers.log").open("w") as log:
            subprocess.run(
                compose + ["logs", "--timestamps", "--no-color"],
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        subprocess.run(compose + ["down", "--timeout", "10"], check=True)


if __name__ == "__main__":
    main()
