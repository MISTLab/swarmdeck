#!/usr/bin/env python3
"""Prepare a real-platform, flat-floor, network-none braking sandbox; run opt-in."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time
from tools.sim_braking import LIMITS

GENERATOR = r"""
import json,sys
from pathlib import Path
sys.path.insert(0,"/app/swarmdeck_ros/src/swarmdeck_sim/scenario")
import make_argos_world as world
import make_argos_session as session
out=Path("/brake")
# Same Jolt floor and robot dynamics. Only distant enclosing scene walls;
# no duplicate collision floor, furniture, targets, adapter or navigation.
world.LAYOUT=[(-12,-12,-11.8,12),(11.8,-12,12,12),(-12,-12,12,-11.8),(-12,11.8,12,12)]
world.FURNITURE=[]
world.build_indoor_world(floor=True).export_gltf(out/"indoor.gltf")
world.build_indoor_world(floor=False).export_gltf(world.collision_path(out/"indoor.gltf"))
xml=session.generate_argos_xml(out/"config.json",robot_count=1,world_gltf="/brake/indoor.gltf",targets=0,socket_path="/brake/argos.sock",uf_socket_path="/brake/unused.sock",odometry="drift",threads=1)
(out/"session.argos").write_text(xml)
"""


def specification(output, project, platform, sim_image, argos_image):
    import re

    if platform not in LIMITS or not re.fullmatch(r"p1-brake-[a-z0-9-]+", project):
        raise ValueError("dedicated simulated-platform project required")
    for image in (sim_image, argos_image):
        if not re.fullmatch(r"sha256:[0-9a-f]{64}", image):
            raise ValueError("immutable image IDs required")
    labels = {
        "swarmdeck.braking.sandbox": "actuator-only",
        "swarmdeck.braking.robot": "robot_0",
        "swarmdeck.braking.platform": platform,
    }
    base = {
        "network_mode": "none",
        "init": True,
        "privileged": False,
        "cpus": 2,
        "mem_limit": "4g",
        "labels": labels,
        "volumes": [f"{output.resolve()}:/brake"],
    }
    sim = {
        **base,
        "image": sim_image,
        "environment": {
            "ROS_LOCALHOST_ONLY": "1",
            "ROS_DOMAIN_ID": "191",
            "ROS_DISTRO": "jazzy",
        },
        "entrypoint": ["bash", "-lc"],
        "command": [
            "source /opt/ros/jazzy/setup.bash && source /app/swarmdeck_ros/install/setup.bash && exec python3 /app/swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_argos_bridge.py --socket /brake/argos.sock --config /brake/config.json"
        ],
    }
    argos = {
        **base,
        "image": argos_image,
        "environment": {
            "ARGOS_PLUGIN_PATH": "/usr/local/lib/argos3",
            "VK_DRIVER_FILES": "/usr/share/vulkan/icd.d/lvp_icd.json",
        },
        "entrypoint": ["bash", "-lc"],
        "command": [
            "for n in $(seq 1 30); do test -S /brake/argos.sock && break; sleep 1; done; test -S /brake/argos.sock && cd /brake && exec argos3 -c /brake/session.argos"
        ],
    }
    return {"services": {"sim": sim, "argos": argos}}


def process_names(output):
    """Docker top requires PID even when only command names are needed."""
    return [
        parts[1]
        for line in output.splitlines()
        if len(parts := line.strip().split(None, 1)) == 2 and parts[0].isdigit()
    ]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--project", required=True)
    p.add_argument("--platform", choices=LIMITS, required=True)
    p.add_argument("--direction", choices=("forward", "reverse"), required=True)
    p.add_argument("--sim-image-id", required=True)
    p.add_argument("--argos-image-id", required=True)
    p.add_argument(
        "--run",
        action="store_true",
        help="launch reviewed standalone simulator and collect one trial",
    )
    a = p.parse_args()
    spec = specification(
        a.output, a.project, a.platform, a.sim_image_id, a.argos_image_id
    )
    a.output.mkdir(parents=True, exist_ok=False)
    config = {
        "name": a.project,
        "seed": 20261008,
        "fleet": {
            "robot_count": 1,
            "robot_prefix": "robot_",
            "robot_type": a.platform,
            "odometry": "drift",
            "lidar": {"profile": "vlp16", "h_samples": 900},
        },
        "map": {"start_poses": {"robot_0": {"x": 0.0, "y": 0.0, "yaw": 0.0}}},
        "video": {"width": 320, "height": 240, "fps": 5},
        "simulation": {"realtime_factor": 1},
    }
    (a.output / "config.json").write_text(json.dumps(config, indent=2))
    (a.output / "compose.json").write_text(json.dumps(spec, indent=2))
    (a.output / "generate.py").write_text(GENERATOR)
    # Preparation only: neither process below starts ARGoS or a ROS node.
    subprocess.run(
        [
            "docker",
            "run",
            "--rm",
            "--network",
            "none",
            "--entrypoint",
            "python3",
            "-v",
            f"{a.output.resolve()}:/brake",
            a.sim_image_id,
            "/brake/generate.py",
        ],
        check=True,
    )
    subprocess.run(
        [
            "docker",
            "run",
            "--rm",
            "--network",
            "none",
            "--entrypoint",
            "bash",
            a.argos_image_id,
            "-lc",
            "command -v argos3 && test -f /usr/local/lib/argos3/libswarmdeck_argos.so && test -d /app/argos/assets/robots && test -f /usr/share/vulkan/icd.d/lvp_icd.json",
        ],
        check=True,
    )
    manifest = {
        "scope": "actuator-only; not MPPI/fence qualification",
        "sim_image": a.sim_image_id,
        "argos_image": a.argos_image_id,
        "files": {
            str(f.relative_to(a.output)): hashlib.sha256(f.read_bytes()).hexdigest()
            for f in a.output.rglob("*")
            if f.is_file()
        },
    }
    (a.output / "provenance.json").write_text(json.dumps(manifest, indent=2))
    if not a.run:
        return 0
    compose = [
        "docker",
        "compose",
        "-p",
        a.project,
        "-f",
        str(a.output / "compose.json"),
    ]
    try:
        subprocess.run(compose + ["up", "-d"], check=True)
        containers = {
            service: subprocess.check_output(
                compose + ["ps", "-q", service], text=True
            ).strip()
            for service in ("sim", "argos")
        }
        # Only wait for this private simulator's process startup; collector
        # separately requires clock, ground truth and sole cmd_vel ownership.
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            argos_names = subprocess.check_output(
                ["docker", "top", containers["argos"], "-eo", "pid,comm"], text=True
            )
            sim_processes = subprocess.check_output(
                ["docker", "top", containers["sim"], "-eo", "pid,args"], text=True
            )
            if "argos3" in process_names(argos_names) and any(
                line.startswith("python3 ") and "swarmdeck_argos_bridge.py" in line
                for line in process_names(sim_processes)
            ):
                break
            time.sleep(0.2)
        else:
            raise RuntimeError("private simulator processes did not start")
        command = [
            sys.executable,
            str(Path(__file__).with_name("sim_braking.py")),
            "--container",
            containers["sim"],
            "--argos-container",
            containers["argos"],
            "--project",
            a.project,
            "--image-id",
            a.sim_image_id,
            "--argos-image-id",
            a.argos_image_id,
            "--robot",
            "robot_0",
            "--platform",
            a.platform,
            "--direction",
            a.direction,
            "--output",
            str(a.output / "measurement"),
        ]
        return subprocess.run(command).returncode
    finally:
        with (a.output / "containers.log").open("w") as log:
            subprocess.run(
                compose + ["logs", "--no-color", "--timestamps"],
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        subprocess.run(compose + ["down", "--timeout", "10"], check=True)


if __name__ == "__main__":
    raise SystemExit(main())
