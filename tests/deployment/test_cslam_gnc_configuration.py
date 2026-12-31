"""Verify live GNC evidence from the patched backend, not TEASER's count."""

import json
import os
from pathlib import Path
import subprocess

import yaml

ROOT = Path(__file__).resolve().parents[2]


def numeric_values(value):
    if isinstance(value, dict):
        for item in value.values():
            yield from numeric_values(item)
    elif isinstance(value, list):
        for item in value:
            yield from numeric_values(item)
    elif isinstance(value, (int, float)):
        yield value


def test_gnc_configuration_not_confused_with_teaser():
    config = yaml.safe_load(
        (ROOT / "swarmdeck_ros/src/swarmdeck_cslam/config/cslam_lidar.yaml").read_text()
    )
    frontend = config["/**"]["ros__parameters"]["frontend"]
    assert frontend["registration_min_inliers"] == 18
    result = subprocess.run(
        [
            "docker",
            "run",
            "--rm",
            "--network",
            "none",
            "-e",
            "ROS_DOMAIN_ID=219",
            "-v",
            f"{ROOT / 'deploy/cslam/tests'}:/tests:ro",
            "--entrypoint",
            "bash",
            os.environ.get("SWARMDECK_CSLAM_PEER_IMAGE", "swarmdeck-cslam-phase0"),
            "-lc",
            "source /opt/ros/jazzy/setup.bash; "
            "source /cslam_ws/install/setup.bash; "
            "cmake -S /tests/native -B /tmp/t && "
            "cmake --build /tmp/t -j3 --target pose_graph_gnc_configuration && "
            "/tmp/t/pose_graph_gnc_configuration all --ros-args --params-file "
            "/cslam_ws/install/swarmdeck_cslam/share/swarmdeck_cslam/config/cslam_lidar.yaml",
        ],
        text=True,
        capture_output=True,
        timeout=300,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    evidence = json.loads(
        next(
            line.removeprefix("GNC_EVIDENCE ")
            for line in result.stdout.splitlines()
            if line.startswith("GNC_EVIDENCE ")
        )
    )
    for solve in (evidence, evidence["trusted_pre_solve"]):
        gnc = solve["gnc_configuration"]
        assert gnc.pop("frontend_min_inliers") == 18
        assert gnc["solver"] == "LM"
        assert gnc["threshold_mode"] == "per_factor_whitened_cost"
        assert all(value != 18 for value in numeric_values(gnc))
        assert sum(entry["count"] for entry in gnc["known_inliers"].values()) == 7
        assert '"registration_min_inliers"' not in json.dumps(gnc)


def test_gnc_configuration_patch_is_packaged_after_gate():
    dockerfile = (ROOT / "deploy/docker/Dockerfile.cslam").read_text()
    patch = "cslam-gnc-configuration-evidence.patch"
    assert f"COPY deploy/patches/{patch} /tmp/{patch}" in dockerfile
    assert dockerfile.index(f"git apply /tmp/{patch}") > dockerfile.index(
        "git apply /tmp/cslam-inter-robot-gate.patch"
    )
