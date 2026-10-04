"""C-SLAM's sim relay must use the peer image's patched wire interfaces.

Image check: SWARMDECK_CSLAM_SIM_IMAGE=swarmdeck-sim-phase0
SWARMDECK_CSLAM_PEER_IMAGE=swarmdeck-cslam-phase0 pytest -q <this file>.
Missing images fail the check, rather than silently qualifying the overlay.
"""

import os
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "deploy/docker/build-cslam-msgs.sh"
SIM = ROOT / "deploy/docker/Dockerfile.sim"


def test_overlay_uses_pinned_revision_and_patch_order():
    upstream = yaml.safe_load((ROOT / "deploy/cslam/upstream.repos").read_text())[
        "repositories"
    ]["cslam_interfaces"]
    sim = SIM.read_text()
    args = dict(re.findall(r"^ARG (\w+)=(\S+)$", sim, re.M))
    assert args["CSLAM_INTERFACES_REV"] == upstream["version"]
    assert args["CSLAM_INTERFACES_REPO"] == upstream["url"]
    peer = (ROOT / "deploy/docker/Dockerfile.cslam").read_text()
    patches = re.findall(r"^COPY (deploy/patches/cslam-\S+\.patch) ", peer, re.M)
    expected = [
        Path(patch).name
        for patch in patches
        if re.search(r"^\+\+\+ b/cslam_interfaces/", (ROOT / patch).read_text(), re.M)
    ]
    assert expected
    script = SCRIPT.read_text()
    actual = re.findall(r"^  (cslam-\S+\.patch)$", script, re.M)
    assert actual == expected
    copied = re.findall(r"deploy/patches/(cslam-\S+\.patch)", sim)
    assert copied == expected
    assert "--include='cslam_interfaces/*'" in script
    assert '--depth 1 "$repository" "$revision"' in script
    assert "--packages-select cslam_common_interfaces --merge-install" in script
    assert "--install-base /opt/swarmdeck-cslam-msgs" in script
    assert 'RUN bash /tmp/build-cslam-msgs.sh "$CSLAM_INTERFACES_REV"' in sim
    assert "ros-jazzy-rtabmap-msgs" in sim
    assert sim.index(". /opt/swarmdeck-cslam-msgs/setup.sh") < sim.index("colcon build")
    package = ET.parse(ROOT / "swarmdeck_ros/src/swarmdeck_sim/package.xml")
    assert "cslam_common_interfaces" in [
        element.text for element in package.findall("exec_depend")
    ]


def interface_show(image, setup, message):
    result = subprocess.run(
        [
            "docker",
            "run",
            "--rm",
            "--network",
            "none",
            "--entrypoint",
            "bash",
            image,
            "-lc",
            f"source /opt/ros/jazzy/setup.bash && source {setup} && "
            f"ros2 interface show cslam_common_interfaces/msg/{message}",
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.stdout.strip(), f"{image}: empty interface for {message}"
    return result.stdout


@pytest.mark.docker
@pytest.mark.parametrize(
    "message",
    ["InterRobotLoopClosure", "PoseGraph", "OptimizationResult", "RobotHeartbeat"],
)
def test_overlay_type_hashes_match_peer_image(message):
    sim = os.environ.get("SWARMDECK_CSLAM_SIM_IMAGE", "swarmdeck-sim-phase0")
    peer = os.environ.get("SWARMDECK_CSLAM_PEER_IMAGE", "swarmdeck-cslam-phase0")
    assert interface_show(
        sim, "/opt/swarmdeck-cslam-msgs/setup.bash", message
    ) == interface_show(peer, "/cslam_ws/install/setup.bash", message)


@pytest.mark.docker
def test_overlay_is_available_from_sim_workspace_setup():
    image = os.environ.get("SWARMDECK_CSLAM_SIM_IMAGE", "swarmdeck-sim-phase0")
    # This is the entrypoint's setup chain: it must find the overlay without
    # explicitly sourcing it again, and adapters must stay a namespace package.
    subprocess.run(
        [
            "docker",
            "run",
            "--rm",
            "--network",
            "none",
            "--entrypoint",
            "bash",
            image,
            "-lc",
            "source /opt/ros/jazzy/setup.bash && "
            "source /app/swarmdeck_ros/install/setup.bash && "
            "python3 -c 'import adapters.drone_config, adapters.peer_coordination; "
            "import adapters.exploration_architecture; "
            "import adapters; assert adapters.__file__ is None; "
            "from cslam_common_interfaces.msg import InterRobotLoopClosure, "
            "PoseGraph, OptimizationResult, RobotHeartbeat; "
            "from ament_index_python.packages import get_packages_with_prefixes; "
            'assert "cslam" not in get_packages_with_prefixes()\'',
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=60,
    )
