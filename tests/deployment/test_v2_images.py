"""Exploration v2 packaging (phase 1a Task 7, C7 and C7a).

The Dockerfile checks always run. With ``--run-v2-images`` the four images
must already be built (their tags below, or SWARMDECK_V2_<ROLE>_IMAGE), and
tests/deployment/v2_image_smoke.py runs in each with no network:

    pytest -q tests/deployment/test_v2_images.py --run-v2-images
"""

import os
import re
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
DOCKER = REPO / "deploy/docker"
SMOKE = REPO / "tests/deployment/v2_image_smoke.py"
DOC = REPO / "docs/operations/exploration-v2-ground.md"
# Role: (default image tag, the root holding the shared `adapters` package).
IMAGES = {
    "mgg": ("swarmdeck-mgg:local", "/app"),
    "sim": ("swarmdeck-sim:local", "/app"),
    "robot-ros2": ("swarmdeck-robot-ros2:local", "/app"),
    "nav2": ("swarmdeck-robot-nav2:local", "/opt/swarmdeck_shared"),
}
SETUP_FILES = (
    "/opt/mgg/ros2/install/setup.bash",
    "/nav_ws/install/setup.bash",
    "/app/swarmdeck_ros/install/setup.bash",
    "/opt/swarmdeck-mgg-msgs/setup.bash",
)


def _dockerfile(name):
    return (DOCKER / f"Dockerfile.{name}").read_text()


def test_mgg_image_copies_the_switch_beside_drone_config():
    assert (
        "COPY adapters/exploration_architecture.py "
        "/app/adapters/exploration_architecture.py"
    ) in _dockerfile("mgg")


def test_nav2_image_ships_the_switch_as_a_namespace_package():
    dockerfile = _dockerfile("robot-nav2")
    assert (
        "COPY adapters/exploration_architecture.py "
        "/opt/swarmdeck_shared/adapters/exploration_architecture.py"
    ) in dockerfile
    assert re.search(r"^ENV PYTHONPATH=\"?/opt/swarmdeck_shared\b", dockerfile, re.M)
    # Only the resolver: no whole adapters tree and no __init__.py (C7a).
    instructions = [
        line for line in dockerfile.splitlines() if not line.startswith("#")
    ]
    assert not any("__init__" in line for line in instructions)
    assert not any(re.match(r"COPY adapters/? ", line) for line in instructions)


@pytest.mark.parametrize("name", ["sim", "robot-ros2"])
def test_sim_and_robot_images_already_ship_adapters(name):
    assert "COPY adapters /app/adapters" in _dockerfile(name)


def test_temporary_mgg_pin_is_one_documented_lane_sha():
    pins = {
        name: re.findall(r"^ARG MGG_REV=([0-9a-f]{40})$", _dockerfile(name), re.M)
        for name in ("mgg", "sim", "robot-ros2")
    }
    assert all(len(found) == 1 for found in pins.values()), pins
    (sha,) = {found[0] for found in pins.values()}
    text = DOC.read_text()
    assert sha in text
    assert "temporary" in text.lower()


def _image(role):
    default, _ = IMAGES[role]
    return os.environ.get(
        f"SWARMDECK_V2_{role.upper().replace('-', '_')}_IMAGE", default
    )


@pytest.mark.docker
@pytest.mark.parametrize("role", list(IMAGES))
def test_v2_image_smoke(request, role):
    if not request.config.getoption("--run-v2-images", default=False):
        pytest.skip("pass --run-v2-images to smoke the built v2 images")
    image = _image(role)
    inspect = subprocess.run(
        ["docker", "image", "inspect", image], capture_output=True, timeout=30
    )
    assert inspect.returncode == 0, f"build {image} first"
    _, shared_root = IMAGES[role]
    sources = " ".join(SETUP_FILES)
    script = (
        "source /opt/ros/$ROS_DISTRO/setup.bash; "
        f'for f in {sources}; do test -f "$f" && source "$f"; done; '
        f"PYTHONPATH={shared_root}:$PYTHONPATH python3 /tmp/smoke.py {role}"
    )
    result = subprocess.run(
        [
            "docker",
            "run",
            "--rm",
            "--network",
            "none",
            "--entrypoint",
            "bash",
            "-v",
            f"{SMOKE}:/tmp/smoke.py:ro",
            image,
            "-lc",
            script,
        ],
        capture_output=True,
        text=True,
        timeout=300,
    )
    output = result.stdout + result.stderr
    assert result.returncode == 0, output
    assert f"v2 image smoke passed: {role}" in result.stdout, output
