"""The drone image builds EGO-Planner from a pinned revision only."""

from pathlib import Path
import re

DOCKERFILE = Path(__file__).parents[2] / "deploy/docker/Dockerfile.drone"


def args(text):
    return dict(re.findall(r"^ARG (\w+)=(\S+)$", text, re.MULTILINE))


def test_ego_is_pinned_to_a_full_commit():
    pinned = args(DOCKERFILE.read_text())
    assert re.fullmatch(r"[0-9a-f]{40}", pinned["EGO_REV"])
    assert pinned["EGO_REPO"].startswith("https://github.com/")


def test_only_the_planner_packages_are_built():
    text = DOCKERFILE.read_text()
    assert "--packages-up-to ego_planner" in text
    # Its simulator is not ours to run.
    assert "so3_quadrotor_simulator" not in text
    assert "MAKEFLAGS=-j3" in text


def test_the_build_environment_is_a_named_stage():
    assert re.search(
        r"^FROM ros:jazzy-perception AS deps$", DOCKERFILE.read_text(), re.M
    )


def test_the_launch_has_its_shared_drone_configuration_in_the_image():
    assert "COPY adapters/drone_config.py /app/adapters/drone_config.py" in (
        DOCKERFILE.read_text()
    )
