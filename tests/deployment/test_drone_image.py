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


SIM_DOCKERFILE = Path(__file__).parents[2] / "deploy/docker/Dockerfile.sim"
EGO_MSGS_SCRIPT = Path(__file__).parents[2] / "deploy/docker/build-ego-msgs.sh"


def test_the_sim_images_ego_messages_come_from_the_drone_images_ego():
    """The drone adapter (in the sim image) and EGO (in the drone image)
    must share one traj_utils: one EGO revision for both images."""
    drone, sim = args(DOCKERFILE.read_text()), args(SIM_DOCKERFILE.read_text())
    assert sim["EGO_REV"] == drone["EGO_REV"]
    assert sim["EGO_REPO"] == drone["EGO_REPO"]


def test_the_sim_image_builds_only_egos_messages():
    text = SIM_DOCKERFILE.read_text()
    assert 'RUN bash /tmp/build-ego-msgs.sh "$EGO_REV" "$EGO_REPO"' in text
    assert "/opt/swarmdeck-ego-msgs/lib/python3.12/site-packages" in text
    script = EGO_MSGS_SCRIPT.read_text()
    assert "src/planner/traj_utils/msg" in script
    assert "--packages-select traj_utils quadrotor_msgs" in script
    assert "src/uav_simulator/Utils/quadrotor_msgs" in script
    assert 'cp -a "$quadrotor_package" /tmp/ego-msgs-package/quadrotor_msgs' in script
    assert "$quadrotor_package/msg/PositionCommand.msg" in script
    # Not the planner, and not traj_utils' PCL-bound library.
    assert "ego_planner" not in script and "find_package(PCL" not in script
    for message in ("PlannerCommand", "CommandState"):
        assert message in script


def test_the_drone_container_has_a_memory_limit_without_swap():
    """Run drone-r5 (diag-drone7): EGO grew to 20.8 GB, the host's global
    OOM killer fired and the same pressure dropped the adapter's websocket.
    The drone service's cgroup bounds EGO (the container's largest process,
    which its cgroup's OOM killer takes first, and the launch respawns), and
    swap is no way around the bound."""
    import yaml

    compose = Path(__file__).parents[2] / "deploy/compose/docker-compose.yml"
    drone = yaml.safe_load(compose.read_text())["services"]["drone"]
    limit = drone["mem_limit"]
    assert re.fullmatch(r"\$\{SWARMDECK_DRONE_MEM_LIMIT:-\d+[mg]\}", limit)
    assert drone["memswap_limit"] == limit
