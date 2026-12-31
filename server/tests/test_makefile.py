"""Exercise public Make commands in a scratch checkout with no real Docker or supervisor."""

import json
import os
from pathlib import Path
import shutil
import subprocess
from uuid import UUID

import pytest

REPO = Path(__file__).resolve().parents[2]
pytestmark = pytest.mark.skipif(
    os.name != "posix" or shutil.which("make") is None,
    reason="The simulation launcher requires POSIX and Make",
)
BASE = ["server", "ui", "mediamtx", "sim", "argos", "mgg"]
FOUR = [*BASE, "peer0", "peer1", "peer2", "peer3", "mapping"]


@pytest.fixture
def run_make(tmp_path):
    # Even with Docker stubbed, the launcher writes epochs, saves project state,
    # and manages a host process. Keep all three away from the real workspace.
    for name in (
        "Makefile",
        "scripts/sim-up",
        "deploy/simulation_launch.py",
        "deploy/simulation_reset.py",
        "deploy/sim_slot.py",
        "deploy/mgg/reset_protocol.py",
        "autonomy/map_epochs.py",
        "configs/4robot.yaml",
        "configs/4robot_bistro.yaml",
        "configs/3robot.yaml",
    ):
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text((REPO / name).read_text())
    (tmp_path / "scripts/sim-up").chmod(0o755)
    launcher = tmp_path / "deploy/simulation_launch.py"
    launcher.rename(launcher.with_name("real_launch.py"))
    launcher.write_text(
        "import real_launch\n"
        "real_launch.start_supervisor = lambda spec, env: None\n"
        "raise SystemExit(real_launch.main())\n"
    )
    # Never fall through to a host Docker client, even on a noexec temp mount.
    for tool in (
        "make",
        "awk",
        "bash",
        "dirname",
        "printf",
        "python3",
        "readlink",
        "rm",
    ):
        (tmp_path / tool).symlink_to(shutil.which(tool))
    docker = tmp_path / "docker"
    docker.write_text(
        "#!/usr/bin/env python3\n"
        "import json, os, sys\n"
        "keys = ('SWARMDECK_CONFIG', 'SWARMDECK_ODOMETRY', 'EXPLORE_SECONDS',\n"
        "        'SWARMDECK_MISSION_ID', 'SWARMDECK_PEER_NAMES', 'SWARMDECK_ROBOT_POSES',\n"
        "        'SWARMDECK_INTER_ROBOT_CLOSURES', 'SWARMDECK_TARGETS')\n"
        "with open(os.environ['CAPTURE'], 'a') as stream:\n"
        "    print(json.dumps({'args': sys.argv[1:], **{k: os.getenv(k) for k in keys}}), file=stream)\n"
        "if sys.argv[1] == 'build': print('sha256:test-image')\n"
    )
    docker.chmod(0o755)
    capture = tmp_path / "commands.jsonl"

    def run(*args):
        capture.unlink(missing_ok=True)
        result = subprocess.run(
            ["make", "--no-print-directory", "COMPOSE_PROJECT=review-test", *args],
            cwd=tmp_path,
            env={"PATH": str(tmp_path), "CAPTURE": str(capture)},
            text=True,
            capture_output=True,
            timeout=30,
        )
        assert result.returncode == 0, result.stdout + result.stderr
        if not capture.exists():
            return result.stdout, []
        return result.stdout, [
            json.loads(line) for line in capture.read_text().splitlines()
        ]

    return run


def test_default_simulation_is_argos_and_does_not_start_exploring(run_make):
    _, calls = run_make("up-sim")
    call = calls[-1]
    assert call["args"][:3] == ["compose", "-p", "review-test"]
    assert call["args"][call["args"].index("--profile") :] == [
        "--profile",
        "argos",
        "up",
        "--build",
        "--force-recreate",
        "-d",
        *FOUR,
        "fast_livo2",
    ]
    assert call["SWARMDECK_CONFIG"] == "/app/configs/4robot.yaml"
    assert call["SWARMDECK_ODOMETRY"] == "fast_livo2"
    assert call["SWARMDECK_ROBOT_POSES"] == "cslam"
    assert call["EXPLORE_SECONDS"] == "0"
    assert UUID(call["SWARMDECK_MISSION_ID"]).version == 4


@pytest.mark.parametrize("render", ["software", "gpu", "dri"])
@pytest.mark.parametrize("odometry", ["fast_livo2", "drift"])
def test_build_and_start_select_the_same_stack(run_make, tmp_path, render, odometry):
    options = ["SCENARIO=bistro", f"RENDER={render}", f"ODOMETRY={odometry}"]
    _, (build,) = run_make("build-sim", *options)
    assert not (tmp_path / "sessions").exists()
    _, calls = run_make("up-sim", *options, "SIM_ARGS=--no-build")
    start = calls[-1]
    services = FOUR + (["fast_livo2"] if odometry == "fast_livo2" else [])
    assert build["args"][build["args"].index("build") :] == ["build", *services]
    assert start["args"][start["args"].index("up") :] == [
        "up",
        "--force-recreate",
        "-d",
        *services,
    ]
    assert "up" not in build["args"]
    for call in (build, start):
        assert call["SWARMDECK_CONFIG"] == "/app/configs/4robot_bistro.yaml"
        assert call["SWARMDECK_ODOMETRY"] == odometry
        assert call["SWARMDECK_MISSION_ID"]
        assert json.loads(call["SWARMDECK_PEER_NAMES"]) == [
            f"robot_{i}" for i in range(4)
        ]
        overlays = [Path(arg).name for arg in call["args"] if arg.endswith(".yml")]
        assert overlays == ["docker-compose.yml"] + (
            [] if render == "software" else [f"docker-compose.{render}.yml"]
        )


def test_down_sim_stops_only_saved_services_and_preserves_volumes(run_make):
    _, calls = run_make(
        "up-argos-dev",
        "DETECTOR=1",
        "ROBOT_POSES=ground_truth",
        "SIM_ARGS=--inter-robot-closures",
        "EXPLORE=20",
        "TARGETS=7",
    )
    up = calls[-1]
    assert up["SWARMDECK_CONFIG"] == "/app/configs/3robot.yaml"
    assert up["SWARMDECK_ODOMETRY"] == "drift"
    assert up["SWARMDECK_ROBOT_POSES"] == "ground_truth"
    assert up["SWARMDECK_INTER_ROBOT_CLOSURES"] == "true"
    assert up["EXPLORE_SECONDS"] == "20"
    assert up["SWARMDECK_TARGETS"] == "7"
    services = [
        "server",
        "ui",
        "duck_detector",
        "mediamtx",
        "sim",
        "argos",
        "mgg",
        "peer0",
        "peer1",
        "peer2",
        "mapping",
    ]
    prefix = up["args"][: up["args"].index("up")]
    assert any(arg.endswith("docker-compose.dri.yml") for arg in prefix)
    _, (stop, remove) = run_make("down-sim")
    assert stop["args"] == [*prefix, "stop", *services]
    assert remove["args"] == [*prefix, "rm", "-f", *services]


def test_help_and_dry_run_do_not_execute_docker(run_make, tmp_path):
    help_text, calls = run_make()
    assert "up-sim" in help_text and "docker-purge" in help_text
    assert not calls
    for target in ("up-sim", "build-sim", "up-argos-bistro-gpu", "build-argos"):
        text, calls = run_make(target, "SIM_ARGS=--dry-run")
        assert "Dry Run" in text
        assert not calls
    assert not (tmp_path / "sessions").exists()


def test_non_simulation_commands_respect_slots_and_keep_volumes(run_make, tmp_path):
    _, (build,) = run_make("build-server")
    assert UUID(build["SWARMDECK_MISSION_ID"]).version == 4
    assert build["SWARMDECK_PEER_NAMES"] == "[]"
    epoch = Path("sessions/simulation-reset-slot1/deployment.env")
    (tmp_path / epoch).parent.mkdir(parents=True)
    (tmp_path / epoch).write_text("SWARMDECK_MISSION_ID=saved\n")
    _, (down,) = run_make("docker-down", "SWARMDECK_SIM_SLOT=1")
    assert down["args"] == [
        "compose",
        "-p",
        "review-test",
        "--env-file",
        str(epoch),
        "-f",
        "deploy/compose/docker-compose.yml",
        "--profile",
        "*",
        "down",
    ]
    assert down["SWARMDECK_MISSION_ID"] is None
    _, (operator,) = run_make("build-deploy", "SWARMDECK_SIM_SLOT=1")
    assert "--env-file" not in operator["args"]
    assert "deploy/compose/docker-compose.zenoh.yml" in operator["args"]


def test_docker_test_uses_read_only_checkout_contracts_without_live_mounts(
    run_make, tmp_path
):
    _, (build, run) = run_make("docker-test")
    assert build["args"] == [
        "build",
        "--quiet",
        "-f",
        "deploy/docker/Dockerfile.server",
        ".",
    ]
    args = run["args"]
    assert args[:4] == ["run", "--rm", "--network", "none"]
    assert args[-6:] == [
        "sha256:test-image",
        "python",
        "-m",
        "pytest",
        "/app/server/tests",
        "-q",
    ]
    mounts = [args[i + 1] for i, arg in enumerate(args) if arg == "--mount"]
    assert set(mounts) == {
        f"type=bind,src={tmp_path}/{p},dst=/app/{p},readonly"
        for p in (
            "Makefile",
            "pytest.ini",
            "deploy",
            "ui/src",
            "ui/package.json",
            "tests/deployment",
        )
    }
    assert not any("sessions" in arg or "docker.sock" in arg for arg in args)
    assert not (tmp_path / "sessions").exists()


def test_clean_only_removes_local_outputs(run_make, tmp_path):
    generated = [
        "server/.venv",
        "agent/.venv",
        "ui/dist",
        "ui/node_modules",
        "swarmdeck_ros/build",
        "swarmdeck_ros/install",
        "swarmdeck_ros/log",
        "argos/build",
    ]
    retained = ["sessions/captures", "research/notes", "server/swarmdeck_server"]
    for relative in generated + retained:
        path = tmp_path / relative
        path.mkdir(parents=True)
        (path / "sentinel").write_text("keep or remove according to scope")
    _, calls = run_make("clean")
    assert all(not (tmp_path / path).exists() for path in generated)
    assert all((tmp_path / path / "sentinel").exists() for path in retained)
    assert not calls
