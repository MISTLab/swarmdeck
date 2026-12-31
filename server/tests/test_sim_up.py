"""The public simulation launcher selects one complete, coherent stack."""

import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from deploy import simulation_launch as launch

REPO = Path(__file__).resolve().parents[2]


def arguments(*values):
    return launch.parser().parse_args(list(values))


@pytest.fixture(autouse=True)
def isolated_launcher(tmp_path, monkeypatch):
    monkeypatch.setenv("COMPOSE_PROJECT", "test")
    monkeypatch.setattr(launch, "STATE_ROOT", tmp_path / "state")
    monkeypatch.setattr(launch, "RESET_ROOT", tmp_path / "reset")
    monkeypatch.setattr(launch, "ENV_FILE", launch.RESET_ROOT / "deployment.env")


@pytest.mark.parametrize("existing", [False, True])
def test_build_only_leaves_session_and_supervisor_untouched(
    existing, tmp_path, monkeypatch
):
    config = tmp_path / "two.yaml"
    config.write_text("fleet:\n  robot_count: 2\n  robot_prefix: rover_\n")
    overlay = launch.STATE_ROOT / "test.custom-config.yml"
    if existing:
        launch.STATE_ROOT.mkdir()
        launch.RESET_ROOT.mkdir()
        launch.state_path("test").write_text("obsolete")
        launch.ENV_FILE.write_text("SWARMDECK_MISSION_ID=current\n")
        overlay.write_text("active")
    monkeypatch.setenv("SWARMDECK_HOST_NETWORK", "0")
    for name in (
        "stop_supervisor",
        "start_supervisor",
        "new_epoch",
        "ensure_deployment_env",
    ):
        monkeypatch.setattr(launch, name, Mock(side_effect=AssertionError(name)))
    run = Mock()
    run.return_value.returncode = 7
    monkeypatch.setattr(launch.subprocess, "run", run)
    assert (
        launch.main(
            [
                "--scenario",
                str(config),
                "--gpu",
                "--detector",
                "--drift",
                "--build-only",
            ]
        )
        == 7
    )
    run.assert_called_once()
    command = run.call_args.args[0]
    assert command[:4] == ["docker", "compose", "-p", "test"]
    assert ("--env-file" in command) is existing
    assert str(launch.COMPOSE / "docker-compose.gpu.yml") in command
    assert str(overlay) not in command
    assert command[command.index("--profile") :] == [
        "--profile",
        "argos",
        "build",
        "server",
        "ui",
        "duck_detector",
        "mediamtx",
        "sim",
        "argos",
        "mgg",
        "peer0",
        "peer1",
        "mapping",
    ]
    env = run.call_args.kwargs["env"]
    assert env["SWARMDECK_MISSION_ID"] == "build-only"
    assert json.loads(env["SWARMDECK_PEER_NAMES"]) == ["rover_0", "rover_1"]
    if existing:
        assert launch.ENV_FILE.read_text() == "SWARMDECK_MISSION_ID=current\n"
        assert overlay.read_text() == "active"
        assert launch.state_path("test").read_text() == "obsolete"
    else:
        assert not launch.RESET_ROOT.exists()
        assert not launch.STATE_ROOT.exists()


@pytest.mark.parametrize("action", ["--down", "--status", "--logs", "--no-build"])
def test_build_only_rejects_conflicting_actions(action, monkeypatch):
    monkeypatch.setattr(launch.subprocess, "run", Mock(side_effect=AssertionError))
    with pytest.raises(SystemExit, match="2"):
        launch.main([action, "--build-only"])


@pytest.mark.parametrize("action", [[], ["--build-only"]])
def test_dry_run_does_not_write_custom_mount(action, tmp_path, monkeypatch, capsys):
    config = tmp_path / "two.yaml"
    config.write_text("fleet:\n  robot_count: 2\n  robot_prefix: rover_\n")
    monkeypatch.setattr(launch.subprocess, "run", Mock(side_effect=AssertionError))
    assert launch.main(["--scenario", str(config), "--dry-run", *action]) == 0
    assert ("argos build " if action else "argos up ") in capsys.readouterr().out
    assert not launch.STATE_ROOT.exists()
    assert not launch.RESET_ROOT.exists()


def test_down_does_not_remove_containers_if_stop_fails(monkeypatch):
    monkeypatch.setattr(launch, "ensure_deployment_env", lambda path: {})
    run = Mock()
    run.return_value.returncode = 12
    monkeypatch.setattr(launch.subprocess, "run", run)
    assert launch.main(["--down"]) == 12
    run.assert_called_once()
    assert "stop" in run.call_args.args[0]


def test_loopback_is_opt_in_and_incompatible_with_host_network(monkeypatch):
    monkeypatch.setenv("SWARMDECK_HOST_NETWORK", "0")
    monkeypatch.delenv("SWARMDECK_SIM_LOOPBACK", raising=False)
    spec = launch.build_spec(arguments("--drift", "--no-build"), "test")
    normal = launch.process_environment(spec)
    monkeypatch.setenv("SWARMDECK_SIM_LOOPBACK", "1")
    local = launch.process_environment(spec)
    for key in launch.sim_slot.HOST_PORTS:
        assert local[key] == "127.0.0.1:" + normal[key]
    monkeypatch.setenv("SWARMDECK_HOST_NETWORK", "1")
    with pytest.raises(ValueError, match="isolated network"):
        launch.process_environment(spec)


def test_default_stack_has_one_backend_and_all_products():
    spec = launch.build_spec(arguments("--drift", "--no-build"), "test")
    assert spec["version"] == 2
    assert "backend" not in spec
    assert spec["robot_names"] == ["robot_0", "robot_1", "robot_2", "robot_3"]
    assert {"peer0", "peer1", "peer2", "peer3"}.issubset(spec["services"])
    assert {"mapping", "mgg"}.issubset(spec["services"])
    assert "slam" not in spec["services"]
    assert spec["compose_files"] == [str(launch.COMPOSE / "docker-compose.yml")]
    environment = launch.process_environment(
        spec, {"SWARMDECK_MISSION_ID": "mission", "SWARMDECK_TEST_DOMAIN": "42"}
    )
    assert "SWARMDECK_SLAM_BACKEND" not in environment
    assert environment["SWARMDECK_MOLA_PLANNER_MAPS"] == "true"
    assert "SWARMDECK_MGG_MAP_BACKEND" not in environment
    assert json.loads(environment["SWARMDECK_PEER_NAMES"]) == spec["robot_names"]


def test_removed_mapping_flags_are_not_accepted():
    with pytest.raises(SystemExit):
        arguments("--legacy-cloud")
    with pytest.raises(SystemExit):
        arguments("--mola")


def test_dev_selects_three_peers_and_never_fast_livo2():
    spec = launch.build_spec(arguments("--dev"), "test")
    assert spec["render"] == "dri"
    assert spec["odometry"] == "drift"
    assert [service for service in spec["services"] if service.startswith("peer")] == [
        "peer0",
        "peer1",
        "peer2",
    ]
    assert "fast_livo2" not in spec["services"]


def test_custom_scenario_mounts_config_and_selects_exact_peers(tmp_path):
    config = tmp_path / "two.yaml"
    config.write_text("fleet:\n  robot_count: 2\n  robot_prefix: rover_\n")
    spec = launch.build_spec(
        arguments("--scenario", str(config), "--fast-livo2"), "test"
    )
    assert spec["robot_names"] == ["rover_0", "rover_1"]
    assert [service for service in spec["services"] if service.startswith("peer")] == [
        "peer0",
        "peer1",
    ]
    overlay = Path(spec["compose_files"][-1])
    overlay_text = overlay.read_text()
    assert f"source: {json.dumps(str(config.resolve()))}" in overlay_text
    assert "target: /tmp/swarmdeck-launch.yaml" in overlay_text
    assert spec["container_config"] == "/tmp/swarmdeck-launch.yaml"


def test_custom_scenario_rejects_more_than_six_peers(tmp_path):
    config = tmp_path / "seven.yaml"
    config.write_text("fleet:\n  robot_count: 7\n  robot_prefix: robot_\n")
    with pytest.raises(ValueError, match="at most 6 peers"):
        launch.build_spec(arguments("--scenario", str(config)), "test")


def test_the_six_robot_scenario_starts_six_peers_and_the_drone():
    spec = launch.build_spec(arguments("--scenario", "subt_fleet6"), "test")
    assert spec["robot_names"] == [f"robot_{index}" for index in range(6)]
    assert spec["robot_platforms"]["robot_5"] == "drone"
    assert {*(f"peer{index}" for index in range(6)), "drone"}.issubset(spec["services"])


def test_the_drone_scenario_starts_five_peers_and_the_drone():
    spec = launch.build_spec(arguments("--scenario", "subt_drone"), "test")
    assert spec["robot_platforms"]["robot_4"] == "drone"
    assert {"peer4", "drone"}.issubset(spec["services"])
    assert "peer4" in launch.OPTIONAL_SIMULATION_SERVICES


def test_every_simulation_peer_has_a_compose_service():
    import yaml

    services = yaml.safe_load((launch.COMPOSE / "docker-compose.yml").read_text())[
        "services"
    ]
    for index in range(launch.MAX_SIMULATION_PEERS):
        peer = services[f"peer{index}"]
        assert peer["environment"]["SWARMDECK_PEER_INDEX"] == str(index)
        assert peer["image"] == services["peer0"]["image"]


def test_state_loader_rejects_obsolete_versions(tmp_path, monkeypatch):
    monkeypatch.setattr(launch, "STATE_ROOT", tmp_path)
    (tmp_path / "test.json").write_text(
        json.dumps(
            {
                "version": 1,
                "project": "test",
                "compose_files": [],
                "services": [],
                "reset_services": [],
            }
        )
    )
    with pytest.raises(ValueError, match="obsolete"):
        launch.load_state("test")


def test_fast_livo2_is_explicitly_selectable():
    spec = launch.build_spec(arguments("--fast-livo2"), "test")
    assert spec["services"][-1] == "fast_livo2"
    assert "fast_livo2" in spec["reset_services"]


def test_detector_is_off_by_default_and_opt_in(monkeypatch):
    monkeypatch.delenv("DETECTOR", raising=False)
    spec = launch.build_spec(arguments("--drift"), "test")
    assert "duck_detector" not in spec["services"]
    assert launch.process_environment(spec)["SWARMDECK_DETECTOR_URL"] == ""

    spec = launch.build_spec(arguments("--drift", "--detector"), "test")
    assert "duck_detector" in spec["services"]
    assert "duck_detector" not in spec["reset_services"]
    assert (
        launch.process_environment(spec)["SWARMDECK_DETECTOR_URL"]
        == "http://duck_detector:8091"
    )


def test_robot_poses_default_to_cslam_and_reach_the_planners(monkeypatch):
    monkeypatch.delenv("ROBOT_POSES", raising=False)
    spec = launch.build_spec(arguments("--drift"), "test")
    assert spec["robot_poses"] == "cslam"
    assert launch.process_environment(spec)["SWARMDECK_ROBOT_POSES"] == "cslam"

    spec = launch.build_spec(
        arguments("--drift", "--robot-poses", "ground_truth"), "test"
    )
    assert launch.process_environment(spec)["SWARMDECK_ROBOT_POSES"] == "ground_truth"
    with pytest.raises(SystemExit):
        arguments("--robot-poses", "odometry")


def test_compose_carries_robot_poses_to_mgg():
    compose = (REPO / "deploy/compose/docker-compose.yml").read_text()
    mgg = compose.split("\n  mgg:\n", 1)[1].split("\n  peer0:", 1)[0]
    assert 'SWARMDECK_ROBOT_POSES: "${SWARMDECK_ROBOT_POSES:-cslam}"' in mgg


def test_host_network_override_is_opt_in(monkeypatch, tmp_path):
    monkeypatch.setattr(launch, "ENV_FILE", tmp_path / "deployment.env")
    monkeypatch.delenv("SWARMDECK_HOST_NETWORK", raising=False)
    hostnet = str(launch.COMPOSE / "docker-compose.hostnet.yml")
    spec = launch.build_spec(arguments("--drift", "--no-build"), "test")
    assert hostnet not in spec["compose_files"]

    (tmp_path / "deployment.env").write_text("SWARMDECK_HOST_NETWORK=1\n")
    spec = launch.build_spec(arguments("--drift", "--no-build"), "test")
    assert spec["compose_files"][-1] == hostnet

    monkeypatch.setenv("SWARMDECK_HOST_NETWORK", "0")
    spec = launch.build_spec(arguments("--drift", "--no-build"), "test")
    assert hostnet not in spec["compose_files"], "the environment wins"


def test_host_network_nginx_matches_the_bridge_config_except_addresses():
    """nginx.hostnet.conf must not drift from nginx.conf: only the listen port,
    the resolver block and the backend addresses may differ."""
    docker = launch.REPO / "deploy" / "docker"
    bridge = (docker / "nginx.conf").read_text()
    hostnet = (docker / "nginx.hostnet.conf").read_text()

    def routes(text):
        lines = [line for line in text.splitlines() if not line.strip().startswith("#")]
        body = "\n".join(line for line in lines if "listen " not in line)
        body = body.replace("    resolver 127.0.0.11 valid=10s ipv6=off;\n", "")
        for name, port in (
            ("agent", 8085),
            ("server", 8080),
            ("mediamtx", 8889),
            ("mediamtx", 8888),
        ):
            body = body.replace(f"http://{name}:{port}", f"http://127.0.0.1:{port}")
        return [line for line in body.splitlines() if line.strip()]

    assert routes(hostnet) == routes(bridge)
    assert "listen 5173;" in hostnet


def test_the_drone_service_starts_only_with_a_drone(tmp_path):
    ground = tmp_path / "ground.yaml"
    ground.write_text("fleet:\n  robot_count: 2\n  robot_prefix: robot_\n")
    spec = launch.build_spec(arguments("--scenario", str(ground), "--drift"), "test")
    assert "drone" not in spec["services"]
    aerial = tmp_path / "aerial.yaml"
    aerial.write_text(
        "fleet:\n  robot_count: 2\n  robot_prefix: robot_\n"
        "  robot_types:\n    robot_1: drone\n"
    )
    spec = launch.build_spec(arguments("--scenario", str(aerial), "--drift"), "test")
    assert "drone" in spec["services"]
    assert "drone" in spec["reset_services"]
    assert "drone:" in Path(spec["compose_files"][-1]).read_text()


def test_the_launcher_knows_every_aerial_platform():
    import sys

    sys.path.insert(0, str(REPO / "swarmdeck_ros/src/swarmdeck_sim/scenario"))
    sys.path.insert(0, str(REPO / "adapters/protocol"))
    from spawn_fleet import ROBOT_PROFILES

    aerial = {name for name, spec in ROBOT_PROFILES.items() if spec.flight is not None}
    assert launch.AERIAL_PLATFORMS == aerial


def test_the_launcher_and_the_simulation_hold_the_same_fleet_size():
    import sys

    sys.path.insert(0, str(REPO / "swarmdeck_ros/src/swarmdeck_sim/scenario"))
    sys.path.insert(0, str(REPO / "adapters/protocol"))
    import spawn_fleet

    assert launch.MAX_SIMULATION_PEERS == spawn_fleet.MAX_FLEET_ROBOTS
    assert len(spawn_fleet.COLORS) == spawn_fleet.MAX_FLEET_ROBOTS
