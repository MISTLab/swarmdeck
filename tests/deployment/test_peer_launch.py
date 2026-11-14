"""Exercise peer camera configuration without requiring a ROS installation."""

import importlib.util
import json
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest
import yaml


def _action(*args, **kwargs):
    return SimpleNamespace(args=args, **kwargs)


def _load(
    monkeypatch, relative="swarmdeck_ros/src/swarmdeck_peer/launch/peer.launch.py"
):
    for name, attributes in {
        "launch": {"LaunchDescription": list},
        "launch.actions": {
            "EmitEvent": _action,
            "RegisterEventHandler": _action,
            "TimerAction": _action,
            "DeclareLaunchArgument": _action,
            "OpaqueFunction": _action,
        },
        "launch.event_handlers": {"OnProcessExit": _action},
        "launch.events": {"Shutdown": _action},
        "launch.substitutions": {
            "LaunchConfiguration": lambda name: SimpleNamespace(
                perform=lambda context: context[name]
            ),
            "PathJoinSubstitution": _action,
        },
        "launch_ros": {},
        "launch_ros.actions": {"Node": _action},
        "launch_ros.substitutions": {"FindPackageShare": _action},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    path = Path(__file__).parents[2] / relative
    spec = importlib.util.spec_from_file_location("peer_launch_under_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_blank_compose_camera_values_use_namespace_defaults(monkeypatch, tmp_path):
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["alpha"]')
    monkeypatch.setenv("SWARMDECK_PEER_INDEX", "0")
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("SWARMDECK_MAP_STORE", str(tmp_path))
    monkeypatch.delenv("SWARMDECK_SIM_RESET_DIR", raising=False)
    # The optional robot compose file renders unset values as empty strings;
    # launch must still derive the robot namespace and its camera defaults.
    monkeypatch.setenv("SWARMDECK_SENSOR_NAMESPACE", "")
    for key in (
        "SWARMDECK_COLOR_TOPIC",
        "SWARMDECK_DEPTH_TOPIC",
        "SWARMDECK_COLOR_INFO_TOPIC",
        "SWARMDECK_COLOR_FRAME_CONVENTION",
    ):
        monkeypatch.setenv(key, "")

    nodes = _load(monkeypatch).generate_launch_description()
    bridge = next(
        node for node in nodes if getattr(node, "name", "") == "onboard_mapper"
    )
    params = bridge.parameters[0]

    assert params["color_topic"] == "/alpha/camera/image"
    assert params["depth_topic"] == "/alpha/camera/depth_image"
    assert params["color_info_topic"] == "/alpha/camera/camera_info"
    assert params["color_frame_convention"] == "optical"


@pytest.mark.parametrize(
    "provider,sim_time,expected_sigma",
    [
        ("simulation", "true", 0.002),
        ("superodometry", "false", 0.10),
        ("fast_livo2", "false", 0.10),
        ("unknown", "false", 0.10),
        # Simulated ROS time alone can also mean a hardware bag replay.
        ("fast_livo2", "true", 0.10),
    ],
)
def test_cslam_translation_gate_is_tighter_only_for_simulation(
    monkeypatch, tmp_path, provider, sim_time, expected_sigma
):
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["alpha"]')
    monkeypatch.setenv("SWARMDECK_PEER_INDEX", "0")
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("SWARMDECK_MAP_STORE", str(tmp_path))
    monkeypatch.delenv("SWARMDECK_SIM_RESET_DIR", raising=False)
    monkeypatch.setenv("SWARMDECK_CAPTURE_PROVIDER", provider)
    monkeypatch.setenv("SWARMDECK_USE_SIM_TIME", sim_time)
    nodes = _load(monkeypatch).generate_launch_description()
    config_dir = Path(__file__).parents[2] / "swarmdeck_ros/src/swarmdeck_cslam/config"
    frontends = [
        node
        for action in nodes
        for node in getattr(action, "actions", [])
        if getattr(node, "package", "") == "cslam"
    ]
    assert len(frontends) == 3
    for node in frontends:
        config, overrides = node.parameters
        frontend = yaml.safe_load((config_dir / Path(config).name).read_text())["/**"][
            "ros__parameters"
        ]["frontend"]
        sigma = overrides.get(
            "frontend.registration_odom_translation_sigma_per_m",
            frontend["registration_odom_translation_sigma_per_m"],
        )
        assert sigma == expected_sigma
        floor = overrides.get("frontend.registration_odom_translation_floor_m", 0.25)
        cap = overrides.get("frontend.registration_odom_max_translation_error_m", 0.0)
        assert floor == (0.2 if provider == "simulation" else 0.25)
        assert cap == (1.0 if provider == "simulation" else 0.0)


def test_each_peer_start_claims_fresh_persisted_run(monkeypatch, tmp_path):
    mission = "6f6afc5c-9a34-4eb4-8243-731629872d25"
    monkeypatch.setenv("SWARMDECK_MISSION_ID", mission)
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["alpha"]')
    monkeypatch.setenv("SWARMDECK_PEER_INDEX", "0")
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("SWARMDECK_MAP_STORE", str(tmp_path / "maps"))
    reset = tmp_path / "reset"
    monkeypatch.setenv("SWARMDECK_SIM_RESET_DIR", str(reset))
    module = _load(monkeypatch)

    def start():
        nodes = module.generate_launch_description()
        return next(
            node for node in nodes if getattr(node, "name", "") == "onboard_mapper"
        ).parameters[0]

    first, second = start(), start()
    assert first["map_epoch"] == 0
    assert second["map_epoch"] == 1
    assert first["run_id"] != second["run_id"]
    request = reset / "robots" / "alpha" / "request.json"
    request.parent.mkdir(parents=True)
    request.write_text(
        json.dumps({"mission_id": mission, "robot_id": "alpha", "map_epoch": 7})
    )
    third = start()
    assert third["map_epoch"] == 7
    assert third["mission_id"] == first["mission_id"] == mission
    assert third["run_id"] not in {first["run_id"], second["run_id"]}
    # Replaying an earlier reset request cannot make a crashed frontend reuse
    # its keyframe namespace.
    assert start()["map_epoch"] == 8


def test_launch_checkpoints_the_previous_runs_geometry_wal(monkeypatch, tmp_path):
    # claim_map_epoch points `geometry` at a new, empty run directory, so the
    # checkpoint only reaches the previous run's WAL when it runs first.
    import sqlite3

    mission = "6f6afc5c-9a34-4eb4-8243-731629872d25"
    maps = tmp_path / "maps"
    monkeypatch.setenv("SWARMDECK_MISSION_ID", mission)
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["alpha"]')
    monkeypatch.setenv("SWARMDECK_PEER_INDEX", "0")
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("SWARMDECK_MAP_STORE", str(maps))
    monkeypatch.delenv("SWARMDECK_SIM_RESET_DIR", raising=False)
    module = _load(monkeypatch)

    # A first launch has no geometry link yet; the checkpoint skips it.
    module.generate_launch_description()
    database = maps / mission / "alpha" / "geometry" / "mapping.sqlite3"
    previous_wal = database.resolve().with_name("mapping.sqlite3-wal")
    # The previous run's writer is still open, as a crashed peer leaves it:
    # closing the last connection would checkpoint the WAL by itself.
    writer = sqlite3.connect(database)
    try:
        writer.execute("PRAGMA journal_mode=WAL")
        writer.execute("CREATE TABLE t (v INTEGER)")
        writer.executemany("INSERT INTO t VALUES (?)", ((i,) for i in range(1000)))
        writer.commit()
        assert previous_wal.stat().st_size > 0

        module.generate_launch_description()

        assert previous_wal.stat().st_size == 0
        assert database.resolve().parent != previous_wal.parent
    finally:
        writer.close()


@pytest.mark.parametrize(
    "provider,override,spacing,in_between",
    [
        ("simulation", None, 0.5, 10),
        ("simulation", "0.25", 0.25, 20),
        ("simulation", "0.75", 0.75, 7),
        ("fast_livo2", None, 0.25, 20),
        ("fast_livo2", "0.5", 0.25, 20),
    ],
)
def test_simulation_keyframe_spacing_preserves_five_metre_intra_window(
    monkeypatch, tmp_path, provider, override, spacing, in_between
):
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["alpha"]')
    monkeypatch.setenv("SWARMDECK_PEER_INDEX", "0")
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("SWARMDECK_MAP_STORE", str(tmp_path))
    monkeypatch.setenv("SWARMDECK_CAPTURE_PROVIDER", provider)
    monkeypatch.setenv("SWARMDECK_USE_SIM_TIME", "true")
    monkeypatch.delenv("SWARMDECK_SIM_RESET_DIR", raising=False)
    if override is None:
        monkeypatch.delenv("SWARMDECK_CSLAM_KEYFRAME_SPACING_M", raising=False)
    else:
        monkeypatch.setenv("SWARMDECK_CSLAM_KEYFRAME_SPACING_M", override)
    nodes = _load(monkeypatch).generate_launch_description()
    config_dir = Path(__file__).parents[2] / "swarmdeck_ros/src/swarmdeck_cslam/config"
    cslam = [
        node
        for action in nodes
        for node in getattr(action, "actions", [])
        if getattr(node, "package", "") == "cslam"
    ]
    assert len(cslam) == 3
    for node in cslam:
        config, overrides = node.parameters
        frontend = yaml.safe_load((config_dir / Path(config).name).read_text())["/**"][
            "ros__parameters"
        ]["frontend"]
        assert (
            overrides.get(
                "frontend.keyframe_generation_ratio_distance",
                frontend["keyframe_generation_ratio_distance"],
            )
            == spacing
        )
        assert (
            overrides.get(
                "frontend.intra_loop_min_inbetween_keyframes",
                frontend["intra_loop_min_inbetween_keyframes"],
            )
            == in_between
        )
        assert overrides["frontend.keyframe_odom_min_subscribers"] == 3
        assert overrides["frontend.keyframe_pointcloud_min_subscribers"] == 2


def test_spacing_override_is_passed_to_every_compose_peer():
    root = Path(__file__).parents[2]
    services = yaml.safe_load((root / "deploy/compose/docker-compose.yml").read_text())[
        "services"
    ]
    for name in ("peer0", "peer1", "peer2", "peer3", "peer4", "peer5"):
        assert (
            services[name]["environment"]["SWARMDECK_CSLAM_KEYFRAME_SPACING_M"]
            == "${SWARMDECK_CSLAM_KEYFRAME_SPACING_M:-0.5}"
        )


@pytest.mark.parametrize("value", ["0", "-1", "nan", "inf"])
def test_simulation_spacing_rejects_invalid_values(monkeypatch, value):
    monkeypatch.setenv("SWARMDECK_CSLAM_KEYFRAME_SPACING_M", value)
    module = _load(monkeypatch)
    with pytest.raises(ValueError, match="finite and positive"):
        module.simulation_keyframe_overrides("simulation")
    assert module.simulation_keyframe_overrides("fast_livo2") == {}


@pytest.mark.parametrize("platform,requested", [("bunker", "false"), ("drone", "true")])
def test_disabled_depth_launch_ignores_invalid_numeric_environment(
    monkeypatch, tmp_path, platform, requested
):
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", '["alpha"]')
    monkeypatch.setenv("SWARMDECK_PEER_INDEX", "0")
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("SWARMDECK_MAP_STORE", str(tmp_path))
    monkeypatch.setenv("SWARMDECK_PEER_PLATFORMS", json.dumps({"alpha": platform}))
    monkeypatch.setenv("SWARMDECK_DEPTH_ENABLED", requested)
    monkeypatch.setenv("SWARMDECK_DEPTH_STRIDE", "invalid-but-disabled")
    nodes = _load(monkeypatch).generate_launch_description()
    bridge = next(
        node for node in nodes if getattr(node, "name", "") == "onboard_mapper"
    )
    assert bridge.parameters[0]["depth_stride"] == 8
