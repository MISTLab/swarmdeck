"""Simulation-only injection and measured, not inferred, closure effects."""

import copy
import json
import math

import pytest

from autonomy.cslam_injection import build_injected_closure, inject_once
from tools.exploration_score import closure_experiment


def manifest():
    baseline = dict(
        robot0_id=0,
        robot0_keyframe_id=10,
        robot1_id=1,
        robot1_keyframe_id=20,
        success=True,
        mission_id="12345678-1234-4234-8234-567812345678",
        publisher_robot_id=0,
        map_epoch=2,
        robot_map_epochs=[2, 3],
        stamp_ns=100,
        transform=dict(
            translation=dict(x=1.0, y=2.0, z=3.0),
            rotation=dict(x=0.0, y=0.0, z=0.0, w=1.0),
        ),
    )
    return dict(
        experiment_id="phase0-1",
        capture_provider="simulation",
        mission_id="12345678-1234-4234-8234-567812345678",
        robot_map_epochs=[2, 3],
        baseline=baseline,
        translation_error_m=[10, 0, 0],
        yaw_error_rad=math.pi / 9,
    )


def runtime():
    return dict(
        capture_provider="simulation",
        use_sim_time=True,
        mesh_topics=True,
        mission_id="12345678-1234-4234-8234-567812345678",
        robot_map_epochs=[2, 3],
        publisher_robot_id=0,
        existing_closures=[],
        registration_ns=10_000_000_000,
    )


@pytest.mark.parametrize(
    "key,value",
    [
        ("capture_provider", "hardware"),
        ("robot_map_epochs", [2, 4]),
        ("mission_id", "old"),
        ("mesh_topics", False),
        ("use_sim_time", False),
        ("publisher_robot_id", 1),
    ],
)
def test_injection_requires_simulation_and_matching_epoch(tmp_path, key, value):
    state = runtime()
    state[key] = value
    published = []
    with pytest.raises(ValueError):
        inject_once(
            manifest(),
            state,
            lambda *a: published.append(a),
            tmp_path,
            simulation=True,
            confirmation="phase0-1",
        )
    assert not published
    assert not list(tmp_path.iterdir())


def test_injection_uses_mesh_and_is_idempotent(tmp_path):
    published = []
    for _ in range(2):
        inject_once(
            manifest(),
            runtime(),
            lambda *a: published.append(a),
            tmp_path,
            simulation=True,
            confirmation="phase0-1",
        )
    assert len(published) == 1
    topic, message = published[0]
    assert topic == "/swarmdeck/mesh/tx/robot_0/cslam_inter_robot_loop_closure"
    assert message["stamp_ns"] == runtime()["registration_ns"]
    assert message["robot0_keyframe_id"] == 10
    assert message["transform"]["translation"] == dict(x=11, y=2, z=3)
    assert message["transform"]["rotation"]["z"] == pytest.approx(
        math.sin(math.pi / 18)
    )


def test_build_is_pure_and_fresh():
    baseline = manifest()["baseline"]
    original = copy.deepcopy(baseline)
    a = build_injected_closure(
        baseline, (10, 0, 0), math.pi / 9, "a", registration_ns=10_000_000_000
    )
    b = build_injected_closure(
        baseline, (10, 0, 0), math.pi / 9, "b", registration_ns=10_000_000_001
    )
    assert a["stamp_ns"] != b["stamp_ns"]
    assert baseline == original


@pytest.mark.parametrize(
    "simulation,confirmation", [(False, "phase0-1"), (True, "wrong")]
)
def test_explicit_confirmation_required(tmp_path, simulation, confirmation):
    with pytest.raises(ValueError):
        inject_once(
            manifest(),
            runtime(),
            lambda *a: pytest.fail("published"),
            tmp_path,
            simulation=simulation,
            confirmation=confirmation,
        )


def evidence(tmp_path):
    m = manifest()
    (tmp_path / "injection.json").write_text(json.dumps(m))
    receipt = dict(
        experiment_id="phase0-1",
        mission_id="12345678-1234-4234-8234-567812345678",
        robot_map_epochs=[2, 3],
        stamp_ns=200,
        sim_s=10.0,
        solution_order=[5, 0],
        evidence="mesh_rx",
        recipient="robot_0",
    )
    (tmp_path / "injection-receipt.json").write_text(json.dumps(receipt))
    from autonomy.cslam_closures import closure_id

    record = dict(
        id=closure_id(
            "12345678-1234-4234-8234-567812345678", [0, 10], [1, 20], 200, [7, 0]
        ),
        mission_id="12345678-1234-4234-8234-567812345678",
        **{"from": [0, 10], "to": [1, 20]},
        registration_stamp_ns=200,
        solution_order=[7, 0],
        sim_s=12.0,
        gate_decision="refused",
        gnc_weight=None,
        trusted_weight=None,
        status="rejected_gate",
        adoption_status="rejected",
    )
    folder = tmp_path / "closure_records"
    folder.mkdir()
    (folder / "solve.json").write_text(
        json.dumps(
            dict(
                mission_id="12345678-1234-4234-8234-567812345678",
                robot_map_epochs=[2, 3],
                records=[record],
            )
        )
    )
    earlier = {**record, "id": "unrelated", "solution_order": [6, 0], "sim_s": 11.0}
    (folder / "earlier.json").write_text(
        json.dumps(
            dict(mission_id=m["mission_id"], robot_map_epochs=[2, 3], records=[earlier])
        )
    )
    return m


def test_closure_experiment_latency_and_map_effect(tmp_path):
    evidence(tmp_path)
    score = closure_experiment(tmp_path)
    assert score["latency_s"] == 2.0
    assert score["latency_solver_rounds"] == 2
    assert score["rejected"] is True
    assert score["gnc_weight"] is None
    assert score["robots"]["robot_0"]["max_displacement_m"] is None
    assert score["robots"]["robot_0"]["landmark_count"] is None
    assert score["robots"]["robot_0"]["reason"]
    assert score["complete"] is False


def test_tx_without_receipt_is_not_delivery(tmp_path):
    evidence(tmp_path)
    (tmp_path / "injection-receipt.json").unlink()
    score = closure_experiment(tmp_path)
    assert score["delivered_sim_s"] is None
    assert score["latency_s"] is None
    assert score["rejected"] is None
    assert score["reason"] == "missing_delivery_receipt"


def test_missing_decision_is_unknown(tmp_path):
    evidence(tmp_path)
    (tmp_path / "closure_records" / "solve.json").unlink()
    score = closure_experiment(tmp_path)
    assert score["rejected"] is None
    assert score["decision_sim_s"] is None
    assert score["reason"] == "no_rejection_within_60s"


def test_no_manifest_is_unknown(tmp_path):
    score = closure_experiment(tmp_path)
    assert not score["complete"]
    assert score["reason"] == "missing_injection_manifest"


def map_snapshots(run, manifest, *, post=True):
    import gzip
    import hashlib
    from autonomy.map_epochs import robot_run_id

    identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    (run / "start.json").write_text(
        json.dumps(
            dict(
                robots=["robot_0", "robot_1"],
                world_from_navigation={
                    "robot_0": [0, 0, 0, 0],
                    "robot_1": [0, 0, 0, 0],
                },
            )
        )
    )
    for number, stamp in enumerate([9.0, 72.0] if post else [9.0]):
        folder = run / "snapshots" / f"{number:04d}"
        folder.mkdir(parents=True)
        (folder / "clock.json").write_text(json.dumps(dict(sim_s=stamp)))
        (folder / "fleet.json").write_text(
            json.dumps(
                dict(
                    robots=[
                        dict(
                            robot_id=f"robot_{i}",
                            live_mapping=dict(
                                component_id="c", T_component_navigation=identity
                            ),
                        )
                        for i in range(2)
                    ]
                )
            )
        )
        for i in range(2):
            robot = f"robot_{i}"
            root = folder / robot
            root.mkdir()
            placement = copy.deepcopy(identity)
            placement[0][3] = number * (i + 1) * 3
            placement[1][3] = number * (i + 1) * 4
            source = dict(
                snapshot_id=f"snap-{number}",
                manifests=[
                    dict(
                        graph_revision=dict(component_id="c"),
                        submaps=[
                            dict(
                                submap_id=dict(
                                    robot_id=robot,
                                    seq=0,
                                    session_id=robot_run_id(
                                        manifest["mission_id"],
                                        robot,
                                        manifest["robot_map_epochs"][i],
                                    ),
                                ),
                                T_component_submap=placement,
                                chunks=[],
                            )
                        ],
                    )
                ],
            )
            raw = json.dumps(source).encode()
            (root / "source.json.gz").write_bytes(gzip.compress(raw))
            (root / "index.json").write_text(
                json.dumps(
                    dict(
                        source_snapshot_id=source["snapshot_id"],
                        source_sha256=hashlib.sha256(raw).hexdigest(),
                    )
                )
            )


def test_closure_experiment_measures_stable_landmarks(tmp_path):
    m = evidence(tmp_path)
    map_snapshots(tmp_path, m)
    score = closure_experiment(tmp_path)
    for i, displacement in enumerate([5.0, 10.0]):
        robot = score["robots"][f"robot_{i}"]
        assert robot["max_displacement_m"] == displacement
        assert robot["rms_displacement_m"] == displacement
        assert robot["landmark_count"] == 1
        assert robot["complete"]
        assert robot["adoption"] is None
        assert robot["adoption_reason"] == "missing_per_robot_adoption"


def test_first_link_effect_does_not_claim_rejection(tmp_path):
    m = evidence(tmp_path)
    map_snapshots(tmp_path, m)
    path = tmp_path / "closure_records" / "solve.json"
    archive = json.loads(path.read_text())
    archive["records"][0].update(
        status="accepted", gate_decision="first_link", gnc_weight=1.0
    )
    path.write_text(json.dumps(archive))
    score = closure_experiment(tmp_path)
    assert score["rejected"] is None
    assert score["latency_s"] is None
    assert score["gate_decision"] == "first_link"
    assert score["robots"]["robot_1"]["max_displacement_m"] == 10.0
    assert score["reason"] == "no_rejection_within_60s"


def test_missing_post_map_never_becomes_zero(tmp_path):
    m = evidence(tmp_path)
    map_snapshots(tmp_path, m, post=False)
    score = closure_experiment(tmp_path)
    assert score["robots"]["robot_0"]["max_displacement_m"] is None
    assert score["robots"]["robot_0"]["reason"] == "missing_pre_or_post_injection_map"
    assert not score["complete"]


@pytest.mark.parametrize(
    "mutation", ["registration", "mission", "epoch", "late", "unknown_stamp"]
)
def test_unrelated_or_late_decision_cannot_certify_rejection(tmp_path, mutation):
    evidence(tmp_path)
    path = tmp_path / "closure_records" / "solve.json"
    archive = json.loads(path.read_text())
    record = archive["records"][0]
    if mutation == "registration":
        record["id"] = "another-registration"
    elif mutation == "mission":
        archive["mission_id"] = "other"
    elif mutation == "epoch":
        archive["robot_map_epochs"] = [2, 4]
    else:
        record["sim_s"] = 71 if mutation == "late" else None
    path.write_text(json.dumps(archive))
    assert closure_experiment(tmp_path)["rejected"] is None


def test_missing_solver_round_is_not_clock_subtraction(tmp_path):
    evidence(tmp_path)
    (tmp_path / "closure_records" / "earlier.json").unlink()
    score = closure_experiment(tmp_path)
    assert score["latency_solver_rounds"] is None
    assert score["reasons"]["latency_solver_rounds"]


def test_corrupt_landmark_source_is_rejected(tmp_path):
    m = evidence(tmp_path)
    map_snapshots(tmp_path, m)
    root = tmp_path / "snapshots" / "0001" / "robot_0"
    index = json.loads((root / "index.json").read_text())
    index["source_sha256"] = "0" * 64
    (root / "index.json").write_text(json.dumps(index))
    with pytest.raises(ValueError, match="hash"):
        closure_experiment(tmp_path)


def test_failed_publish_remains_claimed(tmp_path):
    def failure(*args):
        raise RuntimeError("publication failed")

    with pytest.raises(RuntimeError):
        inject_once(
            manifest(),
            runtime(),
            failure,
            tmp_path,
            simulation=True,
            confirmation="phase0-1",
        )
    assert (
        inject_once(
            manifest(),
            runtime(),
            lambda *a: pytest.fail("replayed"),
            tmp_path,
            simulation=True,
            confirmation="phase0-1",
        )
        is None
    )


def test_cli_help_without_ros():
    import subprocess
    import sys

    result = subprocess.run(
        [sys.executable, "-m", "autonomy.cslam_injection", "--help"],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0
    assert "--confirm-injection" in result.stdout


def test_phase0_image_pins_agree():
    import re
    from pathlib import Path

    root = Path(__file__).resolve().parents[2]
    pins = [
        re.search(
            r"ARG MGG_REV=([0-9a-f]{40})",
            (root / "deploy" / "docker" / f"Dockerfile.{image}").read_text(),
        )[1]
        for image in ("mgg", "sim", "robot-ros2")
    ]
    # One MGG revision for the three images that build its messages; the
    # value itself is the integration pin (docs/operations/current-stack.md).
    assert len(set(pins)) == 1


def test_receipt_and_decisions_loaded_from_peer_archive(tmp_path):
    import io
    import tarfile

    m = evidence(tmp_path)
    map_snapshots(tmp_path, m)
    with tarfile.open(tmp_path / "peer_maps-m.tgz", "w:gz") as tar:
        receipt = tmp_path / "injection-receipt.json"
        raw = receipt.read_bytes()
        info = tarfile.TarInfo(f'{m["mission_id"]}/robot_0/injection_receipts/id.json')
        info.size = len(raw)
        tar.addfile(info, io.BytesIO(raw))
        receipt.unlink()
        for path in (tmp_path / "closure_records").glob("*.json"):
            for robot in ("robot_0", "robot_1"):
                raw = path.read_bytes()
                info = tarfile.TarInfo(
                    f'{m["mission_id"]}/{robot}/closure_records/run/{path.name}'
                )
                info.size = len(raw)
                tar.addfile(info, io.BytesIO(raw))
            path.unlink()
    score = closure_experiment(tmp_path)
    assert score["latency_s"] == 2
    assert score["complete"]
    assert score["robots"]["robot_0"]["adoption"] == "rejected"
    assert score["robots"]["robot_1"]["adoption"] == "rejected"


def test_live_runtime_checks_running_peer_not_manifest(monkeypatch, tmp_path):
    import sys
    from types import ModuleType, SimpleNamespace as NS
    from autonomy.cslam_injection import _live_runtime

    modules = {
        name: ModuleType(name)
        for name in ("rclpy", "rclpy.parameter", "rcl_interfaces", "rcl_interfaces.srv")
    }
    modules["rclpy"].spin_until_future_complete = lambda *a, **k: None
    modules["rclpy.parameter"].parameter_value_to_python = lambda value: value
    modules["rcl_interfaces.srv"].GetParameters = NS(Request=NS)
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    m = manifest()
    params = ["simulation", True, True, m["mission_id"], 2]
    client = NS(
        wait_for_service=lambda **kw: True,
        call_async=lambda request: NS(
            done=lambda: True, result=lambda: NS(values=params)
        ),
    )
    node = NS(
        create_client=lambda service, name: client, destroy_client=lambda client: None
    )
    env = dict(
        SWARMDECK_PEER_INDEX="0",
        SWARMDECK_PEER_NAMES='["robot_0", "robot_1"]',
        SWARMDECK_CAPTURE_PROVIDER="simulation",
        SWARMDECK_USE_SIM_TIME="true",
        SWARMDECK_EXPLORATION_ARCHITECTURE="v2",
        SWARMDECK_MISSION_ID=m["mission_id"],
        SWARMDECK_MAP_STORE=str(tmp_path),
    )
    root = tmp_path / m["mission_id"] / "robot_0"
    root.mkdir(parents=True)
    epoch = root / "peer-epochs.lidar.json"
    epoch.write_text(
        json.dumps(
            dict(mission_id=m["mission_id"], robot_id=0, robot_map_epochs=[2, 3])
        )
    )
    expected = runtime()
    del expected["existing_closures"]
    del expected["registration_ns"]
    assert _live_runtime(node, env) == (expected, root)
    params[0] = "hardware"
    state, _ = _live_runtime(node, env)
    with pytest.raises(ValueError):
        inject_once(
            m,
            state,
            lambda *a: pytest.fail("published"),
            root / "claims",
            simulation=True,
            confirmation=m["experiment_id"],
        )
    params[0] = "simulation"
    params[4] = 3
    with pytest.raises(ValueError, match="epoch"):
        _live_runtime(node, env)
    params[4] = 2
    env["SWARMDECK_CAPTURE_PROVIDER"] = "hardware"
    with pytest.raises(ValueError, match="environment/config"):
        _live_runtime(node, env)


@pytest.mark.parametrize(
    "image",
    ["swarmdeck-mgg-phase0", "swarmdeck-sim-phase0", "swarmdeck-robot-ros2-phase0"],
)
def test_phase0_pinned_image_smoke(image):
    """Deferred until the merged MGG pin and sibling C7a packaging are integrated."""
    import os
    import subprocess

    if os.environ.get("PHASE0_PINNED_IMAGE_SMOKE") != "1":
        pytest.skip("deferred to integration: merged MGG pin and sibling C7a packaging")
    imports = ["adapters.drone_config", "adapters.exploration_architecture"]
    if image != "swarmdeck-mgg-phase0":
        imports.append("adapters.peer_coordination")
    script = (
        "set -e; source /opt/ros/$ROS_DISTRO/setup.bash; "
        "for setup in /opt/mgg/ros2/install/setup.bash "
        "/app/swarmdeck_ros/install/setup.bash /opt/swarmdeck-mgg-msgs/setup.bash; "
        'do if test -f "$setup"; then source "$setup"; fi; done; '
        'PYTHONPATH=/app:$PYTHONPATH python3 -c "'
        f"import {', '.join(imports)}; "
        'from mgg_msgs.msg import ExecutionPathMode"'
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
            image,
            "-lc",
            script,
        ],
        check=True,
        timeout=60,
    )


def test_receipt_without_sim_time_is_unknown(tmp_path):
    evidence(tmp_path)
    path = tmp_path / "injection-receipt.json"
    receipt = json.loads(path.read_text())
    receipt["sim_s"] = None
    path.write_text(json.dumps(receipt))
    score = closure_experiment(tmp_path)
    assert score["delivered_sim_s"] is None
    assert score["reason"] == "missing_delivery_sim_time"


def test_round_latency_can_use_archived_pre_delivery_order(tmp_path):
    evidence(tmp_path)
    path = tmp_path / "injection-receipt.json"
    receipt = json.loads(path.read_text())
    receipt["solution_order"] = None
    path.write_text(json.dumps(receipt))
    root = tmp_path / "closure_records"
    prior = json.loads((root / "earlier.json").read_text())
    prior["records"][0].update(solution_order=[5, 0], sim_s=9.0)
    (root / "before.json").write_text(json.dumps(prior))
    assert closure_experiment(tmp_path)["latency_solver_rounds"] == 2


def test_score_run_contains_closure_experiment(tmp_path):
    from tools.exploration_score import score_run

    assert (
        score_run(tmp_path)["closure_experiment"]["reason"]
        == "missing_injection_manifest"
    )


@pytest.mark.parametrize(
    "error,yaw", [([float("nan"), 0, 0], 0), ([0, 0, 0], float("inf"))]
)
def test_nonfinite_injection_never_claims_or_publishes(tmp_path, error, yaw):
    m = manifest()
    m.update(translation_error_m=error, yaw_error_rad=yaw)
    with pytest.raises(ValueError, match="nonfinite"):
        inject_once(
            m,
            runtime(),
            lambda *a: pytest.fail("published"),
            tmp_path,
            simulation=True,
            confirmation=m["experiment_id"],
        )
    assert not list(tmp_path.iterdir())


def test_tx_marked_receipt_is_not_delivery(tmp_path):
    evidence(tmp_path)
    path = tmp_path / "injection-receipt.json"
    receipt = json.loads(path.read_text())
    receipt["evidence"] = "tx"
    path.write_text(json.dumps(receipt))
    score = closure_experiment(tmp_path)
    assert score["delivered_sim_s"] is None
    assert score["reason"] == "missing_delivery_receipt"


@pytest.mark.parametrize("known", [None, [[[0, 10], [1, 20]]], [[[1, 20], [0, 10]]]])
def test_injection_refuses_existing_pair_or_missing_graph_evidence(tmp_path, known):
    state = {**runtime(), "existing_closures": known}
    with pytest.raises(
        ValueError,
        match="closure evidence unavailable|endpoint pair already has a closure",
    ):
        inject_once(
            manifest(),
            state,
            lambda *a: pytest.fail("published existing pair"),
            tmp_path,
            simulation=True,
            confirmation="phase0-1",
        )
    assert not list(tmp_path.iterdir())


def test_current_epoch_archive_supplies_known_pairs(tmp_path):
    from autonomy.cslam_injection import archived_closure_pairs

    with pytest.raises(ValueError, match="closure evidence unavailable"):
        archived_closure_pairs(tmp_path, runtime())
    evidence(tmp_path)
    assert archived_closure_pairs(tmp_path, runtime()) == {((0, 10), (1, 20))}
    state = {**runtime(), "robot_map_epochs": [2, 4]}
    with pytest.raises(ValueError, match="closure evidence unavailable"):
        archived_closure_pairs(tmp_path, state)


def test_same_pair_receipt_without_injected_decision_is_unknown(tmp_path):
    from autonomy.cslam_closures import closure_id

    m = evidence(tmp_path)
    path = tmp_path / "closure_records" / "solve.json"
    archive = json.loads(path.read_text())
    # Preprocessing retained only the original pair's registration, not the
    # injected stamp. Its decision must never be borrowed by the experiment.
    record = archive["records"][0]
    record["id"] = closure_id(
        m["mission_id"],
        record["from"],
        record["to"],
        m["baseline"]["stamp_ns"],
        record["solution_order"],
    )
    path.write_text(json.dumps(archive))
    score = closure_experiment(tmp_path)
    assert score["delivered_sim_s"] == 10
    assert score["decision_sim_s"] is None
    assert score["rejected"] is None


def test_closure_experiment_normalizes_higher_index_sender(tmp_path):
    m = evidence(tmp_path)
    m["baseline"].update(
        robot0_id=1,
        robot0_keyframe_id=20,
        robot1_id=0,
        robot1_keyframe_id=10,
        publisher_robot_id=1,
        map_epoch=3,
    )
    (tmp_path / "injection.json").write_text(json.dumps(m))
    receipt_path = tmp_path / "injection-receipt.json"
    receipt = json.loads(receipt_path.read_text())
    receipt["recipient"] = "robot_1"
    receipt_path.write_text(json.dumps(receipt))
    records = tmp_path / "closure_records"
    (records / "robot_1").mkdir()
    (records / "solve.json").replace(records / "robot_1" / "solve.json")
    score = closure_experiment(tmp_path)
    assert score["rejected"] is True
    assert score["latency_s"] == 2.0
    assert score["decision_sim_s"] == 12.0
    assert score["robots"]["robot_1"]["adoption"] == "rejected"


def test_build_uses_supplied_simulation_registration_time():
    result = build_injected_closure(
        manifest()["baseline"],
        (10, 0, 0),
        0,
        "sim-clock",
        registration_ns=10_000_000_000,
    )
    assert result["stamp_ns"] == 10_000_000_000
    # A genuinely later simulated registration must still sort later in the gate.
    assert result["stamp_ns"] < 11_000_000_000


def test_build_requires_registration_time():
    with pytest.raises(ValueError, match="registration_ns"):
        build_injected_closure(manifest()["baseline"], (10, 0, 0), 0, "missing-clock")


@pytest.mark.parametrize("registration_ns", [None, 0, -1, True, 10.5, "10"])
def test_injection_refuses_invalid_registration_clock_before_claim(
    tmp_path, registration_ns
):
    state = {**runtime(), "registration_ns": registration_ns}
    with pytest.raises(ValueError, match="registration_ns"):
        inject_once(
            manifest(),
            state,
            lambda *a: pytest.fail("published without sim clock"),
            tmp_path,
            simulation=True,
            confirmation="phase0-1",
        )
    assert not list(tmp_path.iterdir())


def test_build_keeps_registration_newer_than_baseline():
    result = build_injected_closure(
        manifest()["baseline"], (0, 0, 0), 0, "same-tick", registration_ns=100
    )
    assert result["stamp_ns"] == 101


def test_receipt_matches_endpoints_as_well_as_simulation_stamp():
    from types import SimpleNamespace
    from autonomy.cslam_injection import matches_injected_closure

    wire = {**manifest()["baseline"], "stamp_ns": 10_000_000_000}
    assert matches_injected_closure(SimpleNamespace(**wire), wire)
    for field in (
        "robot0_id",
        "robot0_keyframe_id",
        "robot1_id",
        "robot1_keyframe_id",
        "stamp_ns",
    ):
        other = SimpleNamespace(**{**wire, field: wire[field] + 1})
        assert not matches_injected_closure(other, wire)
    assert not matches_injected_closure(SimpleNamespace(**wire), None)


@pytest.mark.parametrize(
    "image",
    ["swarmdeck-mgg-phase0", "swarmdeck-sim-phase0", "swarmdeck-robot-ros2-phase0"],
)
def test_pinned_smoke_imports_only_image_modules(monkeypatch, image):
    import subprocess

    monkeypatch.setenv("PHASE0_PINNED_IMAGE_SMOKE", "1")
    commands = []
    monkeypatch.setattr(
        subprocess, "run", lambda command, **kw: commands.append(command)
    )
    test_phase0_pinned_image_smoke(image)
    (command,) = commands
    assert command[command.index("--network") + 1] == "none"
    assert "adapters.drone_config" in command[-1]
    assert "adapters.exploration_architecture" in command[-1]
    assert ("adapters.peer_coordination" in command[-1]) == (
        image != "swarmdeck-mgg-phase0"
    )
