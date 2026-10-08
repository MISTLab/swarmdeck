"""Acceptance must not turn missing evidence or fleet averages into a pass."""

import copy
import json

import pytest

from tools.phase1a_acceptance import GROUND, METRICS, PLATFORMS, check_phase1a, main


@pytest.fixture
def evidence():
    def metric(value):
        return {"value": value, "source": "measured", "complete": True}

    scores = []
    for i in range(3):
        scores.append(
            {
                "complete": True,
                "evidence_mode": "trial",
                "_run": {
                    "name": f"run-{i}",
                    "start": {
                        "sim_s": 10,
                        "exploration_architecture": "v2",
                        "robots": [*GROUND, "robot_4"],
                        "drones": ["robot_4"],
                        "parameters": {
                            "SWARMDECK_CONFIG": "/app/configs/5robot_subt_drone_v2.yaml"
                        },
                    },
                    "end": {"sim_s": 910},
                    "commands": [
                        {"sim_s": 10, "command": {"type": "start_explore"}},
                        {"sim_s": 910, "command": {"type": "stop_explore"}},
                    ],
                },
                "robots": {
                    r: {
                        "sessions": {
                            "s": {
                                **{k: metric(high) for k, (_, high) in METRICS.items()},
                                "median_path_length_m": metric(0.5),
                            }
                        }
                    }
                    for r in GROUND
                },
            }
        )
    host = {
        "orin": True,
        "complete": True,
        "machine": "aarch64",
        "board": "NVIDIA Jetson Orin",
    }
    replays = [
        {
            "manifest": {
                "run": "run-0",
                "robot": r,
                "robot_type": "ground",
                "architecture": "v2",
            },
            "host": host.copy(),
            "qualified": True,
            "components": {
                "local": {
                    "qualified": True,
                    "status": "measured",
                    "complete": True,
                    "failures": 0,
                    "repetitions": 30,
                    "count": 60,
                    "p95_ms": 300,
                    "scenarios": [
                        {"tag": t, "repetitions": 30, "count": 30, "p95_ms": 300}
                        for t in ("cold", "steady")
                    ],
                }
            },
        }
        for r in GROUND
    ]
    qualification = {
        "platforms": {
            p: {
                "controller": {
                    "host": host.copy(),
                    "plugin": "nav2_mppi_controller::MPPIController",
                    "rate_hz": 20,
                    "missed_rate_warnings": 0,
                    "failures": 0,
                    "mean_cpu_percent": 60,
                    "p95_cpu_percent": 100,
                    "evidence": "controller.csv",
                },
                "braking": {
                    d: {
                        "tested_speed_mps": speed,
                        "deceleration_mps2": 0.2,
                        "latency_s": 0.2,
                        "measured_stop_m": 0.01,
                        "bound_m": speed**2 / 0.4 + speed * 0.2 + 0.05,
                        "overshoot": False,
                        "evidence": "braking.csv",
                    }
                    for d, speed in zip(("forward", "reverse"), limits)
                },
            }
            for p, limits in PLATFORMS.items()
        }
    }
    return scores, replays, qualification


def test_phase1a_requires_complete_evidence(evidence):
    scores, replays, qualification = evidence
    assert check_phase1a(*evidence)["accepted"]
    assert not check_phase1a(scores, replays[:-1], qualification)["accepted"]
    metrics = scores[2]["robots"]["robot_3"]["sessions"]["s"]
    metrics["no_path_ratio"]["value"] = None
    assert not check_phase1a(*evidence)["accepted"]
    metrics["no_path_ratio"]["value"] = 0.05
    metrics["planner_tilt_count"]["value"] = 1
    assert not check_phase1a(*evidence)["accepted"]


@pytest.mark.parametrize(
    "name,value",
    [
        ("no_path_ratio", 0.05001),
        ("long_route_success", 0.7999),
        ("stops_per_100m", 2.001),
        ("planner_tilt_count", 1),
        ("no_path_ratio", float("nan")),
        ("no_path_ratio", True),
        ("long_route_success", 1.1),
        ("planner_tilt_count", -1),
    ],
)
def test_each_robot_and_run_must_pass(evidence, name, value):
    evidence[0][1]["robots"]["robot_2"]["sessions"]["s"][name]["value"] = value
    assert not check_phase1a(*evidence)["accepted"]


@pytest.mark.parametrize("field,value", [("complete", False), ("source", "proxy")])
def test_partial_or_proxy_metric_never_qualifies(evidence, field, value):
    evidence[0][0]["robots"]["robot_0"]["sessions"]["s"]["no_path_ratio"][field] = value
    assert not check_phase1a(*evidence)["accepted"]


def test_no_median_length_threshold(evidence):
    result = check_phase1a(*evidence)
    assert result["accepted"]
    assert result["path_length_diagnostics"][0]["median_path_length_m"]["value"] == 0.5


@pytest.mark.parametrize(
    "change",
    [
        "duplicate",
        "short",
        "teleop",
        "missing_audit",
        "legacy",
        "missing_robot",
        "missing_session",
    ],
)
def test_run_context_is_required(evidence, change):
    score = evidence[0][1]
    context = score["_run"]
    if change == "duplicate":
        context["name"] = "run-0"
    elif change == "short":
        context["end"]["sim_s"] = 909
    elif change == "teleop":
        context["commands"].append(
            {"kind": "operator_command", "type": "drive", "source": "server"}
        )
    elif change == "missing_audit":
        context.pop("commands")
    elif change == "legacy":
        context["start"]["exploration_architecture"] = "legacy"
    elif change == "missing_robot":
        score["robots"].pop("robot_3")
    else:
        score["robots"]["robot_3"]["sessions"] = {}
    assert not check_phase1a(*evidence)["accepted"]


@pytest.mark.parametrize(
    "change",
    [
        "x86",
        "incomplete",
        "slow",
        "cold_missing",
        "window_slow",
        "too_few",
        "foreign_run",
        "duplicate_robot",
    ],
)
def test_replay_is_rechecked_not_just_qualified_flag(evidence, change):
    replay = evidence[1][0]
    local = replay["components"]["local"]
    if change == "x86":
        replay["host"]["machine"] = "x86_64"
    elif change == "incomplete":
        local["complete"] = False
    elif change == "slow":
        local["p95_ms"] = 301
    elif change == "cold_missing":
        local["scenarios"].pop(0)
    elif change == "window_slow":
        local["scenarios"][0]["p95_ms"] = 301
    elif change == "too_few":
        local["scenarios"][0]["repetitions"] = 29
    elif change == "foreign_run":
        replay["manifest"]["run"] = "previous-policy"
    else:
        replay["manifest"]["robot"] = "robot_1"
    assert not check_phase1a(*evidence)["accepted"]


@pytest.mark.parametrize(
    "change",
    ["missing", "overshoot", "slow_test", "cpu", "missed", "rpp", "reverse_missing"],
)
def test_hardware_qualification_is_required(evidence, change):
    platforms = evidence[2]["platforms"]
    platform = platforms["botman"]
    if change == "missing":
        platforms.pop("spot")
    elif change == "overshoot":
        platform["braking"]["reverse"]["measured_stop_m"] = 1.1
    elif change == "slow_test":
        platform["braking"]["forward"]["tested_speed_mps"] = 0.2
    elif change == "cpu":
        platform["controller"]["mean_cpu_percent"] = 61
    elif change == "missed":
        platform["controller"]["missed_rate_warnings"] = 1
    elif change == "rpp":
        platform["controller"]["plugin"] = "RPP"
    else:
        platform["braking"].pop("reverse")
    assert not check_phase1a(*evidence)["accepted"]


def test_missing_structure_fails_closed():
    assert not check_phase1a([{}, {}, {}], [{}], {})["accepted"]


def write_cli_evidence(tmp_path, evidence):
    scores, replays, qualification = copy.deepcopy(evidence)
    paths = []
    for score in scores:
        context = score.pop("_run")
        run = tmp_path / context["name"]
        run.mkdir()
        for name in ("start", "end"):
            (run / f"{name}.json").write_text(json.dumps(context[name]))
        (run / "commands.jsonl").write_text(
            "\n".join(map(json.dumps, context["commands"]))
        )
        path = run / "phase1a-score.json"
        path.write_text(json.dumps(score))
        paths.append(str(path))
    replay_paths = []
    for index, replay in enumerate(replays):
        path = tmp_path / f"replay-{index}.json"
        path.write_text(json.dumps(replay))
        replay_paths.append(str(path))
    (tmp_path / "controller.csv").write_text("measured CPU samples\n")
    (tmp_path / "braking.csv").write_text("measured braking samples\n")
    qualification_path = tmp_path / "qualification.json"
    qualification_path.write_text(json.dumps(qualification))
    output = tmp_path / "acceptance.json"
    return [
        "--scores",
        *paths,
        "--replays",
        *replay_paths,
        "--qualification",
        str(qualification_path),
        "--output",
        str(output),
    ], output


def test_cli_native_archive_and_missing_file(tmp_path, evidence):
    args, output = write_cli_evidence(tmp_path, evidence)
    assert main(args) == 0
    assert json.loads(output.read_text())["accepted"]
    (tmp_path / "run-1" / "commands.jsonl").unlink()
    assert main(args) == 1
    assert not json.loads(output.read_text())["accepted"]


def test_cli_malformed_evidence_writes_rejection(tmp_path, evidence):
    args, output = write_cli_evidence(tmp_path, evidence)
    (tmp_path / "replay-0.json").write_text('{"qualified": NaN}')
    assert main(args) == 1
    assert "invalid evidence" in json.loads(output.read_text())["reasons"][0]


def test_nested_teleop_mode_rejected(evidence):
    evidence[0][0]["_run"]["commands"].append(
        {"command": {"type": "set_mode", "mode": "teleop"}}
    )
    assert not check_phase1a(*evidence)["accepted"]


def test_arbitrary_braking_bound_rejected(evidence):
    evidence[2]["platforms"]["botman"]["braking"]["forward"]["bound_m"] = 1000
    assert not check_phase1a(*evidence)["accepted"]


def test_cli_missing_raw_qualification_fails(tmp_path, evidence):
    args, output = write_cli_evidence(tmp_path, evidence)
    (tmp_path / "braking.csv").unlink()
    assert main(args) == 1
    assert (
        "missing or empty measurements" in json.loads(output.read_text())["reasons"][0]
    )


def test_preparation_does_not_count_as_exploration(evidence):
    scores, replays, qualification = evidence
    scores[0]["_run"]["commands"][0]["sim_s"] = 110
    assert not check_phase1a(scores, replays, qualification)["accepted"]
