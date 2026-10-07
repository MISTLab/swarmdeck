"""Orin replay orchestration and the C5 runner protocol, with fake runners."""

import hashlib
import json
import sys
from pathlib import Path

import pytest

from tools import orin_replay
from tools.orin_replay import read_runner_output, run_replay

# A C5 runner stand-in: one cycle per duration in each manifest scenario.
FAKE_RUNNER = r"""
import argparse, json
p = argparse.ArgumentParser()
p.add_argument("--manifest", required=True)
p.add_argument("--component", required=True)
p.add_argument("--output", required=True)
p.add_argument("--durations", default="10")
p.add_argument("--load-ms", type=float, default=1.0)
p.add_argument("--exit", type=int, default=0)
p.add_argument("--incomplete", action="store_true")
p.add_argument("--drop", default="")
p.add_argument("--marker")
p.add_argument("--skip-tag", default="")
p.add_argument("--session", default="")
p.add_argument("--sentinel", default="")
p.add_argument("--only-sentinel", action="store_true")
p.add_argument("--failures", type=int, default=0)
a = p.parse_args()
if a.marker:
    open(a.marker, "a").write("ran\n")
manifest = json.load(open(a.manifest))
records = []
for window in manifest["scenarios"]:
    if window["tag"] == a.skip_tag:
        continue
    for duration in a.durations.split(","):
        records.append({
            "component": a.component,
            "measured_scope": "update+select",
            "session_id": a.session or window.get("session_id") or manifest["session_id"],
            "input_seq": len(records),
            "sim_s": (window["start_s"] + window["end_s"]) / 2,
            "map_revision": 1,
            "duration_ms": float(duration),
            "complete": not a.incomplete,
            "status": "goal",
            "output_digest": "ab" * 32,
        })
if a.sentinel:
    sentinels = [dict(r, **{a.sentinel: True, "complete": False, "duration_ms": 1000}) for r in records]
    records = sentinels if a.only_sentinel else records + sentinels
for record in records:
    if a.drop:
        record.pop(a.drop)
summary = {"summary": True, "component": a.component, "load_ms": a.load_ms,
           "cycles": len(records), "failures": a.failures, "runner_version": "fake/1"}
with open(a.output, "w") as out:
    for line in [*records, summary]:
        out.write(json.dumps(line) + "\n")
raise SystemExit(a.exit)
"""


def write(path: Path, data: bytes) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return hashlib.sha256(data).hexdigest()


@pytest.fixture
def bundle(tmp_path):
    """Write a replay bundle; returns its manifest path."""

    def make(robot_type="ground", scenarios=None):
        root = tmp_path / f"bundle-{robot_type}"
        events = b'{"kind":"local_request","sim_s":0.5}\n'
        inputs = [
            {
                "path": "bag/bag_0.mcap",
                "sha256": write(root / "bag/bag_0.mcap", b"mcap"),
                "kind": "bag",
            },
            {
                "path": "events.jsonl",
                "sha256": write(root / "events.jsonl", events),
                "kind": "events",
            },
        ]
        manifest = {
            "version": 1,
            "run": "run",
            "robot": "robot_0",
            "robot_type": robot_type,
            "architecture": "v2",
            "session_id": "s1",
            "inputs": inputs,
            "config": {},
            "scenarios": scenarios
            or [
                {"tag": "cold", "start_s": 0.0, "end_s": 1.0, "session_id": "s1"},
                {"tag": "steady", "start_s": 2.0, "end_s": 10.0, "session_id": "s1"},
            ],
            "git": {"swarmdeck": "a" * 40, "mgg": None},
        }
        path = root / "manifest.json"
        path.write_text(json.dumps(manifest))
        return path

    return make


@pytest.fixture
def runner(tmp_path):
    script = tmp_path / "fake_runner.py"
    script.write_text(FAKE_RUNNER)

    def make(*args):
        return [sys.executable, "-I", str(script), *args]

    return make


@pytest.fixture
def orin(tmp_path, monkeypatch):
    """Make the host look like an Orin with readable clocks and power mode."""
    root = tmp_path / "orin-host"
    files = {
        "proc/device-tree/model": "NVIDIA Jetson AGX Orin Developer Kit\0",
        "proc/sys/kernel/osrelease": "5.15.136-tegra\n",
        "sys/devices/system/cpu/cpu0/cpufreq/scaling_governor": "performance\n",
        "sys/devices/system/cpu/cpu1/cpufreq/scaling_governor": "performance\n",
        "var/lib/nvpmodel/status": "pmode:0000 fmode:quiet\n",
        "sys/class/thermal/thermal_zone0/type": "cpu-thermal\n",
        "sys/class/thermal/thermal_zone0/temp": "41500\n",
    }
    for name, text in files.items():
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        (root / name).write_text(text)
    monkeypatch.setattr(orin_replay, "HOST_ROOT", root)
    monkeypatch.setattr(orin_replay, "host_machine", lambda: "aarch64")
    return root


@pytest.fixture
def x86(tmp_path, monkeypatch):
    root = tmp_path / "x86-host"
    (root / "proc/sys/kernel").mkdir(parents=True)
    (root / "proc/sys/kernel/osrelease").write_text("6.8.0-generic\n")
    monkeypatch.setattr(orin_replay, "HOST_ROOT", root)
    monkeypatch.setattr(orin_replay, "host_machine", lambda: "x86_64")
    return root


def test_replay_does_not_qualify_x86_or_missing_selector(bundle, runner, x86, tmp_path):
    manifest = bundle("aerial")
    report = run_replay(
        manifest,
        {"legacy": runner()},
        tmp_path / "x86.json",
        require_orin=False,
    )
    assert report["qualified"] is False
    assert report["host"]["board"] is None
    selector = report["components"]["selector"]
    assert selector["status"] == "unavailable"
    assert selector["p95_ms"] is None
    assert report["p95_ms"] is None
    # The legacy baseline ran, but it never qualifies.
    assert report["components"]["legacy"]["status"] == "measured"
    assert report["components"]["legacy"]["qualified"] is False

    marker = tmp_path / "ran"
    refused = run_replay(
        manifest,
        {"selector": runner("--marker", str(marker))},
        tmp_path / "refused.json",
        require_orin=True,
    )
    assert refused["qualified"] is False
    assert refused["components"]["selector"]["status"] == "not_run"
    assert not marker.exists()
    assert json.loads((tmp_path / "refused.json").read_text()) == refused


def test_record_without_measured_scope_rejected(bundle, runner, orin, tmp_path):
    with pytest.raises(ValueError, match="measured_scope"):
        run_replay(
            bundle(),
            {"local": runner("--drop", "measured_scope")},
            tmp_path / "report.json",
            require_orin=True,
        )
    record = {
        "component": "local",
        "measured_scope": "",
        "session_id": "s1",
        "input_seq": 0,
        "sim_s": 0.5,
        "map_revision": 1,
        "duration_ms": 1.0,
        "complete": True,
        "status": "path",
        "output_digest": "ab",
    }
    summary = {
        "summary": True,
        "component": "local",
        "load_ms": 1.0,
        "cycles": 1,
        "failures": 0,
        "runner_version": "fake/1",
    }
    output = tmp_path / "empty-scope.jsonl"
    output.write_text(json.dumps(record) + "\n" + json.dumps(summary) + "\n")
    with pytest.raises(ValueError, match="measured_scope"):
        read_runner_output(output, "local")
    without_time = {k: v for k, v in record.items() if k != "sim_s"}
    without_time["measured_scope"] = "update+select"
    output.write_text(json.dumps(without_time) + "\n" + json.dumps(summary) + "\n")
    with pytest.raises(ValueError, match="sim_s"):
        read_runner_output(output, "local")


def test_runner_failure_or_incomplete_cycle_fails_qualification(
    bundle, runner, orin, tmp_path
):
    manifest = bundle()
    failed = run_replay(
        manifest, {"local": runner("--exit", "3")}, tmp_path / "f.json", True
    )
    assert failed["qualified"] is False
    assert failed["components"]["local"]["status"] == "failed"
    assert failed["components"]["local"]["p95_ms"] is None

    incomplete = run_replay(
        manifest, {"local": runner("--incomplete")}, tmp_path / "i.json", True
    )
    report = incomplete
    assert report["qualified"] is False
    assert report["components"]["local"]["complete"] is False

    missing = run_replay(
        manifest,
        {"local": [str(tmp_path / "no-such-runner")]},
        tmp_path / "m.json",
        True,
    )
    assert missing["qualified"] is False
    assert missing["components"]["local"]["status"] == "failed"


def test_load_ms_excluded_from_timing(bundle, runner, orin, tmp_path):
    report = run_replay(
        bundle(),
        {"local": runner("--durations", "10", "--load-ms", "1000")},
        tmp_path / "report.json",
        require_orin=True,
    )
    local = report["components"]["local"]
    cycles, summary = read_runner_output(Path(local["outputs"][0]), "local")
    cycle = cycles[0]
    assert cycle["duration_ms"] == 10
    assert summary["load_ms"] == 1000
    assert report["p95_ms"] == 10
    assert local["load_ms"]["max"] == 1000
    assert report["qualified"] is True
    # Cold and steady are reported separately, each over every repetition.
    tags = {s["tag"]: s for s in local["scenarios"]}
    assert tags["cold"]["repetitions"] == orin_replay.REPETITIONS
    assert tags["steady"]["count"] == orin_replay.REPETITIONS
    assert report["host"]["power_mode"] == "0000"
    assert report["host"]["governor"] == "performance"
    assert (
        report["inputs"][1]["sha256"]
        == hashlib.sha256(
            (Path(bundle().parent) / "events.jsonl").read_bytes()
        ).hexdigest()
    )


def test_replay_component_budgets(bundle, runner, orin, tmp_path):
    ground, aerial = bundle(), bundle("aerial")

    def qualified(manifest, component, durations):
        report = run_replay(
            manifest,
            {component: runner("--durations", durations)},
            tmp_path / f"{component}-{durations}.json",
            require_orin=True,
        )
        return report["qualified"]

    assert qualified(ground, "local", "300") is True
    assert qualified(ground, "local", "300.001") is False
    assert qualified(aerial, "selector", "50,100") is True
    assert qualified(aerial, "selector", "50,100.001") is False


def test_too_few_repetitions_or_uncovered_scenario_fails(
    bundle, runner, orin, tmp_path
):
    manifest = bundle()
    few = run_replay(
        manifest, {"local": runner()}, tmp_path / "few.json", True, repetitions=2
    )
    assert few["qualified"] is False
    # Cycles of another session never count for a session's window.
    other = run_replay(
        manifest,
        {"local": runner("--session", "s0")},
        tmp_path / "other.json",
        True,
    )
    assert other["qualified"] is False
    assert all(w["count"] == 0 for w in other["components"]["local"]["scenarios"])
    # A window the runner never reached has no samples, so it cannot pass.
    data = json.loads(manifest.read_text())
    data["scenarios"].append(
        {"tag": "dense_frontier", "start_s": 50.0, "end_s": 60.0, "session_id": "s1"}
    )
    manifest.write_text(json.dumps(data))
    covered = run_replay(manifest, {"local": runner()}, tmp_path / "covered.json", True)
    assert covered["qualified"] is True
    skipped = run_replay(
        manifest,
        {"local": runner("--skip-tag", "dense_frontier")},
        tmp_path / "skipped.json",
        True,
    )
    assert skipped["qualified"] is False
    dense = skipped["components"]["local"]["scenarios"][-1]
    assert dense["tag"] == "dense_frontier"
    assert dense["repetitions"] == 0 and dense["p95_ms"] is None


def test_unreadable_power_mode_fails_qualification(bundle, runner, orin, tmp_path):
    (orin / "var/lib/nvpmodel/status").unlink()
    report = run_replay(bundle(), {"local": runner()}, tmp_path / "r.json", True)
    assert report["host"]["power_mode"] is None
    assert report["host"]["reasons"]["power_mode"]
    assert report["qualified"] is False


def test_tampered_or_escaping_input_rejected(bundle, runner, orin, tmp_path):
    manifest = bundle()
    (manifest.parent / "events.jsonl").write_bytes(b"tampered\n")
    with pytest.raises(ValueError, match="sha256"):
        run_replay(manifest, {"local": runner()}, tmp_path / "t.json", True)
    manifest = bundle("aerial")
    data = json.loads(manifest.read_text())
    data["inputs"][0]["path"] = "../bundle-ground/bag/bag_0.mcap"
    manifest.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="escapes"):
        run_replay(manifest, {"selector": runner()}, tmp_path / "e.json", True)


def test_cli_passes_argv_lists_without_a_shell(bundle, runner, orin, tmp_path):
    output = tmp_path / "cli.json"
    argv = json.dumps(runner("--durations", "12"))
    code = orin_replay.main(
        [
            "--manifest",
            str(bundle()),
            "--runner",
            f"local={argv}",
            "--output",
            str(output),
            "--require-orin",
        ]
    )
    assert code == 0
    assert json.loads(output.read_text())["p95_ms"] == 12
    assert orin_replay.parse_runner("legacy=/opt/x y/runner") == (
        "legacy",
        ["/opt/x y/runner"],
    )


def test_symlinked_directory_cannot_escape_the_bundle(bundle, runner, orin, tmp_path):
    manifest = bundle()
    outside = tmp_path / "outside"
    outside.mkdir()
    data = json.loads(manifest.read_text())
    digest = write(outside / "bag_0.mcap", b"mcap")
    (manifest.parent / "linked").symlink_to(outside, target_is_directory=True)
    data["inputs"][0] = {"path": "linked/bag_0.mcap", "sha256": digest, "kind": "bag"}
    manifest.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="symlink"):
        run_replay(manifest, {"local": runner()}, tmp_path / "s.json", True)


def test_component_never_qualifies_off_an_orin(bundle, runner, x86, tmp_path):
    report = run_replay(
        bundle(), {"local": runner()}, tmp_path / "x86.json", require_orin=False
    )
    local = report["components"]["local"]
    assert local["status"] == "measured" and local["within_budget"] is True
    assert report["qualified"] is False
    assert local["qualified"] is False
    assert any("Orin" in reason for reason in local["reasons"])


def test_medians_average_the_middle_pair(bundle, runner, orin, tmp_path):
    report = run_replay(
        bundle(),
        {"local": runner("--durations", "10,20")},
        tmp_path / "median.json",
        True,
        repetitions=1,
    )
    local = report["components"]["local"]
    assert local["median_ms"] == 15
    assert local["p95_ms"] == 20
    assert local["scenarios"][0]["median_ms"] == 15
    assert orin_replay.timing([])["median_ms"] is None


def test_unreadable_governor_leaves_the_report_incomplete(
    bundle, runner, orin, tmp_path
):
    governor = orin / "sys/devices/system/cpu/cpu1/cpufreq/scaling_governor"
    governor.unlink()
    governor.mkdir()  # reading a directory fails like an unreadable file
    report = run_replay(bundle(), {"local": runner()}, tmp_path / "g.json", True)
    assert report["host"]["governor"] is None
    assert report["host"]["reasons"]["governor"]
    assert report["qualified"] is False


def test_runner_provenance_is_null_with_reasons(bundle, runner, orin, tmp_path):
    manifest = bundle()
    data = json.loads(manifest.read_text())
    data["git_reasons"] = {"mgg": "the simulation run does not record its MGG revision"}
    manifest.write_text(json.dumps(data))
    report = run_replay(manifest, {"local": runner()}, tmp_path / "p.json", True)
    git = report["git"]
    assert git["bundle"] == data["git"]
    assert git["bundle_reasons"] == data["git_reasons"]
    assert git["runner_versions"] == {"local": "fake/1"}
    assert git["runner_build_sha"] is None
    assert git["reasons"]["runner_build_sha"]


def test_replay_harness_uses_bundle_hash_helper():
    from tools import orin_replay, replay_bundle

    assert orin_replay.sha256 is replay_bundle.sha256


def test_unavailable_jetson_thermal_read_is_unknown(monkeypatch):
    def unavailable(self, *args, **kwargs):
        raise TypeError("can't concat NoneType to bytes")

    monkeypatch.setattr(Path, "read_text", unavailable)
    assert orin_replay._read("sys/class/thermal/thermal_zone0/temp") is None


@pytest.mark.parametrize("duration,qualified", [(100, True), (100.001, False)])
def test_selector_incomplete_cycles_are_measured(
    bundle, runner, orin, tmp_path, duration, qualified
):
    report = run_replay(
        bundle("aerial"),
        {"selector": runner("--incomplete", "--durations", str(duration))},
        tmp_path / "selector.json",
        True,
    )
    selector = report["components"]["selector"]
    assert report["qualified"] is qualified
    assert selector["max_ms"] == duration
    assert selector["incomplete_cycles"] == 60
    assert selector["incomplete_share"] == 1.0
    assert all(w["max_ms"] == duration for w in selector["scenarios"])


@pytest.mark.parametrize("sentinel", ["pre_session", "unfinished"])
@pytest.mark.parametrize("component", ["selector", "local"])
def test_selector_non_cycles_excluded_only_for_selector(
    bundle, runner, orin, tmp_path, sentinel, component
):
    report = run_replay(
        bundle("aerial" if component == "selector" else "ground"),
        {component: runner("--sentinel", sentinel)},
        tmp_path / "sentinel.json",
        True,
    )
    result = report["components"][component]
    assert report["qualified"] is (component == "selector")
    assert result["max_ms"] == (10 if component == "selector" else 1000)
    if component == "selector":
        assert result["excluded_records"][sentinel] == 60
        assert result["count"] == 60
        assert result["incomplete_cycles"] == 0
        assert result["incomplete_share"] == 0.0
        assert all(w["max_ms"] == 10 and w["count"] == 30 for w in result["scenarios"])


@pytest.mark.parametrize(
    "args",
    [
        ("--sentinel", "pre_session", "--only-sentinel"),
        ("--sentinel", "unfinished", "--only-sentinel"),
        ("--failures", "1"),
        ("--incomplete", "--skip-tag", "steady"),
    ],
)
def test_selector_still_requires_cycles_coverage_and_no_failures(
    bundle, runner, orin, tmp_path, args
):
    report = run_replay(
        bundle("aerial"), {"selector": runner(*args)}, tmp_path / "missing.json", True
    )
    assert not report["qualified"]
