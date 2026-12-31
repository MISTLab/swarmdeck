import json
from pathlib import Path

import pytest

from tools.mapping_runtime_sample import AgeLog, parse_age, process_sample


def test_age_marker_is_not_inferred_from_heartbeat_or_invalid_values():
    assert parse_age("[INFO] heartbeat authority_age_s=0.1") is None
    value = {
        "robot_id": "robot_2",
        "authority_to_mgg_age_s": 1.2,
        "source_to_mgg_age_s": 2.3,
    }
    assert parse_age("[INFO] mapping_age " + json.dumps(value)) == value
    assert (
        parse_age("mapping_age " + json.dumps({**value, "authority_to_mgg_age_s": -1}))
        is None
    )
    assert (
        parse_age(
            "mapping_age " + json.dumps({**value, "source_to_mgg_age_s": float("nan")})
        )
        is None
    )


def test_age_log_tails_and_recovers_after_rotation(tmp_path):
    path = tmp_path / "mgg.log"
    value = {
        "robot_id": "robot_0",
        "authority_to_mgg_age_s": 1.0,
        "source_to_mgg_age_s": 2.0,
    }
    line = "mapping_age " + json.dumps(value) + "\n"
    path.write_text(line)
    tail = AgeLog(path)
    assert tail.read() == []  # historical logs are not run-9 measurements
    with path.open("a") as stream:
        stream.write(line)
    assert tail.read() == [value]
    replacement = tmp_path / "replacement"
    replacement.write_text(line)
    replacement.replace(path)
    assert tail.read() == [value]


def test_process_cpu_is_interval_based_and_pid_reuse_resets_baseline(tmp_path):
    proc = tmp_path / "42"
    proc.mkdir()
    (proc / "cmdline").write_bytes(b"planner\0--serve\0")
    (proc / "status").write_text("VmHWM:\t64 kB\n")
    fields = ["0"] * 22
    fields[11], fields[12], fields[19], fields[21] = "100", "20", "1", "3"

    def write():
        (proc / "stat").write_text("42 (name with spaces) " + " ".join(fields))

    write()
    first, baseline = process_sample(
        42, None, 10.0, proc_root=tmp_path, ticks_per_s=100, page_size=4096
    )
    assert first["cpu_pct"] is None and first["rss_bytes"] == 12288
    assert first["peak_rss_bytes"] == 65536
    fields[11] = "300"
    write()
    second, baseline = process_sample(
        42, baseline, 12.0, proc_root=tmp_path, ticks_per_s=100, page_size=4096
    )
    assert second["cpu_pct"] == pytest.approx(100.0)
    fields[19] = "2"
    write()
    reused, _ = process_sample(
        42, baseline, 13.0, proc_root=tmp_path, ticks_per_s=100, page_size=4096
    )
    assert reused["cpu_pct"] is None


def test_missing_installation_samples_are_explicit(tmp_path, monkeypatch, capsys):
    import sys
    from tools import mapping_runtime_sample as sampler

    log = tmp_path / "mgg.log"
    log.touch()
    monkeypatch.setattr(
        sys,
        "argv",
        ["sample", "--container", "mapping", "--log", str(log), "--duration", "0.01"],
    )
    monkeypatch.setattr(sampler.subprocess, "check_output", lambda *args, **kw: "PID\n")
    sampler.main()
    summary = json.loads(capsys.readouterr().out.splitlines()[-1])
    assert summary["missing_age_robots"] == [f"robot_{i}" for i in range(4)]
