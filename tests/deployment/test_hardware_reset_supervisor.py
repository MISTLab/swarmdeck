from __future__ import annotations

import json
import subprocess
import threading
import time
from pathlib import Path
from unittest import mock

from deploy import hardware_reset_supervisor as sup


def test_restart_candidates_botman_and_aslan():
    botman = sup._restart_candidates("botman_0", "botman")
    assert botman[:3] == [
        "swarmdeck-botman-ultrafusion",
        "swarmdeck-botman-slam",
        "swarmdeck-botman-mgg",
    ]
    assert "swarmdeck-peer_mapping-1" in botman
    assert "swarmdeck-peer_mola_mapping-1" in botman
    assert all("aslan" not in name for name in botman)

    aslan = sup._restart_candidates("aslan_0", "aslan")
    assert aslan[:3] == [
        "swarmdeck-aslan-ultrafusion",
        "swarmdeck-aslan-slam",
        "swarmdeck-aslan-mgg",
    ]
    assert all("botman" not in name for name in aslan)


def test_restart_candidates_ignores_ip_ssh_host():
    spot = sup._restart_candidates("spot_0", "indro@192.168.1.192")
    assert "swarmdeck-spot-slam" in spot
    assert "swarmdeck-spot-mgg" in spot
    assert all("192" not in name for name in spot)


def test_remote_reset_robot_uses_robot_specific_containers():
    calls: list[tuple[list[str], str | None]] = []

    def fake_run(cmd, input=None, **_kwargs):
        calls.append((cmd, input))
        return subprocess.CompletedProcess(cmd, 0, stdout="ok", stderr="")

    phases: list[str] = []
    req = {
        "version": 1,
        "request_id": "req-1",
        "robot_id": "botman_0",
        "mission_id": "mission-1",
        "map_epoch": 23,
    }
    with mock.patch.object(sup.subprocess, "run", side_effect=fake_run):
        sup._remote_reset_robot("botman", "botman_0", req, "run-23", phases.append)

    assert phases == ["starting"]
    assert len(calls) == 3
    assert calls[0][0][-2] == "botman"
    assert "/maps/reset/robots/botman_0/request.json" in calls[0][0][-1]
    assert "swarmdeck-botman-slam" in calls[1][0][-1]
    assert "swarmdeck-botman-mgg" in calls[1][0][-1]
    assert "swarmdeck-aslan-slam" not in calls[1][0][-1]
    assert "/maps/reset/robots/botman_0/mgg-status.json" in calls[2][0][-1]
    ack = json.loads(calls[2][1] or "{}")
    assert ack["source_reset_run_id"] == "run-23"


def test_handle_robot_requests_runs_multiple_robots_concurrently(tmp_path: Path):
    mission_id = "mission-parallel"
    for rid, epoch in (("aslan_0", 50), ("botman_0", 23)):
        rdir = tmp_path / "robots" / rid
        (rdir / "requests").mkdir(parents=True)
        req = {
            "version": 1,
            "request_id": f"req-{rid}",
            "robot_id": rid,
            "mission_id": mission_id,
            "map_epoch": epoch,
        }
        (rdir / "request.json").write_text(json.dumps(req))
        (rdir / "status.json").write_text(
            json.dumps({**req, "run_id": f"run-{rid}", "phase": "accepted", "ok": None})
        )

    barrier = threading.Barrier(2, timeout=3.0)
    seen: list[str] = []

    def fake_remote(ssh_host, robot_id, request, run_id, status_updater):
        seen.append(robot_id)
        barrier.wait()
        status_updater("starting")

    in_flight: set[str] = set()
    lock = threading.Lock()
    with (
        mock.patch.object(sup, "_remote_reset_robot", side_effect=fake_remote),
        mock.patch.object(sup, "_wait_for_epoch", return_value=(True, "ok")),
    ):
        threads = sup._handle_robot_requests(
            tmp_path,
            "http://127.0.0.1:8080",
            mission_id,
            {"aslan_0": "aslan", "botman_0": "botman"},
            in_flight=in_flight,
            in_flight_lock=lock,
        )
        assert len(threads) == 2
        for t in threads:
            t.join(timeout=5.0)
            assert not t.is_alive()

    assert set(seen) == {"aslan_0", "botman_0"}
    assert not in_flight
    for rid in ("aslan_0", "botman_0"):
        status = json.loads((tmp_path / "robots" / rid / "status.json").read_text())
        assert status["phase"] == "done"
        assert status["ok"] is True
