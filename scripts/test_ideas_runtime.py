"""Synthetic station clocks, authenticated-simulation boundaries, no SSH."""

import json
from contextlib import nullcontext
from unittest.mock import Mock

import pytest

from ideas_demo import ideas_console
from ideas_runtime import Runtime, command


@pytest.fixture
def trial(tmp_path):
    now = [0.0]
    clock = lambda: now[0]
    station = ideas_console.Station(tmp_path, clock)
    station.prepare(
        dict(
            participant="QA",
            layout=1,
            robots=2,
            width=24,
            depth=24,
            seed=20260801,
            duration=3,
            count=2,
            mission=dict(
                radius_m=0.1,
                packages=[
                    dict(decoy=False, value_cents=125),
                    dict(decoy=True, value_cents=0),
                ],
                robot_values_cents=[100, 250],
                exit_zone=[-1, -1, 1, 1],
            ),
        )
    )
    runtime = station.runtime = Runtime("", None, clock)
    objects = station.meta["layout"]["objects"]
    points = [[o["x"], o["y"]] for o in objects]

    def tick(t, poses=None, owner="one", stamp=None, digest=None):
        now[0] = t
        runtime.fleet = ({"robot_0", "robot_1"}, "one", t)
        runtime.accept(
            dict(
                sim_s=t if stamp is None else stamp,
                poses=poses or dict(zip(sorted(runtime.fleet[0]), points)),
                mission_id=owner,
                config_sha256=digest or station.meta["config_sha256"],
            )
        )
        station.expire()

    return station, runtime, tick, now


def test_price_once_private_settings_and_deadline(trial):
    station, runtime, tick, now = trial
    tick(0)
    station.handle("/start", {}, True)
    tick(0.3)
    tick(0.6)
    tick(1.2)
    tick(2.9, dict(robot_0=[0, 0], robot_1=[3, 3]))
    tick(3.1, dict(robot_0=[0, 0], robot_1=[0, 0]))
    data = json.loads(station.export["body"])
    assert data["simulator_mission_id"] == "one"
    result = data["mission_result"]
    assert (result["gain_cents"], result["loss_cents"], result["net_cents"]) == (
        125,
        250,
        -125,
    )
    assert result["found"] == result["decoys"] == 1
    assert result["exited"] == ["robot_0"]
    kinds = [e["kind"] for e in data["events"]]
    assert kinds.count("package_found") == kinds.count("decoy") == 1
    assert kinds.count("world_poses") >= 2
    assert "mission_settings" not in station.handle("/status", {}, False)


@pytest.mark.parametrize(
    "wrong", [dict(owner="two"), dict(digest="0" * 64), dict(poses={"robot_0": [0, 0]})]
)
def test_requires_matching_fleet_epoch_and_scene(trial, wrong):
    station, runtime, tick, now = trial
    tick(0, **wrong)
    with pytest.raises(ValueError):
        station.handle("/start", {}, True)
    tick(0.1)
    station.handle("/start", {}, True)
    tick(1, **wrong)
    assert not station.mission.visited
    tick(1.5)
    tick(2.8)
    now[0] = 3.2
    station.expire()
    assert station.meta["mission_result"]["interrupted"]
    assert station.meta["mission_result"]["loss_cents"] is None


@pytest.mark.parametrize("case", ["stale", "rewind", "manual", "missing", "gap"])
def test_no_inferred_loss_without_reliable_deadline(trial, case):
    station, _, tick, now = trial
    tick(0)
    station.handle("/start", {}, True)
    if case != "missing":
        tick(0.2)
    if case == "rewind":
        tick(1, stamp=0.1)
        tick(2.6)
    if case == "gap":
        tick(2.9)
    if case == "manual":
        station.handle("/stop", {}, True)
    now[0] = 3.1
    station.expire()
    assert station.meta["mission_result"]["loss_cents"] is None
    assert station.meta["mission_result"]["net_cents"] is None


def test_private_launch_and_revocation(trial):
    station, runtime, tick, _ = trial
    runtime.change = Mock()
    old = station.operator
    for path in ("/launch", "/shutdown"):
        with pytest.raises(ideas_console.RoleDenied):
            station.handle(path, {}, False)
    runtime.change.assert_not_called()
    station.handle("/launch", {}, True)
    runtime.change.assert_called_once_with((station.out / "session.yaml").read_bytes())
    assert station.operator != old
    station.handle("/shutdown", {}, True)
    runtime.change.assert_called_with(None)
    tick(0)
    station.handle("/start", {}, True)
    with pytest.raises(ValueError):
        station.handle("/launch", {}, True)
    with pytest.raises(ValueError):
        command("invalid")
    assert "benchbot" in command("launch")


def test_modified_scene_not_transferred(trial):
    station, runtime, _, _ = trial
    runtime.change = Mock()
    (station.out / "session.yaml").write_bytes(b"changed")
    with pytest.raises(ValueError):
        station.handle("/launch", {}, True)
    runtime.change.assert_not_called()


def test_pause_during_unverified_telemetry_logs_edges_and_withholds_loss(trial):
    station, runtime, tick, now = trial
    tick(0)
    station.handle("/start", {}, True)
    tick(0.1)
    runtime.fleet = None
    now[0] = 0.5
    station.expire()
    station.expire()
    assert runtime.access_status(station.meta, "one") == 503
    tick(1)
    tick(1.1, owner="other")
    assert runtime.access_status(station.meta, "one") == 409
    tick(2.9)
    assert runtime.access_status(station.meta, "one") == 200
    now[0] = 3.1
    station.expire()
    data = json.loads(station.export["body"])
    assert [
        e["data"]["reason"] for e in data["events"] if e["kind"] == "simulator_access"
    ] == [
        "fleet_unavailable",
        "recovered",
        "identity_mismatch",
        "recovered",
    ]
    assert data["mission_result"]["interrupted"]
    assert data["mission_result"]["loss_cents"] is None


def test_access_freshness_and_mission_fences(trial):
    station, runtime, tick, now = trial
    tick(0)
    assert runtime.access_status(station.meta, "two") == 409
    now[0] = 2.01
    assert runtime.access_status(station.meta, "one") == 503
    runtime.fleet = ({"robot_1", "robot_2"}, "one", 2.01)
    assert runtime.access_status(station.meta, "one") == 409
    tick(2.02, digest="0" * 64)
    assert runtime.access_status(station.meta, "one") == 409


def test_slow_probe_does_not_refresh_an_old_fleet(trial, monkeypatch):
    station, runtime, tick, now = trial
    tick(0)
    client = Mock()
    runtime.validate_fleet = lambda data: ({"robot_0", "robot_1"}, "one")

    def delayed(*args, **kwargs):
        tick(2.2)
        runtime.done.set()
        return Mock()

    client.get.side_effect = delayed
    monkeypatch.setattr(
        "ideas_runtime.httpx.Client", lambda **kwargs: nullcontext(client)
    )
    runtime.probe()
    assert runtime.access_status(station.meta, "one") == 503
