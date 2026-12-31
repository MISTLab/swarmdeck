"""No network access required. Exercise sampling with a virtual clock."""

import json
from types import SimpleNamespace
from unittest.mock import Mock, MagicMock

import pytest

import ideas_map_sample as sampler
from ideas_map_geometry import analyze, records
from test_ideas_map_geometry import MISSION, sample, event


def fleet():
    robots = []
    for name, live in sample()["rows"].items():
        live.update(
            component_id="component:" + "a" * 24,
            private="sensitive",
            planned_path=[dict(x=2, y=3)],
        )
        peer = dict(
            mission_id=MISSION,
            robot_id=name,
            run_id=live["run_id"],
            robot_map_epoch=live["robot_map_epoch"],
            verified=2,
            rejected=1,
            keyframes=5,
            by_peer={},
            product_error="sensitive",
        )
        robots.append(
            dict(
                robot_id=name,
                adapter="adapter_sim/0.1.0",
                online=True,
                live_mapping=live,
                nav_status="active",
                t_wall=1,
                peer_slam=peer,
                auth="sensitive",
            )
        )
    return dict(robots=robots)


@pytest.fixture(autouse=True)
def clock(monkeypatch):
    monkeypatch.setattr(sampler, "HTTPConnection", Mock(side_effect=AssertionError))
    t = SimpleNamespace(now=1.0)
    t.monotonic = lambda: t.now
    t.time_ns = lambda: int(t.now * 1e9)
    t.sleep = lambda n: setattr(t, "now", t.now + n)
    monkeypatch.setattr(sampler, "time", t)
    return t


def test_output_can_be_analyzed(tmp_path, monkeypatch, clock):
    def fetch(port):
        assert port == 5273
        clock.sleep(0.125)
        return json.dumps(fleet())

    monkeypatch.setattr(sampler, "read_fleet", fetch)
    path = tmp_path / "mapping.jsonl"
    assert sampler.main([str(path), "--mission", MISSION, "--seconds", "2"]) == 0
    result = list(records(path))
    assert [v["utc"] for v in result] == [1125, 2125]
    assert result[0]["rtt"] == 0.125
    assert result[0]["rows"]["robot_0"]["stats"] == dict(
        verified=2, rejected=1, keyframes=5
    )
    assert "sensitive" not in path.read_text()
    assert "planned_path" not in path.read_text()
    assert analyze(result, [event()], MISSION, 1, 0.25)["matched"] == 1


@pytest.mark.parametrize(
    "field,replacement,code",
    [
        ("adapter", "adapter_scout/1", "non_simulation"),
        ("robot_id", "robot_0", "invalid_fleet"),
        ("peer_slam", {"mission_id": "other"}, "foreign_mission"),
        ("live_mapping", {"mission_id": "other"}, "foreign_mission"),
        ("online", False, "offline"),
        ("live_mapping", None, "missing_mapping"),
        ("t_wall", float("nan"), "invalid_telemetry"),
    ],
)
def test_invalid_fleet_has_no_rows(tmp_path, monkeypatch, field, replacement, code):
    frame = fleet()
    frame["robots"][1][field] = replacement
    read = Mock(return_value=json.dumps(frame))
    monkeypatch.setattr(sampler, "read_fleet", read)
    path = tmp_path / "map.jsonl"
    counts = sampler.collect(path, MISSION, 3, 5273)
    assert counts == {code: 1 if code in sampler.FATAL else 3}
    assert all(set(row) == {"utc", "error"} for row in records(path))


def test_mission_switch_aborts_collection(tmp_path, monkeypatch):
    other = fleet()
    other["robots"][0]["online"] = False
    other["robots"][1]["live_mapping"]["mission_id"] = "other"
    read = Mock(side_effect=[json.dumps(fleet()), json.dumps(other)])
    monkeypatch.setattr(sampler, "read_fleet", read)
    path = tmp_path / "map.jsonl"
    assert sampler.main([str(path), "--mission", MISSION, "--seconds", "60"]) == 1
    assert read.call_count == 2
    assert list(records(path))[1] == dict(utc=2000, error="foreign_mission")


def test_only_loopback_no_redirect_or_proxy(monkeypatch):
    monkeypatch.setenv("HTTP_PROXY", "http://untrusted.invalid")
    client = MagicMock()
    request = client.return_value
    request.getresponse.return_value.__enter__.return_value.status = 302
    monkeypatch.setattr(sampler, "HTTPConnection", client)
    assert sampler.sample(5273, MISSION, None)["error"] == "redirect"
    client.assert_called_once_with("127.0.0.1", 5273, timeout=0.9)
    request.request.assert_called_once_with(
        "GET", "/api/fleet", headers={"Cache-Control": "no-cache"}
    )
    request.close.assert_called_once()


@pytest.mark.parametrize(
    "status,body,reason",
    [(503, b"", "http_status"), (200, b"too large", "oversize")],
)
def test_response_limits(monkeypatch, status, body, reason):
    client = MagicMock()
    response = client.return_value.getresponse.return_value.__enter__.return_value
    response.status = status
    response.read.return_value = body
    monkeypatch.setattr(sampler, "HTTPConnection", client)
    monkeypatch.setattr(sampler, "MAX_BYTES", 5)
    assert sampler.sample(5273, MISSION, None)["error"] == reason
    if status == 200:
        response.read.assert_called_once_with(6)


def test_slow_response_skips_expired_slots(tmp_path, monkeypatch, clock):
    calls = []

    def slow(port):
        calls.append(clock.now)
        if len(calls) == 1:
            clock.sleep(2.2)
        return json.dumps(fleet())

    monkeypatch.setattr(sampler, "read_fleet", slow)
    counts = sampler.collect(tmp_path / "log", MISSION, 4, 5273)
    assert counts == dict(sampled=3, missed_slot=1)
    assert calls == [1, 3.2, 4]


def test_transient_errors_are_sanitized(monkeypatch, tmp_path):
    read = Mock(
        side_effect=[
            OSError("sensitive"),
            '{"robots":[],"robots":[]}',
            json.dumps(fleet()),
        ]
    )
    monkeypatch.setattr(sampler, "read_fleet", read)
    path = tmp_path / "map.jsonl"
    counts = sampler.collect(path, MISSION, 3, 5273)
    assert counts == dict(transport=1, invalid_json=1, sampled=1)
    assert "sensitive" not in path.read_text()


@pytest.mark.parametrize(
    "seconds,mission,port",
    [
        (0, MISSION, 5273),
        (86401, MISSION, 5273),
        (1, "other", 5273),
        (2, MISSION, 8080),
    ],
)
def test_reject_invalid_inputs(tmp_path, seconds, mission, port):
    path = tmp_path / "new"
    with pytest.raises(ValueError):
        sampler.collect(path, mission, seconds, port)
    assert not path.exists()


def test_existing_is_untouched(tmp_path):
    path = tmp_path / "map.jsonl"
    path.write_text("original")
    with pytest.raises(FileExistsError):
        sampler.collect(path, MISSION, 1, 5273)
    assert path.read_text() == "original"
