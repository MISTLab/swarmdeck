"""C4 event transport and native payload contract, independent of ROS."""

import copy
import io
import json
import re
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from adapters.exploration_telemetry import (
    EVENT_PREFIX,
    capture_events,
    emit_event,
    parse_event_line,
    validate_event,
)

PAYLOADS = {
    "local_plan": dict(
        request_id=1, duration_ms=2.0, outcome="path", path_length_m=3.0, map_revision=1
    ),
    "local_exec": dict(route_id=1, phase="started", route_length_m=3.0),
    "local_status": dict(
        status="moving", reason="path", map_revision=1, request_id=1, stamp=1.0
    ),
    "selector_status": dict(
        status="waiting_for_map", reason="scan", map_revision=1, request_id=1, stamp=1.0
    ),
    "splice": dict(route_id=1, outcome="accepted", deadline_missed=False),
    "selector_cycle": dict(duration_ms=2.0, outcome="goal", goal_id=1, map_revision=1),
    "handover": dict(goal_id=1, phase="started", route_length_m=3.0),
    "selector_request": dict(
        request_id=1, continuation=False, pose={"x": 0, "y": 0, "z": 0}, stamp=1.0
    ),
    "local_request": dict(
        request_id=1, continuation=True, pose={"x": 0, "y": 0, "z": 0}, stamp=1.0
    ),
}


def envelope(kind="goal", payload=None):
    return dict(
        v=1,
        kind=kind,
        robot_id="r",
        stamp=1.0,
        wall=2.0,
        boot="123456781234423482341234567890ab",
        seq=0,
        payload=(
            payload
            if payload is not None
            else dict(goal_id=7, phase="started", reason="accepted")
        ),
    )


def test_emit_and_parse_through_ros_and_docker_prefix(capsys):
    with capture_events() as captured:
        emit_event("goal", "r", envelope()["payload"], 1.0)
        emit_event("goal", "r", envelope()["payload"], None)
    lines = capsys.readouterr().out.splitlines()
    parsed = parse_event_line("2026-10-03T12:00:00Z [node] [INFO]: " + lines[0])
    assert parsed == captured[0]
    assert parsed["kind"] == "goal"
    assert re.fullmatch(r"[0-9a-f]{12}4[0-9a-f]{3}[89ab][0-9a-f]{15}", parsed["boot"])
    assert captured[1]["seq"] == parsed["seq"] + 1
    assert captured[1]["stamp"] is None
    assert parse_event_line("ordinary text") is None


@pytest.mark.parametrize("kind,payload", PAYLOADS.items())
def test_c4a_required_fields(kind, payload):
    event = envelope(kind, dict(payload, session_id="session"))
    assert validate_event(event) == event
    for field in event["payload"]:
        broken = copy.deepcopy(event)
        del broken["payload"][field]
        with pytest.raises(ValueError):
            validate_event(broken)
    event["payload"]["optional_extra"] = {"objective": "explore"}
    assert validate_event(event)["payload"]["optional_extra"] == {
        "objective": "explore"
    }


@pytest.mark.parametrize(
    "field,value", [("phase", "succeeded"), ("goal_id", True), ("reason", None)]
)
def test_invalid_goal_payload(field, value):
    event = envelope()
    event["payload"][field] = value
    with pytest.raises(ValueError):
        validate_event(event)


@pytest.mark.parametrize(
    "field,value",
    [
        ("stamp", float("nan")),
        ("wall", float("inf")),
        ("seq", -1),
        ("v", True),
        ("boot", "not-a-uuid"),
    ],
)
def test_invalid_envelope(field, value):
    event = envelope()
    event[field] = value
    with pytest.raises(ValueError):
        validate_event(event)


def test_oversize_event_rejected():
    event = envelope()
    event["payload"]["reason"] = "x" * 16385
    with pytest.raises(ValueError):
        validate_event(event)
    with pytest.raises(ValueError):
        parse_event_line(EVENT_PREFIX + json.dumps(event))
    with pytest.raises(ValueError):
        emit_event("goal", "r", event["payload"], None)


@pytest.mark.parametrize(
    "outcome,phase",
    [("succeeded", "reached"), ("failed", "failed"), ("stopped", "cancelled")],
)
def test_goal_events_from_controller_results(outcome, phase):
    from adapters.test.test_exploration import rig

    bridge, explorer = rig()
    explorer.active = True
    explorer._robot_pose = lambda _: None
    explorer._request_replan = Mock()
    with capture_events() as captured:
        explorer._execute(NS(), explorer.generation)
        if outcome == "stopped":
            explorer._stop_without_motion(status=outcome)
        else:
            bridge.nav_status = outcome
            explorer._check_controller_result(1.0)
    goals = [e for e in captured if e["kind"] == "goal"]
    assert [e["payload"]["phase"] for e in goals] == ["started", phase]
    assert goals[0]["payload"]["goal_id"] == goals[1]["payload"]["goal_id"]


def test_tilt_and_collision_emit_safety(sim_module, monkeypatch):
    sys.path.insert(
        0,
        str(
            Path(__file__).resolve().parents[2]
            / "swarmdeck_ros/src/swarmdeck_sim/nodes"
        ),
    )
    import swarmdeck_argos_bridge as bridge_module

    monkeypatch.setattr(bridge_module, "Bool", lambda **kw: NS(**kw), raising=False)
    robot = NS(id="r", pub_collision=Mock(), pub_armed=Mock())
    node = bridge_module.ArgosBridge.__new__(bridge_module.ArgosBridge)
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=1_790_000_000_000_000_000))
    node._robot = lambda robot_id: robot
    node._read_ground_truth = lambda *args: None
    ground = NS(id="ground", _tilt_retreat=None)
    with capture_events() as captured:
        sim_module.RobotBridge._begin_tilt_retreat(ground, 1)
        # Robot ID, five absent sensor blocks, then the flight block.
        packet = b"\x01r" + b"\x00" * 5 + b"\x01\x01\x01"
        node._read_robot(
            NS(recv=io.BytesIO(packet).read), None, 100, seconds=12.5, tick=1250
        )
        node._read_flight(NS(recv=io.BytesIO(b"\x01\x01").read), robot, seconds=12.5)
    assert [e["payload"]["type"] for e in captured] == ["tilt", "collision"]
    assert all(e["payload"]["cause"] == "unknown" for e in captured)
    assert captured[1]["stamp"] == 12.5


def test_speculative_finish_does_not_end_flown_goal():
    from adapters.test.test_exploration import rig

    bridge, explorer = rig()
    explorer.active = True
    explorer._robot_pose = lambda _: None
    explorer._request_replan = Mock()
    with capture_events() as captured:
        explorer._execute(NS(), explorer.generation)
        explorer._drop_continuation(explorer.generation, "reservation refused")
        assert [e["payload"]["phase"] for e in captured] == ["started"]
        bridge.nav_status = "succeeded"
        explorer._check_controller_result(1.0)
        explorer._check_controller_result(2.0)
    assert [e["payload"]["phase"] for e in captured] == ["started", "reached"]


def test_done_only_on_accepted_complete_status():
    from adapters.test.test_exploration import rig

    _, explorer = rig()
    explorer.active = True
    explorer.started_ns = 10
    with capture_events() as captured:
        explorer.on_status(NS(data=json.dumps({"stamp_ns": 9, "state": "complete"})))
        assert captured == []
        explorer.on_status(NS(data=json.dumps({"stamp_ns": 11, "state": "complete"})))
        explorer.on_status(NS(data=json.dumps({"stamp_ns": 11, "state": "complete"})))
    assert [e["payload"] for e in captured] == [{"declared": True, "state": "complete"}]


def test_emit_is_atomic_across_threads(capsys):
    from concurrent.futures import ThreadPoolExecutor

    with capture_events() as captured, ThreadPoolExecutor(max_workers=4) as pool:
        list(
            pool.map(
                lambda _: emit_event("goal", "r", envelope()["payload"], None),
                range(100),
            )
        )
    parsed = [parse_event_line(line) for line in capsys.readouterr().out.splitlines()]
    assert parsed == captured
    assert len(parsed) == 100
    assert [e["seq"] for e in parsed] == list(
        range(parsed[0]["seq"], parsed[0]["seq"] + 100)
    )


def _relay_module():
    import importlib.util

    path = (
        Path(__file__).resolve().parents[2]
        / "swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_mesh_relay.py"
    )
    spec = importlib.util.spec_from_file_location("telemetry_mesh_relay", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_mesh_full_fleet_is_bounded_and_preserves_all_counters(capsys):
    module = _relay_module()
    relay = module.MeshRelay.__new__(module.MeshRelay)
    relay.robot_ids = [f"robot_{i}" for i in range(5)]
    manifest = Path(__file__).resolve().parents[2] / "deploy/cslam/mesh_endpoints.json"
    channels = list(module.MESH_CHANNELS)
    for entry in json.loads(manifest.read_text())["endpoints"]:
        if entry["scope"] == "peer":
            channels.extend(entry["channel"].format(N=i) for i in range(5))
    stats = dict(
        offered_bytes=123456789,
        delivered_bytes=123456789,
        offered_msgs=123456789,
        delivered_msgs=123456789,
        drops=dict(
            disconnected=123456789,
            stale=123456789,
            budget=123456789,
            oversize=123456789,
        ),
    )
    counters = {
        src: {
            dst: {channel: stats for channel in channels}
            for dst in relay.robot_ids
            if dst != src
        }
        for src in relay.robot_ids
    }
    relay.gate = NS(counters=lambda: counters)
    with capture_events() as captured:
        relay._emit_counters(1.0)
    lines = capsys.readouterr().out.splitlines()
    assert lines and all(len(line.encode()) <= 15360 for line in lines)
    restored = {}
    for event in captured:
        src = event["robot_id"]
        assert list(event["payload"]) == [src]
        for dst, values in event["payload"][src].items():
            restored.setdefault(src, {}).setdefault(dst, {}).update(values)
    assert restored == counters
    counters["robot_0"]["robot_1"]["oversize-unit"] = {"extra": "x" * 16385}
    with pytest.raises(ValueError, match="16384"):
        relay._emit_counters(2.0)


def test_mesh_once_per_sim_second_ignores_rejected_snapshots():
    module = _relay_module()
    relay = module.MeshRelay.__new__(module.MeshRelay)
    relay.node = NS(get_logger=lambda: Mock())
    relay.wall_clock = lambda: 1.0
    relay.robot_ids = ["r"]
    relay._event_second = None
    relay.gate = NS(snapshot=None, counters=lambda: {})

    def adopt(snapshot, wall):
        if (
            relay.gate.snapshot is None
            or snapshot["sim_s"] > relay.gate.snapshot["sim_s"]
            or snapshot["epoch"] > relay.gate.snapshot["epoch"]
        ):
            relay.gate.snapshot = snapshot

    relay.gate.update = adopt
    with capture_events() as captured:
        for epoch, stamp in [
            (1, 0.0),
            (1, 0.1),
            (1, 1.0),
            (1, 0.2),
            (1, 1.5),
            (2, 0.0),
        ]:
            relay.on_connectivity(NS(data=json.dumps({"epoch": epoch, "sim_s": stamp})))
    assert [e["stamp"] for e in captured] == [0.0, 1.0, 0.0]


def test_optional_fields_are_not_promoted_to_other_kind_requirements():
    event = envelope(
        "local_request",
        dict(PAYLOADS["local_request"], session_id="s", duration_ms=None, goal_id=None),
    )
    assert validate_event(event) == event


def test_drone_goal_names_its_source():
    payload = dict(source="passed_view", pose=[1.0, 2.0, 1.5], goal=[9.0, 2.0, 1.5])
    event = envelope("drone_goal", payload)
    assert validate_event(event) == event
    shared = envelope("drone_goal", dict(payload, source="shared_frontier"))
    assert validate_event(shared) == shared
    for bad in (
        dict(payload, source="coverage"),
        dict(payload, source="robot_trail"),
        dict(source="none"),
    ):
        with pytest.raises(ValueError):
            validate_event(envelope("drone_goal", bad))


@pytest.mark.parametrize(
    "kind,field,value",
    [
        ("local_plan", "outcome", "done"),
        ("local_plan", "duration_ms", -1),
        ("local_plan", "path_length_m", None),
        ("local_exec", "phase", "accepted"),
        ("local_status", "status", "complete"),
        ("selector_status", "map_revision", True),
        ("splice", "deadline_missed", 1),
        ("selector_cycle", "outcome", "path"),
        ("handover", "phase", "accepted"),
        ("selector_request", "continuation", "true"),
        ("local_request", "pose", None),
    ],
)
def test_c4a_rejects_invalid_canonical_values(kind, field, value):
    event = envelope(kind, dict(PAYLOADS[kind], session_id="s"))
    event["payload"][field] = value
    with pytest.raises(ValueError):
        validate_event(event)


def test_emit_reserves_transport_headroom_but_parser_accepts_contract_limit(capsys):
    event = envelope()
    event["payload"]["reason"] = "x" * 15400
    line = EVENT_PREFIX + json.dumps(event, separators=(",", ":"))
    assert 15360 < len(line.encode()) <= 16384
    assert parse_event_line(line) == event
    with pytest.raises(ValueError, match="transport"):
        emit_event("goal", "r", event["payload"], 1.0)
    assert capsys.readouterr().out == ""
    event["payload"]["reason"] = "x" * 15000
    emit_event("goal", "r", event["payload"], 1.0)
    emitted = capsys.readouterr().out
    assert len(emitted.encode()) + 1023 <= 16384
    assert parse_event_line(emitted)["payload"] == event["payload"]


def test_mesh_fragments_at_transport_budget_not_consumer_limit(capsys):
    module = _relay_module()
    relay = module.MeshRelay.__new__(module.MeshRelay)
    relay.robot_ids = ["r"]
    counters = {
        "r": {
            "peer": {
                channel: {"offered_bytes": 1, "extra": "x" * 7600}
                for channel in ("a", "b")
            }
        }
    }
    relay.gate = NS(counters=lambda: counters)
    event = envelope("mesh", counters)
    assert (
        15360
        < len((EVENT_PREFIX + json.dumps(event, separators=(",", ":"))).encode())
        < 16384
    )
    with capture_events() as captured:
        relay._emit_counters(1.0)
    assert len(captured) == 2
    assert [list(e["payload"]["r"]["peer"]) for e in captured] == [["a"], ["b"]]
    assert all(
        len(line.encode()) <= 15360 for line in capsys.readouterr().out.splitlines()
    )
