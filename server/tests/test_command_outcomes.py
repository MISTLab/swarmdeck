"""Operator clicks cannot disappear at an admission or transport gate."""

import asyncio
from types import SimpleNamespace

import pytest

from swarmdeck_server.api import command_outcomes, gui_socket, state, teleop_routes
from swarmdeck_server.fleet.registry import Registry


@pytest.fixture
def outcomes(monkeypatch):
    messages = []

    async def broadcast(message):
        messages.append(message)

    monkeypatch.setattr(state, "broadcast", broadcast)
    return messages


@pytest.mark.parametrize(
    "guard,reason",
    [
        (None, "disconnected"),
        ("mapping authority missing or stale", "mapping authority"),
    ],
)
def test_registry_refusal_explains_gate(outcomes, guard, reason):
    registry = Registry(command_guard=lambda rid: guard)
    assert not asyncio.run(registry.send("drone", {"type": "explore", "enabled": True}))
    assert reason in outcomes[-1]["reason"]
    assert outcomes[-1]["command_id"]


def test_adapter_admission_not_send_is_acceptance(outcomes):
    registry = Registry()
    sent = []

    async def send(msg):
        sent.append(msg)

    registry.hello(
        {"robot_id": "drone", "capabilities": ["command_ack"]},
        SimpleNamespace(send_json=send),
    )

    async def run():
        assert await registry.send("drone", {"type": "explore", "enabled": True})
        assert not outcomes
        await registry.command_result(
            "drone",
            {
                "command_id": sent[-1]["command_id"],
                "outcome": "refused",
                "reason": "MGG unavailable",
                "operator_epoch": 9,
            },
        )

    asyncio.run(run())
    assert outcomes[-1]["reason"] == "MGG unavailable"
    assert outcomes[-1]["operator_epoch"] == 9
    assert not registry._command_acks


def test_goal_conflict_is_archived_and_visible(outcomes, monkeypatch):
    monkeypatch.setattr(teleop_routes, "navigation_goal_refusal", lambda rid: None)
    monkeypatch.setattr(state, "goal_taken", lambda *a, **kw: "peer")

    async def body():
        return {"x": 1, "y": 2, "explore_if_unknown": True}

    response = asyncio.run(
        teleop_routes.post_robot_goal("drone", SimpleNamespace(json=body))
    )
    assert response.status_code == 409
    assert outcomes[-1]["outcome"] == "refused"
    assert "assigned to peer" in outcomes[-1]["reason"]


def test_explore_on_delivery_failure_alerts(outcomes, monkeypatch):
    registry = Registry()
    registry.hello({"robot_id": "drone", "capabilities": ["explore"]}, None)
    monkeypatch.setattr(state, "registry", registry)
    monkeypatch.setattr(state, "CONFIG", {})
    asyncio.run(gui_socket.handle_gui_message({"type": "start_explore"}))
    assert any(
        m.get("type") == "command_result" and m["outcome"] == "not_delivered"
        for m in outcomes
    )
    assert any(
        "did not reach drone" in m.get("alert", {}).get("message", "") for m in outcomes
    )


def test_unacknowledged_send_reports_delivery_uncertainty(outcomes):
    registry = Registry()

    async def send(msg):
        pass

    registry.hello(
        {"robot_id": "drone", "capabilities": ["command_ack"]},
        SimpleNamespace(send_json=send),
    )

    async def run():
        await registry.send("drone", {"type": "explore", "enabled": True})
        timer, _command = next(iter(registry._command_acks.values()))
        expire = timer._callback
        timer.cancel()
        expire()  # deterministic expiry, without a 10 s sleep
        await asyncio.sleep(0)

    asyncio.run(run())
    assert outcomes[-1]["outcome"] == "not_delivered"
    assert "unconfirmed" in outcomes[-1]["reason"]
    assert not registry._command_acks


def test_cancelled_send_is_not_accepted(outcomes):
    registry = Registry()

    async def send(msg):
        raise asyncio.CancelledError

    registry.hello(
        {"robot_id": "drone", "capabilities": ["command_ack"]},
        SimpleNamespace(send_json=send),
    )
    with pytest.raises(asyncio.CancelledError):
        asyncio.run(registry.send("drone", {"type": "explore", "enabled": True}))
    assert outcomes[-1]["outcome"] == "not_delivered"
    assert "superseded" in outcomes[-1]["reason"]
    assert not registry._command_acks


def test_legacy_adapter_reports_sent_without_ack_timer(outcomes):
    registry = Registry()

    async def send(msg):
        pass

    registry.hello({"robot_id": "drone"}, SimpleNamespace(send_json=send))
    assert asyncio.run(registry.send("drone", {"type": "explore", "enabled": True}))
    assert not registry._command_acks
    assert outcomes[-1]["outcome"] == "sent"


def test_each_send_has_unique_id_and_parent_correlation(outcomes):
    registry = Registry()
    sent = []

    async def send(msg):
        sent.append(msg)

    registry.hello(
        {"robot_id": "drone", "capabilities": ["command_ack"]},
        SimpleNamespace(send_json=send),
    )

    async def run():
        token = command_outcomes.current_command.set("click")
        try:
            for kind in ["stop", "cancel_goal"]:
                await registry.send("drone", {"type": kind})
            assert len(registry._command_acks) == 2
            for msg in sent:
                await registry.command_result(
                    "drone", {**msg, "outcome": "accepted", "reason": "ok"}
                )
        finally:
            command_outcomes.current_command.reset(token)

    asyncio.run(run())
    assert len({m["command_id"] for m in sent}) == 2
    assert all(m["request_id"] == "click" for m in sent)
    assert all(m["request_id"] == "click" for m in outcomes)


def test_drive_stream_has_no_per_packet_events_or_timers(outcomes, monkeypatch):
    registry = Registry()
    records = []
    monkeypatch.setattr(command_outcomes, "record", lambda *args: records.append(args))

    async def send(msg):
        await registry.command_result(
            "drone", {**msg, "outcome": "accepted", "reason": "ok"}
        )

    registry.hello(
        {"robot_id": "drone", "capabilities": ["command_ack"]},
        SimpleNamespace(send_json=send),
    )

    async def run():
        for speed in [1, 1, 0.5, 0, 0]:
            await registry.send("drone", {"type": "drive", "linear": speed})
        assert not registry._command_acks

    asyncio.run(run())
    assert len(outcomes) == 2
    assert len(records) == 4


@pytest.mark.parametrize(
    "action,caps,reason", [("bogus", ["flight"], "invalid"), ("takeoff", [], "support")]
)
def test_gui_flight_refusals_are_immediate(outcomes, monkeypatch, action, caps, reason):
    from swarmdeck_server.api import map_routes

    registry = Registry()
    registry.hello({"robot_id": "drone", "capabilities": caps}, None)
    monkeypatch.setattr(state, "registry", registry)
    monkeypatch.setattr(map_routes, "robot_command_error", lambda rid: None)
    monkeypatch.setattr(state, "is_robot_enabled", lambda *args: True)
    asyncio.run(
        gui_socket.handle_gui_message(
            {"type": "flight_command", "robot_id": "drone", "action": action}
        )
    )
    assert outcomes[-1]["outcome"] == "refused"
    assert reason in outcomes[-1]["reason"]


def test_http_transport_failure_has_one_terminal_outcome(outcomes, monkeypatch):
    registry = Registry()
    registry.hello({"robot_id": "drone"}, None)
    monkeypatch.setattr(state, "registry", registry)
    from swarmdeck_server.api import map_routes

    monkeypatch.setattr(map_routes, "robot_command_error", lambda rid: None)

    async def body():
        return {"linear": 1}

    response = asyncio.run(
        teleop_routes.post_robot_drive("drone", SimpleNamespace(json=body))
    )
    assert response.status_code == 502
    assert len(outcomes) == 1
    assert outcomes[0]["outcome"] == "not_delivered"


def test_drive_refusal_then_admission_has_new_stream_ack(outcomes):
    from adapters.session import dispatch_command

    registry = Registry()
    bridge = SimpleNamespace(
        id="drone", drive=lambda *args: None, drive_refusal=lambda: "not flying"
    )

    async def send(msg):
        async def acknowledge(result):
            await registry.command_result("drone", result)

        await dispatch_command(bridge, msg, asyncio.get_running_loop(), acknowledge)

    registry.hello(
        {"robot_id": "drone", "capabilities": ["command_ack"]},
        SimpleNamespace(send_json=send),
    )

    async def run():
        await registry.send("drone", {"type": "drive", "linear": 1})
        bridge.drive_refusal = lambda: None
        await registry.send("drone", {"type": "drive", "linear": 1})
        await registry.send("drone", {"type": "drive", "linear": 0})
        assert not registry._command_acks

    asyncio.run(run())
    assert [r["outcome"] for r in outcomes] == ["refused", "accepted", "accepted"]


@pytest.mark.parametrize("transport", ["gui", "http"])
def test_drive_stream_wrappers_do_not_journal_each_packet(
    outcomes, monkeypatch, transport
):
    from adapters.session import dispatch_command
    from swarmdeck_server.api import map_routes

    registry = Registry()
    records, generic_events = [], []
    bridge = SimpleNamespace(id="drone", drive=lambda *args: None)

    async def send(msg):
        async def acknowledge(result):
            await registry.command_result("drone", result)

        await dispatch_command(bridge, msg, asyncio.get_running_loop(), acknowledge)

    registry.hello(
        {"robot_id": "drone", "capabilities": ["command_ack", "navigate"]},
        SimpleNamespace(send_json=send),
    )
    monkeypatch.setattr(state, "registry", registry)
    monkeypatch.setattr(state, "is_robot_enabled", lambda *args: True)
    monkeypatch.setattr(map_routes, "robot_command_error", lambda rid: None)
    monkeypatch.setattr(command_outcomes, "record", lambda *args: records.append(args))
    monkeypatch.setattr(state.events, "log", lambda *args: generic_events.append(args))

    async def run():
        for speed in [1, 1, 0.5, 0, 0]:
            payload = {"linear": speed, "angular": 0}
            if transport == "gui":
                await gui_socket.handle_gui_message(
                    {"type": "drive", "robot_id": "drone", "payload": payload}
                )
            else:

                async def body():
                    return payload

                await teleop_routes.post_robot_drive(
                    "drone", SimpleNamespace(json=body)
                )

    asyncio.run(run())
    assert len(outcomes) == 2
    assert len(records) == 4
    assert not generic_events
