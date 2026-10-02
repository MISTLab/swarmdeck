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

    registry.hello({"robot_id": "drone"}, SimpleNamespace(send_json=send))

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

    registry.hello({"robot_id": "drone"}, SimpleNamespace(send_json=send))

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

    registry.hello({"robot_id": "drone"}, SimpleNamespace(send_json=send))
    with pytest.raises(asyncio.CancelledError):
        asyncio.run(registry.send("drone", {"type": "explore", "enabled": True}))
    assert outcomes[-1]["outcome"] == "not_delivered"
    assert "superseded" in outcomes[-1]["reason"]
    assert not registry._command_acks
