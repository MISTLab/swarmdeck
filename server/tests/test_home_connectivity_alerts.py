import asyncio
import json
import os
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from adapters.home_connectivity import HomeConnectivity
from adapters.runtime import AdapterTelemetryMixin
from swarmdeck_server.api import state as app
from swarmdeck_server.fleet.registry import Registry


def wire_messages():
    path = os.environ.get("P2_HOME_ALERT_WIRE")
    if path:
        return json.loads(Path(path).read_text())
    base = dict(
        deployment_frame="deployment:test",
        component_id="component:test",
        map_epoch=1,
        mapping_graph_revision=0,
        geometry_revision="a" * 64,
        solution_order=[7, 3],
        solution_origin=1,
    )
    return [
        dict(base, status=status, reason=reason)
        for status, reason in (
            ("pending", "awaiting_current_home_evidence"),
            ("available", "recorded_home_connected"),
            ("lost", "home_anchor_unavailable"),
            ("pending", "awaiting_current_home_evidence"),
            ("available", "recorded_home_connected"),
        )
    ]


@pytest.mark.parametrize("robot_type", ["ground", "drone"])
def test_native_wire_through_adapter_registry_and_operator(monkeypatch, robot_type):
    wire = wire_messages()
    base = wire[0]
    authority = dict(
        mission_id=base["deployment_frame"].removeprefix("deployment:"),
        component_id=base["component_id"],
        map_epoch=base["map_epoch"],
        mapping_graph_revision=base["mapping_graph_revision"],
        geometry_revision=base["geometry_revision"],
        solution_order=base["solution_order"],
        solution_origin=base["solution_origin"],
    )
    reader = NS(current=lambda: authority)
    reader.home_connectivity = HomeConnectivity(reader)
    bridge = NS(
        id="home-test",
        t0=0,
        map_pose=lambda: {"x": 0, "y": 0, "yaw": 0},
        battery=90,
        mode="explore",
        nav_status="active",
        goal=None,
        cfg={},
        exploration=NS(active=True, status="exploring"),
        _mapping_authority=reader,
    )
    registry = Registry()
    registry.hello({"robot_id": bridge.id, "robot_type": robot_type}, object())
    sent = []

    async def broadcast(value):
        sent.append(value)

    monkeypatch.setattr(app, "broadcast", broadcast)
    monkeypatch.setattr(app, "events", NS(log=lambda *args: None))
    monkeypatch.setattr(app, "_alerts", {})
    monkeypatch.setattr(app, "_alert_suppress_until", {})
    alert_id = "home_route_home-test"
    for index, message in enumerate(wire):
        reader.home_connectivity.receive(NS(data=json.dumps(message)))
        for _ in range(2):  # Repeated telemetry does not repeat an alert.
            telemetry = AdapterTelemetryMixin.state(bridge)
            robot = registry.update_state(telemetry)
            asyncio.run(app.sync_home_connectivity_alert(robot))
            assert robot.mode == "explore" and robot.nav_status == "active"
        assert (alert_id in app._alerts) == (index in (2, 3))
    assert [event["type"] for event in sent] == ["alert", "alert_clear"]
    assert sent[0]["alert"]["detail"] == "home_anchor_unavailable"
    assert "Exploration remains enabled" in sent[0]["alert"]["message"]


def test_authority_change_cannot_raise_old_loss_or_fake_recovery():
    current = dict(
        mission_id="test",
        component_id="component:test",
        map_epoch=1,
        mapping_graph_revision=0,
        geometry_revision="a" * 64,
        solution_order=[7, 3],
        solution_origin=1,
    )
    reader = NS(current=lambda: current)
    home = HomeConnectivity(reader)
    loss = wire_messages()[2]
    # Normalize fixture authority so this test is independent of optional native export.
    loss = dict(
        loss,
        deployment_frame="deployment:test",
        component_id="component:test",
        map_epoch=1,
        mapping_graph_revision=0,
        geometry_revision="a" * 64,
        solution_order=[7, 3],
        solution_origin=1,
    )
    home.receive(NS(data=json.dumps(loss)))
    assert home.status()["status"] == "lost"
    current["solution_origin"] = 0
    assert home.status()["pending_verification"] is True
    home.receive(NS(data=json.dumps(dict(loss, status="available"))))
    assert home.status()["status"] == "lost"  # Stale recovery is refused.
    home.receive(NS(data=json.dumps(dict(loss, status="available", solution_origin=0))))
    assert home.status()["status"] == "available"
    home.receive(NS(data=json.dumps(loss)))
    assert home.status() is None  # Stale loss cannot re-raise.
    current["mission_id"] = "new-mission"
    assert home.status() is None
    current["mission_id"] = "test"
    current["map_epoch"] = 2
    assert home.status() is None
