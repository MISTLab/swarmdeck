import asyncio
import json
from types import SimpleNamespace as NS

from adapters.coverage_exchange import decode_snapshot
from swarmdeck_server.api import state as app
from swarmdeck_server.fleet.registry import Registry


def test_validated_failure_list_reaches_operator_and_correction_withdraws_it(
    monkeypatch,
):
    cell = dict(x=2, y=-3, z=0, layer="ground")
    failures = [
        dict(
            robot_type=kind,
            source_robot=kind + 1,
            reason="no_local_progress",
            terminal=True,
            planner_epoch=11,
            attempt_sequence=6,
        )
        for kind in range(3)
    ]
    payload = dict(
        version=1,
        source_robot=1,
        robot_type=0,
        boot=11,
        sequence=4,
        deployment_frame="deployment:test",
        offers=[],
        results=[],
        cells=[
            dict(cell=cell, state="unreachable", eligible_types=7, failures=failures)
        ],
    )
    validated = decode_snapshot(json.dumps(payload))
    registry = Registry()
    registry.hello({"robot_id": "robot_0", "robot_type": "ground"}, object())
    messages = []

    async def broadcast(value):
        messages.append(value)

    monkeypatch.setattr(app, "broadcast", broadcast)
    monkeypatch.setattr(app, "events", NS(log=lambda *args: None))
    monkeypatch.setattr(app, "_alerts", {})
    monkeypatch.setattr(app, "_alert_suppress_until", {})
    for _ in range(2):
        robot = registry.update_state(
            dict(
                robot_id="robot_0",
                mode="explore",
                nav_status="active",
                coverage_attempts={
                    "cells": validated["cells"],
                    "deployment_frame": validated["deployment_frame"],
                },
            )
        )
        asyncio.run(app.sync_coverage_attempt_alert(robot))
    assert len(messages) == 1
    alert = messages[0]["alert"]
    assert all(name in alert["message"] for name in ("Bunker", "Scout", "Spot"))
    assert "ground (2, -3, 0)" in alert["message"]
    assert json.loads(alert["detail"])[0]["failures"] == failures
    assert robot.mode == "explore" and robot.nav_status == "active"
    robot = registry.update_state(dict(robot_id="robot_0", coverage_attempts=None))
    asyncio.run(app.sync_coverage_attempt_alert(robot))
    assert messages[-1]["type"] == "alert_clear"


def test_malformed_operator_cell_does_not_interrupt_robot_state_processing(monkeypatch):
    sent = []

    async def raise_alert(*args, **kwargs):
        sent.append(args)

    monkeypatch.setattr(app, "raise_alert", raise_alert)
    for cells in (
        [None],
        [{"state": "unreachable"}],
        [{"state": "unreachable", "cell": {}, "failures": [None]}],
    ):
        robot = NS(robot_id="robot_0", coverage_attempts={"cells": cells})
        asyncio.run(app.sync_coverage_attempt_alert(robot))
    assert sent == []


def test_native_offer_result_wire_through_mesh_and_operator(monkeypatch):
    import os
    import sys
    from pathlib import Path
    import pytest
    from adapters.coverage_exchange import CoverageExchange
    from adapters.mesh_transport import PeerTransport, mesh_rx_topic
    from adapters.runtime import AdapterTelemetryMixin

    fixture = os.environ.get("P2_COVERAGE_ATTEMPT_WIRE")
    if not fixture:
        pytest.skip("native wire fixture is supplied by the native integration gate")
    wire = json.loads(Path(fixture).read_text())
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=NS))

    class Node:
        def __init__(self):
            self.sent, self.callbacks = {}, {}

        def create_publisher(self, _type, topic, _depth):
            self.sent.setdefault(topic, [])
            return NS(publish=self.sent[topic].append)

        def create_subscription(self, _type, topic, callback, _depth):
            self.callbacks[topic] = callback
            return callback

    names = ["robot_0", "robot_1", "robot_2"]
    bridges = []
    for name, key in zip(names, ("offer", "scout_result", "spot_result")):
        native = wire[key]
        node = Node()
        bridge = NS(
            id=name,
            node=node,
            t0=0,
            map_pose=lambda: {"x": 0, "y": 0, "yaw": 0},
            battery=90,
            mode="explore",
            nav_status="active",
            goal=None,
            cfg={},
            exploration=NS(active=True, status="exploring"),
        )
        bridge.peer_transport = PeerTransport(node, name, names, mesh=True)
        current = dict(
            mission_id=native["deployment_frame"].removeprefix("deployment:"),
            component_id=native["component_id"],
            geometry_revision=native["geometry_revision"],
            map_epoch=native["evidence"]["map_epoch"],
            solution_order=native["evidence"]["solution_order"],
            solution_origin=native["evidence"]["solution_origin"],
        )
        reader = NS(bridge=bridge, current=lambda current=current: current)
        bridge._mapping_authority = reader
        reader.coverage_exchange = CoverageExchange(reader)
        reader.coverage_exchange.receive_local(NS(data=json.dumps(native)))
        bridges.append(bridge)
    for sender, recipient, key in (
        (0, 1, "offer"),
        (0, 2, "offer"),
        (1, 0, "scout_result"),
        (2, 0, "spot_result"),
    ):
        message = bridges[sender].node.sent[
            f"/swarmdeck/mesh/tx/{names[sender]}/coverage_link"
        ][-1]
        receiver = bridges[recipient].node
        receiver.callbacks[
            mesh_rx_topic(names[recipient], names[sender], "coverage_link")
        ](message)
        assert (
            json.loads(
                receiver.sent[f"/{names[recipient]}/mgg/coverage_peer_state"][-1].data
            )
            == wire[key]
        )
    bridge = bridges[0]
    bridge._mapping_authority.coverage_exchange.receive_operator(
        NS(data=json.dumps(wire["operator"]))
    )
    telemetry = AdapterTelemetryMixin.state(bridge)
    assert telemetry["coverage_attempts"]["cells"] == wire["operator"]["cells"]
    registry = Registry()
    registry.hello({"robot_id": bridge.id, "robot_type": "ground"}, object())
    robot = registry.update_state(telemetry)
    messages = []

    async def broadcast(message):
        messages.append(message)

    monkeypatch.setattr(app, "broadcast", broadcast)
    monkeypatch.setattr(app, "events", NS(log=lambda *args: None))
    monkeypatch.setattr(app, "_alerts", {})
    monkeypatch.setattr(app, "_alert_suppress_until", {})
    asyncio.run(app.sync_coverage_attempt_alert(robot))
    assert json.loads(messages[0]["alert"]["detail"]) == wire["operator"]["cells"]
    assert robot.nav_status == "active" and robot.mode == "explore"
