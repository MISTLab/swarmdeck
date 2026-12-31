"""Unit tests for ground-station comms gating, detection buffering, and debug override."""

from __future__ import annotations

import asyncio
import json
from types import SimpleNamespace as NS

import pytest

from adapters import network_quality, session
from adapters.mesh_transport import COMMS_MODE_TOPIC, MeshGate


class _FakeBridge:
    def __init__(self, *, connected: bool = True) -> None:
        self.id = "robot_0"
        self.t0 = 0.0
        self.navigation_frame = "robot_0/odom"
        self.connected = connected
        self.applied_comms: list[dict] = []
        self.stopped_teleop = 0
        self.telemetry_sent_notes = 0
        self.dispatched_stops = 0
        self._detections: list[dict] | None = None
        self.cfg = {
            "rates": {
                "state_hz": 50.0,
                "camera_period_s": 0.0,
                "settings_period_s": 999.0,
            }
        }

    def ground_station_connected(self) -> bool:
        return self.connected

    def apply_comms_settings(self, msg: dict) -> None:
        self.applied_comms.append(msg)
        if msg.get("comms_perfect_debug"):
            self.connected = True

    def stop_teleop(self) -> None:
        self.stopped_teleop += 1

    def note_ground_telemetry_sent(self) -> None:
        self.telemetry_sent_notes += 1

    def state(self) -> dict:
        return {
            "type": "robot_state",
            "robot_id": self.id,
            "pose": {"x": 1.0, "y": 2.0, "yaw": 0.0},
            "mode": "explore",
            "nav_status": "active",
            "goal": None,
            "planned_path": [],
        }

    def stop(self) -> None:
        self.dispatched_stops += 1

    def process_camera(self) -> None:
        pass

    def take_detections(self):
        out = self._detections
        self._detections = None
        return out


class _FakeWs:
    def __init__(self, messages: list[dict]) -> None:
        self._messages = [json.dumps(m) for m in messages]

    def __aiter__(self):
        return self

    async def __anext__(self):
        if not self._messages:
            raise StopAsyncIteration
        return self._messages.pop(0)


def test_rx_drops_operator_commands_when_disconnected_but_applies_comms_settings():
    bridge = _FakeBridge(connected=False)
    ws = _FakeWs(
        [
            {"type": "stop", "command_id": "c1"},
            {
                "type": "comms_settings",
                "comms_perfect_debug": True,
                "comms_disconnect_explore_s": 12,
                "comms_reconnect_wait_s": 7,
            },
            {"type": "stop", "command_id": "c2"},
        ]
    )
    sent = []

    async def send(payload):
        sent.append(payload)

    asyncio.run(session._rx(bridge, ws, send))
    # First stop dropped while disconnected; comms_settings applied out-of-band;
    # second stop delivered once perfect_debug restored connectivity.
    assert len(bridge.applied_comms) == 1
    assert bridge.applied_comms[0]["comms_perfect_debug"] is True
    assert bridge.dispatched_stops == 1


def test_tx_state_suppresses_telemetry_and_stops_teleop_on_disconnect():
    bridge = _FakeBridge(connected=False)
    sent = []

    async def send(payload):
        sent.append(payload)

    async def run():
        task = asyncio.create_task(session._tx_state(bridge, send, bridge.cfg))
        await asyncio.sleep(0.06)
        assert sent == []
        assert bridge.stopped_teleop == 1
        assert bridge.telemetry_sent_notes == 0

        bridge.connected = True
        await asyncio.sleep(0.06)
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass

    asyncio.run(run())
    assert len(sent) >= 1
    assert bridge.telemetry_sent_notes >= 1


def test_tx_camera_buffers_detections_while_disconnected_and_flushes_on_reconnect():
    bridge = _FakeBridge(connected=False)
    bridge._detections = [{"id": "d1", "class": "rubber_duck", "score": 0.9}]
    sent = []

    async def send(payload):
        sent.append(payload)

    async def run():
        task = asyncio.create_task(session._tx_camera(bridge, send, bridge.cfg))
        await asyncio.sleep(0.05)
        assert sent == []
        assert getattr(bridge, "_pending_detection_batches", 0) == 1

        bridge.connected = True
        await asyncio.sleep(0.05)
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass

    asyncio.run(run())
    assert len(sent) == 1
    assert sent[0]["items"][0]["class"] == "rubber_duck"
    assert getattr(bridge, "_pending_detection_batches", 0) == 0


def test_mesh_gate_perfect_override_bypasses_disconnect_and_budget():
    gate = MeshGate(["robot_0", "robot_1"])
    # Without any snapshot, normal mode drops as stale.
    assert gate.allow("robot_0", "robot_1", 1000, "peer_poses", 1.0, 1.0) is False

    # With perfect_override enabled, valid pairs always deliver regardless of snapshot/budget.
    gate.perfect_override = True
    assert gate.allow("robot_0", "robot_1", 10_000_000, "peer_poses", 1.0, 1.0) is True
    # Unknown IDs remain rejected.
    assert gate.allow("robot_0", "ghost", 10, "peer_poses", 1.0, 1.0) is False
    counters = gate.counters()
    assert counters["robot_0"]["robot_1"]["peer_poses"]["delivered_msgs"] == 1
    assert counters["robot_0"]["robot_1"]["peer_poses"]["delivered_bytes"] == 10_000_000


def test_mesh_network_quality_perfect_override():
    q = network_quality.mesh_network_quality(
        None, "robot_0", 1.0, 2.0, 1.5, perfect_override=True
    )
    assert q["connected_to_base"] is True
    assert q["quality_pct"] == 100.0
    assert q["hops"] == 1
    assert q["rate_mbps"] == 300.0
    assert q["source"] == "perfect_debug"
    assert q["reason"] is None
    assert "/mesh/" in COMMS_MODE_TOPIC
