"""Focused backend contracts that survived the navigation/map consolidation."""

from __future__ import annotations

import asyncio
import math
import threading
import time

import pytest
from fastapi.testclient import TestClient

from swarmdeck_server.api.state import (
    load_config,
    map_service,
    review_store,
    robot_state,
    settings_store,
    state_loop_tick,
)
from swarmdeck_server.api.app import app
from swarmdeck_server.api.adapter_socket import handle_adapter_message
from swarmdeck_server.api.gui_socket import handle_gui_message
from swarmdeck_server.fleet.registry import Registry
from swarmdeck_server.fleet.registry import registry as app_registry


@pytest.fixture(autouse=True)
def _cfg(monkeypatch, tmp_path):
    load_config()
    monkeypatch.setattr(settings_store, "path", tmp_path / "settings.json")
    monkeypatch.setattr(settings_store, "value", settings_store.validate({}))
    from swarmdeck_server.api import state as app_module

    monkeypatch.setattr(app_module, "REVIEW_PATH", tmp_path / "detections.json")
    review_store.reset()
    map_service.reset_robot()
    app_registry.robots.clear()
    app_registry._sinks.clear()
    app_module._gui_clients.clear()
    app_module._state_loop_cache.clear()
    app_module._alerts.clear()
    yield
    app_registry.robots.clear()
    app_registry._sinks.clear()
    map_service.reset_robot()
    review_store.reset()
    app_module._gui_clients.clear()
    app_module._state_loop_cache.clear()
    app_module._alerts.clear()


def test_compact_fleet_retains_every_identity_and_conflicting_mission(monkeypatch):
    from swarmdeck_server.api import state

    robots = [
        dict(
            robot_id="robot_0",
            adapter="adapter_sim/1",
            online=True,
            live_mapping=dict(mission_id="a", pose={"x": 1}),
            peer_slam=dict(mission_id="b", closures=["x"] * 2000),
        ),
        dict(robot_id="other", adapter="hardware", online=False),
    ]
    monkeypatch.setattr(state, "fleet_snapshot", lambda: robots)
    with TestClient(app) as client:
        full = client.get("/api/fleet")
        short = client.get("/api/fleet?identity_only=true")
        assert short.status_code == 200
        assert short.json()["robots"] == [
            dict(
                robot_id="robot_0",
                adapter="adapter_sim/1",
                online=True,
                live_mapping=dict(mission_id="a"),
                peer_slam=dict(mission_id="b"),
            ),
            robots[1],
        ]
        assert len(short.content) < len(full.content)
        assert full.json() == client.get("/api/fleet").json() == {"robots": robots}
        assert client.get("/api/fleet?identity_only=bad").status_code == 422


def test_registry_preserves_capabilities_frame_and_footprint():
    reg = Registry()
    footprint = [[0.5, 0.3], [0.5, -0.3], [-0.5, -0.3], [-0.5, 0.3]]
    robot = reg.hello(
        {
            "robot_id": "r0",
            "robot_type": "spot",
            "capabilities": ["navigate", "map"],
            "footprint_radius": 0.6,
            "footprint": footprint,
        },
        sink=None,
    )

    assert reg.can("r0", "navigate")
    assert not reg.can("r0", "camera")
    assert robot.coordinate_frame == "local"
    assert robot.footprint == footprint
    assert robot.to_state()["footprint"] == footprint


def test_robot_state_network_sample_is_stored_at_the_same_pose():
    app_registry.hello({"robot_id": "r0", "capabilities": ["network"]}, sink=None)
    asyncio.run(
        handle_adapter_message(
            {
                "type": "robot_state",
                "robot_id": "r0",
                "pose": {"x": 2.5, "y": -3.0, "yaw": 0.1},
                "network": {
                    "interface": "wlan0",
                    "quality_pct": 42.0,
                    "rssi_dbm": -69.0,
                },
            },
            None,
        )
    )

    state = app_registry.robots["r0"].to_state()
    assert state["network"]["rssi_dbm"] == -69.0
    snapshot = map_service.network_snapshot("r0")
    assert snapshot is not None
    assert snapshot["type"] == "network_patch"
    assert snapshot["robot_id"] == "r0"
    assert snapshot["w"] == snapshot["width"]
    assert snapshot["h"] == snapshot["height"]


def test_network_patch_skips_when_revision_has_not_changed():
    assert map_service.ingest_network_sample("r0", 0.0, 0.0, 50.0)
    first = map_service.take_network_patch("r0")
    assert first is not None
    assert map_service.take_network_patch("r0") is None
    assert map_service.ingest_network_sample("r0", 0.5, 0.0, 60.0)
    second = map_service.take_network_patch("r0")
    assert second is not None
    assert second["seq"] == first["seq"] + 1


def test_stop_all_reaches_every_registered_robot(monkeypatch):
    from swarmdeck_server.api import state as app_module

    registry = Registry()
    for robot_id in ("r0", "r1"):
        registry.hello({"robot_id": robot_id}, sink=None)
    sent = []

    async def send(robot_id, message):
        sent.append((robot_id, message))
        return True

    monkeypatch.setattr(app_module, "registry", registry)
    monkeypatch.setattr(registry, "send", send)
    asyncio.run(handle_gui_message({"type": "stop_all"}))

    assert {robot_id for robot_id, _ in sent} == {"r0", "r1"}
    assert all(message["type"] == "stop" for _, message in sent)


def test_robot_state_leaves_already_merged_pose_untouched():
    state = {"pose": {"x": 4.0, "y": -2.0, "z": 1.5, "yaw": 0.2}}

    class MergedRobot:
        coordinate_frame = "merged"
        robot_id = "r0"

        def to_state(self):
            return dict(state)

    assert robot_state(MergedRobot()) == state


def test_robot_state_navigation_transform_carries_the_placement_height():
    map_service.set_transform("r0", 4.0, -2.0, math.pi / 2, z=1.5)
    robot = app_registry.hello({"robot_id": "r0"}, sink=None)
    robot.pose = {"x": 2.0, "y": 1.0, "z": -0.25, "yaw": -0.4}
    robot.nav_status = "active"
    robot.global_planned_path = [{"x": 2.0, "y": 1.0, "z": -0.25}]

    state = robot_state(robot)

    assert state["navigation_transform"] == pytest.approx(
        {"x": 4.0, "y": -2.0, "z": 1.5, "yaw": math.pi / 2}
    )
    assert state["pose"] == pytest.approx(
        {"x": 3.0, "y": 0.0, "z": 1.25, "yaw": math.pi / 2 - 0.4}
    )
    assert state["global_planned_path"] == [
        pytest.approx({"x": 3.0, "y": 0.0, "z": 1.25})
    ]


def test_robot_state_drops_live_mapping_duplicate_paths():
    robot = app_registry.hello({"robot_id": "r0"}, sink=None)
    robot.nav_status = "active"
    robot.goal = {"x": 1.0, "y": 2.0}
    robot.global_planned_path = [{"x": 0.0, "y": 0.0}]
    robot.planned_path = robot.global_planned_path
    robot.live_mapping = {
        "mission_id": "m",
        "planned_path": [{"x": 99.0, "y": 99.0}],
        "global_planned_path": [{"x": 99.0, "y": 99.0}],
        "local_planned_path": [{"x": 99.0, "y": 99.0}],
        "authority_age_s": 0.1,
    }

    state = robot.to_state()

    assert state["planned_path"] == [{"x": 0.0, "y": 0.0}]
    assert "planned_path" not in state["live_mapping"]
    assert "global_planned_path" not in state["live_mapping"]
    assert "local_planned_path" not in state["live_mapping"]


def test_map_status_reports_deployment_transforms_and_roundtrips_pose():
    # The public optimized-map header remains SE(2), while the canonical
    # placement used by 3D composition retains the surveyed start height.
    map_service.set_transform("r0", 4.0, -2.0, math.pi / 2, z=1.5)

    with TestClient(app) as client:
        response = client.get("/api/map/status")

    assert response.status_code == 200
    payload = response.json()
    assert payload["transforms"]["r0"] == {
        "x": 4.0,
        "y": -2.0,
        "yaw": math.pi / 2,
    }
    assert "r0" in payload["members"]
    local = {"x": 2.0, "y": 1.0, "z": -0.25, "yaw": -0.4}
    world = map_service.robot_to_world("r0", local)
    assert world == pytest.approx(
        {"x": 3.0, "y": 0.0, "z": 1.25, "yaw": math.pi / 2 - 0.4}
    )
    assert map_service.world_to_robot("r0", world) == pytest.approx(local)


def test_state_loop_sends_changes_and_one_hz_keepalive(monkeypatch):
    from swarmdeck_server.api import state as app_module

    sent = []

    async def capture(message):
        sent.append(message)

    monkeypatch.setattr(app_module, "broadcast", capture)
    app_module._gui_clients.add(object())
    robot = app_registry.hello({"robot_id": "r0"}, sink=None)

    asyncio.run(state_loop_tick(now=10.0))
    asyncio.run(state_loop_tick(now=10.2))
    robot.pose = {"x": 1.0, "y": 0.0, "yaw": 0.0}
    asyncio.run(state_loop_tick(now=10.4))
    asyncio.run(state_loop_tick(now=11.4))

    assert [message["pose"]["x"] for message in sent] == [0.0, 1.0, 1.0]


def test_state_loop_refreshes_authority_age_only_on_keepalive(monkeypatch):
    from swarmdeck_server.api import state as app_module

    sent = []

    async def capture(message):
        sent.append(message)

    monkeypatch.setattr(app_module, "broadcast", capture)
    app_module._gui_clients.add(object())
    robot = app_registry.hello({"robot_id": "r0"}, sink=None)
    robot.live_mapping = {"authority_age_s": 0.18}
    asyncio.run(state_loop_tick(now=10.0))
    robot.live_mapping = {"authority_age_s": 0.99}
    asyncio.run(state_loop_tick(now=10.2))
    assert len(sent) == 1
    asyncio.run(state_loop_tick(now=11.0))
    assert [msg["live_mapping"]["authority_age_s"] for msg in sent] == [0.18, 0.99]


def test_robot_state_sends_the_authority_age_at_send_time():
    # A parked, healthy robot resends an identical authority; a silent one's
    # stored authority is merely repeated by the keep-alive. Only this age,
    # computed when the message is sent, tells the browser which is which.
    robot = app_registry.hello({"robot_id": "r0"}, sink=None)
    robot.live_mapping = {"authority_age_s": 0.2}
    robot.live_mapping_received_at = time.monotonic() - 1.5
    live = robot_state(robot)["live_mapping"]
    assert live["authority_age_s"] == 0.2
    assert 1.7 <= live["telemetry_age_s"] < 2.5
    robot.live_mapping_received_at = time.monotonic()
    assert robot_state(robot)["live_mapping"]["telemetry_age_s"] < 0.5


@pytest.mark.parametrize("move_cm", [False, True], ids=["parked", "one_cm_move"])
def test_state_loop_ignores_float_noise_but_sends_motion(monkeypatch, move_cm):
    from swarmdeck_server.api import state as app_module

    sent = []

    async def capture(message):
        sent.append(message)

    monkeypatch.setattr(app_module, "broadcast", capture)
    app_module._gui_clients.add(object())
    robot = app_registry.hello({"robot_id": "r0"}, sink=None)
    original_y = 2.5337561943629553e-05
    noisy_y = 2.5337561943629543e-05
    robot.live_mapping = {
        "authority_age_s": 0.18,
        "pose": {"x": 0.0, "y": original_y, "yaw": 0.0},
    }
    robot.pose = {"x": 0.0, "y": original_y, "yaw": 0.0}
    robot.footprint = [[original_y, 0.0]]
    asyncio.run(state_loop_tick(now=10.0))
    robot.live_mapping = {
        "authority_age_s": 0.99,
        "pose": {"x": 0.0, "y": noisy_y, "yaw": -1e-20},
    }
    robot.pose = {"x": 0.0, "y": noisy_y, "yaw": -1e-20}
    robot.footprint = [[noisy_y, -1e-20]]
    asyncio.run(state_loop_tick(now=10.2))
    assert len(sent) == 1

    if move_cm:
        robot.pose = {"x": 0.01, "y": noisy_y, "yaw": 0.0}
        asyncio.run(state_loop_tick(now=10.4))
        assert len(sent) == 2
        assert sent[-1]["pose"]["x"] == 0.01
        assert sent[-1]["pose"]["y"] == noisy_y
    else:
        asyncio.run(state_loop_tick(now=10.8))
        assert len(sent) == 1
        asyncio.run(state_loop_tick(now=11.0))
        assert len(sent) == 2
        sent_live = dict(sent[-1]["live_mapping"])
        del sent_live["telemetry_age_s"]
        assert sent_live == robot.live_mapping
        assert sent[-1]["footprint"] == [[noisy_y, -1e-20]]
    assert sent[0]["live_mapping"]["pose"]["y"] == original_y


def test_state_loop_skips_robot_state_without_gui_clients(monkeypatch):
    from swarmdeck_server.api import state as app_module

    def should_not_build(_robot):
        raise AssertionError("robot_state should not be built without GUI clients")

    monkeypatch.setattr(app_module, "robot_state", should_not_build)
    app_registry.hello({"robot_id": "r0"}, sink=None)
    asyncio.run(state_loop_tick(now=10.0))


def test_map_epoch_cache_avoids_repeated_store_reads_and_bounds_entries(monkeypatch):
    from swarmdeck_server.api import autonomy_routes, map_routes

    class Store:
        def __init__(self):
            self.calls = 0

        def map_epoch(self, robot_id, session_id):
            self.calls += 1
            return 4

    store = Store()
    map_routes.clear_map_epoch_cache()
    monkeypatch.setattr(autonomy_routes, "store", lambda: store)

    assert map_routes.cached_map_epoch("r0", "mission") == 4
    assert map_routes.cached_map_epoch("r0", "mission") == 4
    assert store.calls == 1
    map_routes.remember_map_epoch("r0", "mission", 5)
    assert map_routes.cached_map_epoch("r0", "mission") == 5
    assert store.calls == 1
    for index in range(map_routes._MAP_EPOCH_CACHE_MAX_ENTRIES + 1):
        map_routes.remember_map_epoch(f"r{index}", "mission", index)
    assert len(map_routes._map_epoch_cache) <= map_routes._MAP_EPOCH_CACHE_MAX_ENTRIES


def test_map_epoch_async_cache_miss_reads_sqlite_off_the_event_loop(monkeypatch):
    from swarmdeck_server.api import autonomy_routes, map_routes

    event_loop_thread = threading.get_ident()
    calls = []

    class Store:
        def map_epoch(self, robot_id, session_id):
            calls.append(threading.get_ident())
            return 7

    map_routes.clear_map_epoch_cache()
    monkeypatch.setattr(autonomy_routes, "store", lambda: Store())

    assert asyncio.run(map_routes.cached_map_epoch_async("r0", "mission")) == 7
    assert calls and calls[0] != event_loop_thread


def test_state_loop_keeps_alerts_and_logs_without_gui_clients(monkeypatch):
    from swarmdeck_server.api import state as app_module
    from swarmdeck_server.fleet.registry import OFFLINE_AFTER_S

    logged = []
    monkeypatch.setattr(
        app_module.events, "log", lambda kind, payload: logged.append((kind, payload))
    )
    settings_store.value["unattended_threshold_s"] = 1.0
    unattended = app_registry.hello({"robot_id": "r0"}, sink=None)
    unattended.last_attended = time.monotonic() - 5.0
    disconnected = app_registry.hello({"robot_id": "r1"}, sink=None)
    disconnected.last_seen = time.monotonic() - OFFLINE_AFTER_S - 1.0

    asyncio.run(state_loop_tick(now=10.0))

    assert app_module._alerts["unattended_r0"]["kind"] == "unattended"
    assert app_module._alerts["disconnect_r1"]["kind"] == "adapter_disconnect"
    logged_kinds = [
        payload["alert"]["kind"] for kind, payload in logged if kind == "alert"
    ]
    assert "unattended" in logged_kinds
    assert "adapter_disconnect" in logged_kinds


def test_camera_selection_does_not_send_unused_adapter_interest():
    class Socket:
        def __init__(self):
            self.messages = []

        async def send_json(self, message):
            self.messages.append(message)

    socket = Socket()

    async def scenario():
        await handle_adapter_message(
            {"type": "hello", "protocol": 2, "robot_id": "r0"}, socket
        )
        await handle_gui_message(
            {"type": "switch_camera", "robot_id": "r0"}, source=object()
        )

    asyncio.run(scenario())
    assert socket.messages == [{"type": "hello_ack", "robot_id": "r0"}]
