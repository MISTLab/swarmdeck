import asyncio
import os
from uuid import uuid4


from autonomy.replication import ReplicaStore
from swarmdeck_server.api import map_routes
from swarmdeck_server.fleet.registry import Registry
from swarmdeck_server.mapsvc.service import MapService


class Sink:
    def __init__(self):
        self.messages = []

    async def send_json(self, message):
        self.messages.append(message)


def test_reset_all_rejects_peer_mission(monkeypatch):
    monkeypatch.setenv("SWARMDECK_MISSION_ID", str(uuid4()))
    monkeypatch.delenv("SWARMDECK_SIM_RESET_DIR", raising=False)
    response = asyncio.run(map_routes.reset_all_maps())
    assert response.status_code == 409


def test_reset_all_dispatches_to_supported_robots_when_supervisor_live(
    monkeypatch, tmp_path
):
    import json
    import time

    mission = str(uuid4())
    monkeypatch.setenv("SWARMDECK_MISSION_ID", mission)
    monkeypatch.setenv("SWARMDECK_SIM_RESET_DIR", str(tmp_path))
    (tmp_path / "supervisor.json").write_text(
        json.dumps(
            {
                "version": 1,
                "mission_id": mission,
                "supported_robot_ids": ["aslan_0"],
                "updated_at_ns": time.time_ns(),
            }
        )
    )
    registry = Registry()
    registry.hello({"robot_id": "aslan_0"}, Sink())
    monkeypatch.setattr(map_routes, "registry", registry)
    dispatched = []

    async def fake_reset_robot_map(robot_id: str, request_id: str | None = None):
        dispatched.append((robot_id, request_id))
        from fastapi.responses import JSONResponse

        return JSONResponse(
            {
                "phase": "accepted",
                "ok": None,
                "robot_id": robot_id,
                "request_id": request_id,
            },
            status_code=202,
        )

    monkeypatch.setattr(map_routes, "reset_robot_map", fake_reset_robot_map)
    response = asyncio.run(map_routes.reset_all_maps())
    assert response.status_code == 202
    body = json.loads(response.body.decode())
    assert body["ok"] is True
    assert body["robots"] == ["aslan_0"]
    assert len(dispatched) == 1 and dispatched[0][0] == "aslan_0"


def test_targeted_epoch_retirement_clears_only_target(monkeypatch):
    mission = str(uuid4())
    monkeypatch.setenv("SWARMDECK_MISSION_ID", mission)
    registry = Registry()
    sinks = {rid: Sink() for rid in ("r0", "r1")}
    for rid, sink in sinks.items():
        registry.hello({"robot_id": rid}, sink)
    registry.robots["r0"].goal = {"x": 1.0, "y": 2.0}
    registry.robots["r0"].nav_status = "active"
    registry.robots["r1"].goal = {"x": 3.0, "y": 4.0}
    registry.robots["r1"].nav_status = "active"
    service = MapService()
    service.set_transform("r0", 1.0, 2.0, 0.0)
    service.set_transform("r1", 3.0, 4.0, 0.0)
    monkeypatch.setattr(map_routes, "registry", registry)
    monkeypatch.setattr(map_routes, "map_service", service)
    monkeypatch.setattr(map_routes, "_optimized", {})
    monkeypatch.setattr(map_routes, "_server_scopes", set())
    monkeypatch.setattr(map_routes, "_optimized_seq", {})
    monkeypatch.setattr(map_routes, "_raster_generation", 0)

    async def publish(message):
        return None

    from swarmdeck_server.api import state as app

    monkeypatch.setattr(app, "CONFIG", {"map": {"start_poses": {"r0": {}}}})
    monkeypatch.setattr(app, "broadcast", publish)
    from swarmdeck_server.api import replica_live

    generation = replica_live._registration_generation
    asyncio.run(map_routes.retire_robot_epoch("r0", mission, 2))

    # No live frame is answered from a registration verified before the reset.
    assert replica_live._registration_generation == generation + 1
    assert registry.robots["r0"].goal is None
    assert registry.robots["r0"].nav_status == "cancelled"
    assert registry.robots["r1"].goal == {"x": 3.0, "y": 4.0}
    assert "r0" not in service._network_grids
    assert sinks["r0"].messages[-1]["type"] == "stop"
