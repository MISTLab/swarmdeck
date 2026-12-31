import base64
import zlib

import numpy as np
import pytest

from swarmdeck_server.mapsvc.network_grid import NO_DATA, NetworkGridAccumulator
from swarmdeck_server.mapsvc.service import MapService


def test_network_grid_averages_samples_and_leaves_unknown_transparent():
    grid = NetworkGridAccumulator(0.0, 0.0, resolution=0.5, size_m=4.0, radius_m=0.6)
    assert grid.integrate(0.0, 0.0, 20.0)
    assert grid.integrate(0.0, 0.0, 80.0)

    quality = grid.quality_grid()
    gx = int((0.0 - grid.meta.origin_x) / grid.meta.resolution)
    gy = int((0.0 - grid.meta.origin_y) / grid.meta.resolution)
    assert quality[gy, gx] == 50
    assert np.count_nonzero(quality == NO_DATA) > 0


def test_network_grid_expands_without_moving_existing_samples():
    grid = NetworkGridAccumulator(0.0, 0.0, resolution=0.5, size_m=2.0, radius_m=0.6)
    grid.integrate(0.0, 0.0, 35.0)
    grid.integrate(4.0, -3.0, 90.0)
    quality = grid.quality_grid()

    def at(x, y):
        gx = int((x - grid.meta.origin_x) / grid.meta.resolution)
        gy = int((y - grid.meta.origin_y) / grid.meta.resolution)
        return quality[gy, gx]

    assert at(0.0, 0.0) == 35
    assert at(4.0, -3.0) == 90


def test_network_grid_rejects_invalid_samples():
    grid = NetworkGridAccumulator(0.0, 0.0)
    assert not grid.integrate(0.0, 0.0, -1.0)
    assert not grid.integrate(float("nan"), 0.0, 50.0)
    assert grid.revision == 0


def test_map_service_emits_dirty_patches_and_full_snapshots():
    service = MapService(resolution=0.05, size_m=8.0)
    assert service.ingest_network_sample("r0", 1.0, -2.0, 64.0)

    snapshot = service.network_snapshot("r0")
    assert snapshot is not None
    assert snapshot["type"] == "network_patch"
    assert snapshot["robot_id"] == "r0"
    assert snapshot["w"] == snapshot["width"]
    raw = zlib.decompress(base64.b64decode(snapshot["data"]))
    values = np.frombuffer(raw, dtype=np.uint8)
    assert 64 in values
    assert NO_DATA in values

    first = service.take_network_patch("r0")
    assert first is not None
    assert service.take_network_patch("r0") is None
    service.ingest_network_sample("r0", 1.0, -2.0, 20.0)
    changed = service.take_network_patch("r0")
    assert changed is not None
    assert changed["w"] < changed["width"]


def test_map_service_network_grid_follows_map_reset():
    service = MapService(size_m=8.0)
    assert not service.ingest_network_sample("", 0.0, 0.0, 50.0)
    assert not service.ingest_network_sample("r0", float("nan"), 0.0, 50.0)
    assert service.network_robot_ids() == []

    service.ingest_network_sample("r0", 0.0, 0.0, 50.0)
    service.reset_robot("r0")
    assert service.network_snapshot("r0") is None


def test_network_grid_adapts_to_changed_quality_when_stationary():
    grid = NetworkGridAccumulator(0.0, 0.0, resolution=0.5, size_m=4.0, radius_m=0.6)
    # Simulate stationary robot receiving 100 samples at 90% quality
    for _ in range(100):
        grid.integrate(0.0, 0.0, 90.0)

    gx = int((0.0 - grid.meta.origin_x) / grid.meta.resolution)
    gy = int((0.0 - grid.meta.origin_y) / grid.meta.resolution)
    assert grid.quality_grid()[gy, gx] == 90

    # Signal degrades to 20%; thanks to weight clamping, the grid converges quickly
    for _ in range(25):
        grid.integrate(0.0, 0.0, 20.0)

    # Within 25 samples it should have updated significantly towards 20%
    assert grid.quality_grid()[gy, gx] <= 35


def test_network_grid_accepts_mesh_quality_unchanged():
    from adapters.network_quality import mesh_network_quality

    snapshot = {
        "version": 1,
        "epoch": 1,
        "tick": 10,
        "sim_s": 1.0,
        "unlimited": False,
        "cap_bandwidth": True,
        "routes": [
            {
                "source": "robot_1",
                "destination": "base_station",
                "reachable": True,
                "hops": 2,
                "rate_mbps": 30.8,
            }
        ],
    }
    relayed = mesh_network_quality(snapshot, "robot_1", 1.0, 1.0, 1.0)
    missing = mesh_network_quality(None, "robot_1", 1.0, 1.0, 1.0)
    assert relayed["quality_pct"] == pytest.approx(10.2667, abs=1e-3)
    assert missing["quality_pct"] == 0.0

    grid = NetworkGridAccumulator(0.0, 0.0, resolution=0.5, size_m=4.0, radius_m=0.6)
    gx = int((0.0 - grid.meta.origin_x) / grid.meta.resolution)
    gy = int((0.0 - grid.meta.origin_y) / grid.meta.resolution)
    assert grid.integrate(0.0, 0.0, relayed["quality_pct"])
    first = int(grid.quality_grid()[gy, gx])
    assert first == 10
    assert grid.integrate(0.0, 0.0, missing["quality_pct"])
    assert int(grid.quality_grid()[gy, gx]) < first


def test_gui_snapshot_includes_initial_network_heatmaps(monkeypatch):
    from swarmdeck_server.api import gui_socket, state

    service = MapService(size_m=8.0)
    monkeypatch.setattr(state, "map_service", service)
    assert not any(m.get("type") == "network_patch" for m in gui_socket.gui_snapshot())

    service.ingest_network_sample("robot_0", 1.0, 2.0, 88.0)
    patches = [m for m in gui_socket.gui_snapshot() if m.get("type") == "network_patch"]
    assert len(patches) == 1
    assert patches[0]["robot_id"] == "robot_0"
    assert patches[0]["w"] == patches[0]["width"]
