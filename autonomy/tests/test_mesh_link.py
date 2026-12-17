"""Unit tests for autonomy.mesh_link connectivity and comms-mode helpers."""

from __future__ import annotations

import json

from autonomy.mesh_link import (
    BASE_STATION_ID,
    COMMS_MODE_TOPIC,
    base_station_route,
    is_connected_to_base,
    parse_comms_mode,
    validate_connectivity_snapshot,
)


def _snapshot(epoch=1, tick=10, sim_s=5.0, reachable=True, hops=2, rate_mbps=45.0):
    return {
        "version": 1,
        "epoch": epoch,
        "tick": tick,
        "sim_s": sim_s,
        "unlimited": False,
        "cap_bandwidth": True,
        "base_station": BASE_STATION_ID,
        "routes": [
            {
                "source": "robot_0",
                "destination": BASE_STATION_ID,
                "reachable": reachable,
                "hops": hops if reachable else None,
                "rate_mbps": rate_mbps if reachable else 0.0,
            }
        ],
    }


def test_parse_comms_mode():
    assert parse_comms_mode(json.dumps({"perfect_comms": True})) is True
    assert parse_comms_mode(json.dumps({"perfect_comms": False})) is False
    assert parse_comms_mode(json.dumps({"perfect_comms": "yes"})) is None
    assert parse_comms_mode("not-json") is None
    assert "/mesh/" in COMMS_MODE_TOPIC


def test_validate_connectivity_snapshot_monotonic():
    s1 = _snapshot(epoch=1, tick=10, sim_s=1.0)
    assert validate_connectivity_snapshot(s1, None) is True
    # Duplicate tick rejected.
    assert (
        validate_connectivity_snapshot(_snapshot(epoch=1, tick=10, sim_s=1.0), s1)
        is False
    )
    # Advancing tick accepted.
    s2 = _snapshot(epoch=1, tick=11, sim_s=1.1)
    assert validate_connectivity_snapshot(s2, s1) is True
    # Older epoch rejected.
    assert (
        validate_connectivity_snapshot(_snapshot(epoch=0, tick=99, sim_s=9.9), s2)
        is False
    )
    # Newer epoch accepted even with lower tick.
    assert (
        validate_connectivity_snapshot(_snapshot(epoch=2, tick=0, sim_s=0.0), s2)
        is True
    )


def test_is_connected_to_base_fresh_disconnected_and_stale():
    connected = _snapshot(sim_s=5.0, reachable=True, hops=2, rate_mbps=30.8)
    assert is_connected_to_base(connected, "robot_0", 5.2, 100.5, 100.0) is True
    assert base_station_route(connected, "robot_0", 5.2, 100.5, 100.0)["hops"] == 2
    # Stale sim time (> 1.0s)
    assert is_connected_to_base(connected, "robot_0", 6.5, 100.5, 100.0) is False
    # Stale wall time (> 2.0s)
    assert is_connected_to_base(connected, "robot_0", 5.2, 102.5, 100.0) is False
    # Explicitly disconnected
    cut = _snapshot(sim_s=5.0, reachable=False)
    assert is_connected_to_base(cut, "robot_0", 5.2, 100.5, 100.0) is False
