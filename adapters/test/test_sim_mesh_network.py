"""Simulation network state from mesh routes to the base station (spec §9.3)."""

import json
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import pytest

import adapters.network_quality as network_quality
import adapters.runtime as runtime
from adapters.mesh_transport import CONNECTIVITY_TOPIC
from adapters.network_quality import mesh_network_quality


def route(source, destination, hops, rate):
    return {
        "source": source,
        "destination": destination,
        "reachable": hops is not None,
        "hops": hops,
        "rate_mbps": rate,
    }


def relayed_snapshot(sim_s=5.0, base_reachable=True):
    """robot_1 reaches the base only through robot_0, its nearest peer."""
    nodes = ("base_station", "robot_0", "robot_1")
    routes = [route(node, node, 0, 300.0) for node in nodes]
    base_hops, base_rate = (2, 30.8) if base_reachable else (None, 0.0)
    for source, destination, hops, rate in (
        ("robot_0", "base_station", 1, 61.6),
        ("base_station", "robot_0", 1, 61.6),
        ("robot_1", "robot_0", 1, 250.0),
        ("robot_0", "robot_1", 1, 250.0),
        ("robot_1", "base_station", base_hops, base_rate),
        ("base_station", "robot_1", base_hops, base_rate),
    ):
        routes.append(route(source, destination, hops, rate))
    return {
        "version": 1,
        "epoch": 3,
        "tick": 50,
        "sim_s": sim_s,
        "range_m": 50.0,
        "unlimited": False,
        "cap_bandwidth": True,
        "base_station": "base_station",
        "routes": routes,
    }


def test_mesh_network_base_route_not_nearest_peer():
    network = mesh_network_quality(relayed_snapshot(), "robot_1", 5.0, 10.0, 9.5)
    assert network["interface"] == "mesh"
    assert network["source"] == "mesh_medium"
    assert network["connected_to_base"] is True
    assert network["hops"] == 2
    assert network["rate_mbps"] == pytest.approx(30.8)
    assert network["quality_pct"] == pytest.approx(10.2667, abs=1e-3)
    assert network["rssi_dbm"] == network_quality.ping_to_rssi_dbm(
        network["quality_pct"]
    )
    assert (network["epoch"], network["tick"]) == (3, 50)


def test_mesh_network_missing_and_stale_is_zero():
    missing = mesh_network_quality(None, "robot_0", 5, 5, 0)
    assert missing["connected_to_base"] is False
    assert missing["hops"] is None
    assert missing["quality_pct"] == 0.0
    assert missing["rate_mbps"] is None
    assert missing["reason"] == "stale"
    assert (missing["epoch"], missing["tick"]) == (None, None)

    # 1.5 simulated seconds past its tick, then 2.5 wall seconds old.
    for sim_s, wall_s in ((6.5, 10.0), (5.0, 12.0)):
        stale = mesh_network_quality(relayed_snapshot(), "robot_1", sim_s, wall_s, 9.5)
        assert stale["connected_to_base"] is False
        assert stale["hops"] is None
        assert stale["rate_mbps"] is None
        assert stale["quality_pct"] == 0.0
        assert stale["reason"] == "stale"

    cut_off = mesh_network_quality(
        relayed_snapshot(base_reachable=False), "robot_1", 5.0, 10.0, 9.5
    )
    assert cut_off["connected_to_base"] is False
    assert cut_off["hops"] is None
    assert cut_off["rate_mbps"] == 0.0
    assert cut_off["quality_pct"] == 0.0
    assert cut_off["reason"] == "disconnected"
    assert (cut_off["epoch"], cut_off["tick"]) == (3, 50)


def test_mesh_network_does_not_probe_ping(monkeypatch):
    def no_ping(*args, **kwargs):
        raise AssertionError("mesh network state must not probe the network")

    for name in ("probe_ping_latency", "get_cached_ping_quality", "read_link_quality"):
        monkeypatch.setattr(network_quality, name, no_ping)
    monkeypatch.setattr(runtime, "read_link_quality", no_ping)
    monkeypatch.setattr(network_quality.socket, "create_connection", no_ping)
    monkeypatch.setattr(network_quality.subprocess, "check_output", no_ping)

    network = mesh_network_quality(relayed_snapshot(), "robot_1", 5.0, 10.0, 9.5)
    assert network["quality_pct"] == pytest.approx(10.2667, abs=1e-3)
    assert mesh_network_quality(None, "robot_1", 5.0, 10.0, 9.5)["quality_pct"] == 0


class _ClockNode:
    """A ROS node stand-in that records subscriptions and tells sim time."""

    def __init__(self, sim_s):
        self.sim_s = sim_s
        self.subscriptions = {}

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscriptions.setdefault(topic, []).append(callback)
        return MagicMock()

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=int(self.sim_s * 1e9)))

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return MagicMock()


def test_sim_bridge_reports_mesh_network_in_v2_only(sim_module, monkeypatch):
    def no_ping(*args, **kwargs):
        raise AssertionError("v2 sim network state must not probe the network")

    node = _ClockNode(sim_s=5.0)
    (v2,) = sim_module.build_bridges(
        node, "http://backend", "robot_", ["bunker"], {}, {}, architecture="v2"
    )
    assert v2.cfg["network_iface"] == "mesh"
    assert v2._network_quality("mesh")["reason"] == "stale"

    monkeypatch.setattr(runtime, "read_link_quality", no_ping)
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: 100.0)
    (deliver,) = node.subscriptions[CONNECTIVITY_TOPIC]
    deliver(NS(data=json.dumps(relayed_snapshot())))
    network = v2._network_quality("mesh")
    assert network["connected_to_base"] is True
    assert (network["hops"], network["rate_mbps"]) == (1, 61.6)
    assert network["quality_pct"] == pytest.approx(100 * 61.6 / 300)

    # A malformed snapshot is not adopted; the one in force ages out.
    deliver(NS(data="{not json"))
    deliver(NS(data=json.dumps({"version": 2})))
    assert v2._network_quality("mesh")["tick"] == 50
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: 102.5)
    assert v2._network_quality("mesh")["reason"] == "stale"

    legacy_node = _ClockNode(sim_s=5.0)
    (legacy,) = sim_module.build_bridges(
        legacy_node, "http://backend", "robot_", ["bunker"], {}, {}
    )
    assert legacy.cfg["network_iface"] == ""
    assert CONNECTIVITY_TOPIC not in legacy_node.subscriptions


@pytest.mark.parametrize(
    "changes",
    [
        {"epoch": -1},
        {"tick": -1},
        {"sim_s": -1},
        {"unlimited": "false"},
        {"cap_bandwidth": 1},
        {"routes": [{"reachable": True, "rate_mbps": 0}]},
        {"routes": [{"reachable": False, "rate_mbps": -1}]},
        {"epoch": 2, "tick": 999},
        {"tick": 50},
        {"tick": 49},
    ],
)
def test_bridge_and_gate_share_snapshot_validation(sim_module, monkeypatch, changes):
    from adapters.mesh_transport import MeshGate

    node = _ClockNode(sim_s=5.0)
    (bridge,) = sim_module.build_bridges(
        node, "http://backend", "robot_", ["bunker"], {}, {}, architecture="v2"
    )
    gate = MeshGate(["robot_0"])
    initial = relayed_snapshot()
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: 100.0)
    bridge._on_mesh_connectivity(NS(data=json.dumps(initial)))
    gate.update(initial, 100.0)
    changed = {**initial, "tick": 51, **changes}
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: 101.0)
    bridge._on_mesh_connectivity(NS(data=json.dumps(changed)))
    try:
        gate.update(changed, 101.0)
    except ValueError:
        pass
    assert gate.snapshot == initial
    assert bridge._mesh_connectivity == (initial, 100.0)
    assert gate.received_wall_s == 100.0
    newer = {**initial, "epoch": 4, "tick": 0}
    bridge._on_mesh_connectivity(NS(data=json.dumps(newer)))
    gate.update(newer, 101.0)
    assert bridge._mesh_connectivity == (gate.snapshot, gate.received_wall_s)
