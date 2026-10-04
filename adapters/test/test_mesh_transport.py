"""Mesh pair budgets, route freshness and peer channel topics (spec §9.2)."""

import sys
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import pytest

from adapters.mesh_transport import (
    MeshGate,
    PeerTransport,
    fresh_route,
    mesh_topics,
)
from adapters.peer_coordination import PeerCoordinator


def snapshot(
    epoch=1,
    tick=0,
    sim_s=0.0,
    rate=2.0,
    reachable=True,
    unlimited=False,
    cap_bandwidth=True,
    ids=("A", "B"),
):
    """A bridge snapshot in which every robot pair has one route."""
    nodes = ("base_station", *ids)
    routes = []
    for source in nodes:
        for destination in nodes:
            self_route = source == destination
            up = self_route or reachable
            routes.append(
                {
                    "source": source,
                    "destination": destination,
                    "reachable": up,
                    "hops": 0 if self_route else (1 if up else None),
                    "rate_mbps": 300.0 if self_route else (rate if up else 0.0),
                }
            )
    return {
        "version": 1,
        "epoch": epoch,
        "tick": tick,
        "sim_s": sim_s,
        "range_m": 50.0,
        "unlimited": unlimited,
        "cap_bandwidth": cap_bandwidth,
        "base_station": "base_station",
        "routes": routes,
    }


def stats(gate, source="A", destination="B", channel="peer_poses"):
    return gate.counters()[source][destination][channel]


def two_mbps_gate():
    """A→B at 2 Mbps, snapshots at sim/wall 0 and 1: one second of credit."""
    gate = MeshGate(["A", "B"])
    gate.update(snapshot(tick=0, sim_s=0.0), 0.0)
    gate.update(snapshot(tick=100, sim_s=1.0), 1.0)
    return gate


def test_pair_budget_shared_by_channels():
    gate = two_mbps_gate()
    assert gate.allow("A", "B", 200000, "peer_poses", 1, 1)
    assert not gate.allow("A", "B", 50001, "cslam_inter_robot_loop_closure", 1, 1)
    assert gate.allow("A", "B", 50000, "intentions", 1, 1)
    assert not gate.allow("A", "B", 1, "peer_poses", 1, 1)

    # The budget is per directional pair: B→A has its own second of credit.
    assert gate.allow("B", "A", 250000, "peer_poses", 1, 1)
    assert stats(gate) == {
        "offered_bytes": 200001,
        "delivered_bytes": 200000,
        "offered_msgs": 2,
        "delivered_msgs": 1,
        "drops": {"budget": 1},
    }
    assert stats(gate, channel="cslam_inter_robot_loop_closure")["drops"] == {
        "budget": 1
    }
    assert stats(gate, channel="intentions")["delivered_bytes"] == 50000


def test_oversize_dropped_with_reason_oversize():
    gate = two_mbps_gate()
    assert not gate.allow("A", "B", 250001, "peer_poses", 1, 1)
    assert stats(gate)["drops"] == {"oversize": 1}
    # An oversize message spends no credit.
    assert gate.allow("A", "B", 250000, "peer_poses", 1, 1)


def test_disconnect_clears_credit_and_no_queue():
    gate = two_mbps_gate()
    gate.update(snapshot(tick=150, sim_s=1.5, reachable=False), 1.5)
    during = [gate.allow("A", "B", 100, "peer_poses", 1.5, 1.5) for _ in range(3)]
    assert during == [False, False, False]
    assert stats(gate)["drops"] == {"disconnected": 3}

    delivered_before = stats(gate)["delivered_msgs"]
    gate.update(snapshot(tick=200, sim_s=2.0), 2.0)
    delivered_after_reconnect = [None] * (
        stats(gate)["delivered_msgs"] - delivered_before
    )
    assert delivered_after_reconnect == []
    # The second of credit held before the disconnect is gone.
    assert not gate.allow("A", "B", 1, "peer_poses", 2, 2)
    assert stats(gate)["drops"] == {"disconnected": 3, "budget": 1}

    gate.update(snapshot(tick=250, sim_s=2.5), 2.5)
    assert gate.allow("A", "B", 125000, "peer_poses", 2.5, 2.5)
    assert not gate.allow("A", "B", 1, "peer_poses", 2.5, 2.5)


def test_stale_rewind_and_duplicate_tick():
    # An older epoch is ignored: the epoch 2 snapshot at sim 1 stays in force.
    gate = MeshGate(["A", "B"])
    gate.update(snapshot(epoch=2, tick=0, sim_s=0.0), 0.0)
    gate.update(snapshot(epoch=2, tick=100, sim_s=1.0), 1.0)
    gate.update(snapshot(epoch=1, tick=500, sim_s=5.0), 1.0)
    assert gate.snapshot["epoch"] == 2 and gate.snapshot["tick"] == 100
    assert gate.allow("A", "B", 250000, "peer_poses", 1, 1)

    # A duplicate tick adds no credit and does not refresh the wall age.
    gate.update(snapshot(epoch=2, tick=100, sim_s=1.0), 2.5)
    gate.update(snapshot(epoch=2, tick=90, sim_s=0.9), 2.5)
    assert not gate.allow("A", "B", 1, "peer_poses", 1, 2.5)
    assert stats(gate)["drops"] == {"budget": 1}
    assert not gate.allow("A", "B", 1, "peer_poses", 1, 3.001)
    assert stats(gate)["drops"] == {"budget": 1, "stale": 1}

    # Sim age 1.001 s, or 2.001 s of wall time, is stale.
    gate = two_mbps_gate()
    snap = gate.snapshot
    assert fresh_route(snap, "A", "B", 2.0, 3.0, 1.0)["rate_mbps"] == 2.0
    assert fresh_route(snap, "A", "B", 2.001, 1.0, 1.0) is None
    assert fresh_route(snap, "A", "B", 1.0, 3.001, 1.0) is None
    assert fresh_route(None, "A", "B", 1.0, 1.0, 1.0) is None
    assert fresh_route(snap, "A", "Z", 1.0, 1.0, 1.0) is None
    assert not gate.allow("A", "B", 1, "peer_poses", 2.001, 1)
    assert not gate.allow("A", "B", 1, "peer_poses", 1, 3.001)
    assert stats(gate)["drops"] == {"stale": 2}
    # Stale connectivity keeps no credit, even if the clocks look fresh again.
    assert not gate.allow("A", "B", 1, "peer_poses", 2.0, 3.0)
    assert stats(gate)["drops"] == {"stale": 2, "budget": 1}

    # A clock rewound behind the snapshot is stale too.
    assert not gate.allow("A", "B", 1, "peer_poses", -0.001, 1)
    # A rewind arrives as a new epoch: its lower tick is adopted, and no
    # credit from the old epoch survives it.
    gate = two_mbps_gate()
    gate.update(snapshot(epoch=2, tick=10, sim_s=0.1), 1.1)
    assert gate.snapshot["epoch"] == 2
    assert not gate.allow("A", "B", 1, "peer_poses", 0.1, 1.1)
    assert stats(gate)["drops"] == {"budget": 1}

    # Nothing passes before the first snapshot.
    gate = MeshGate(["A", "B"])
    assert not gate.allow("A", "B", 0, "peer_poses", 0, 0)
    assert stats(gate)["drops"] == {"stale": 1}


@pytest.mark.parametrize(
    "stale_at", [(1.0, 3.001), (2.001, 1.0)], ids=["wall_age", "sim_age"]
)
def test_stale_rejection_drops_credit_and_recovery_starts_at_zero(stale_at):
    gate = two_mbps_gate()
    assert not gate.allow("A", "B", 1, "peer_poses", *stale_at)
    assert stats(gate)["drops"] == {"stale": 1}

    # The first fresh snapshot after the stale rejection brings no credit,
    # neither what was held nor any accrued across the stale interval.
    gate.update(snapshot(tick=101, sim_s=1.01), 3.01)
    assert not gate.allow("A", "B", 1, "peer_poses", 1.01, 3.01)
    assert stats(gate)["drops"] == {"stale": 1, "budget": 1}

    # Only the next fresh interval accrues: 0.5 s at 2 Mbps.
    gate.update(snapshot(tick=151, sim_s=1.51), 3.51)
    assert gate.allow("A", "B", 125000, "peer_poses", 1.51, 3.51)
    assert not gate.allow("A", "B", 1, "peer_poses", 1.51, 3.51)


@pytest.mark.parametrize(
    "late", [(101, 1.01, 3.01), (250, 2.5, 1.5)], ids=["wall_gap", "sim_gap"]
)
def test_stale_gap_between_snapshots_drops_credit_without_a_delivery(late):
    """Snapshots more than 2 s of wall time, or 1 simulated second, apart
    are a stale interval even when nothing was sent during it."""
    tick, sim_s, wall_s = late
    gate = two_mbps_gate()
    gate.update(snapshot(tick=tick, sim_s=sim_s), wall_s)
    assert not gate.allow("A", "B", 1, "peer_poses", sim_s, wall_s)
    assert stats(gate)["drops"] == {"budget": 1}

    gate.update(snapshot(tick=tick + 50, sim_s=sim_s + 0.5), wall_s + 0.5)
    assert gate.allow("A", "B", 125000, "peer_poses", sim_s + 0.5, wall_s + 0.5)
    assert not gate.allow("A", "B", 1, "peer_poses", sim_s + 0.5, wall_s + 0.5)


def test_rate_drop_clamps_credit_to_one_second():
    gate = MeshGate(["A", "B"])
    gate.update(snapshot(tick=0, sim_s=0.0, rate=20.0), 0.0)
    gate.update(snapshot(tick=100, sim_s=1.0, rate=20.0), 1.0)
    gate.update(snapshot(tick=110, sim_s=1.1, rate=2.0), 1.1)
    assert not gate.allow("A", "B", 250001, "peer_poses", 1.1, 1.1)
    assert gate.allow("A", "B", 250000, "peer_poses", 1.1, 1.1)
    assert not gate.allow("A", "B", 1, "peer_poses", 1.1, 1.1)


def test_unlimited_uncapped_bypass_is_explicit():
    bypass = snapshot(rate=300.0, unlimited=True, cap_bandwidth=False)
    gate = MeshGate(["A", "B"])
    gate.update(bypass, 0.0)
    assert gate.allow("A", "B", 10**9, "coverage_link", 0, 0)
    assert not gate.allow("A", "Z", 1, "peer_poses", 0, 0)
    assert not gate.allow("Z", "A", 1, "peer_poses", 0, 0)
    assert not gate.allow("base_station", "A", 1, "peer_poses", 0, 0)
    assert set(gate.counters()) == {"A"}
    # The bypass skips the budget, never the staleness fence.
    assert not gate.allow("A", "B", 1, "peer_poses", 1.001, 0)

    # unlimited alone, or an uncapped limited mesh, keeps the budget.
    for one_flag in (
        snapshot(rate=300.0, unlimited=True, cap_bandwidth=True),
        snapshot(rate=300.0, unlimited=False, cap_bandwidth=False),
    ):
        gate = MeshGate(["A", "B"])
        gate.update(one_flag, 0.0)
        assert not gate.allow("A", "B", 1, "peer_poses", 0, 0)
        assert stats(gate)["drops"] == {"budget": 1}


def test_self_delivery_is_free_and_malformed_snapshots_change_nothing():
    gate = two_mbps_gate()
    assert gate.allow("A", "A", 10**9, "peer_poses", 50, 50)
    assert "A" not in gate.counters().get("A", {})
    for bad in (
        {**gate.snapshot, "version": 2},
        {**gate.snapshot, "tick": 200, "sim_s": float("nan")},
        {**gate.snapshot, "tick": 200, "routes": None},
        {**gate.snapshot, "tick": 200, "unlimited": "yes"},
    ):
        with pytest.raises(ValueError):
            gate.update(bad, 1.5)
    assert gate.snapshot["tick"] == 100
    assert gate.allow("A", "B", 250000, "peer_poses", 1, 1)


def test_mesh_topics_are_directional():
    tx, rx = mesh_topics("robot_1", ["robot_0", "robot_1", "robot_2"], "intentions")
    assert tx == "/swarmdeck/mesh/tx/robot_1/intentions"
    assert rx == [
        "/swarmdeck/mesh/rx/robot_1/robot_0/intentions",
        "/swarmdeck/mesh/rx/robot_1/robot_1/intentions",
        "/swarmdeck/mesh/rx/robot_1/robot_2/intentions",
    ]
    with pytest.raises(ValueError):
        mesh_topics("robot_9", ["robot_0"], "intentions")
    with pytest.raises(ValueError):
        mesh_topics("robot_0", ["robot_0"], "operator_commands")


def _coordinator_topics(monkeypatch, transport):
    publishers, subscriptions = [], []
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=lambda **kw: NS(**kw)))
    monkeypatch.setitem(
        sys.modules, "geometry_msgs.msg", NS(Pose=object, PoseArray=object)
    )
    node = NS(
        create_publisher=lambda _type, topic, _depth: publishers.append(topic) or NS(),
        create_subscription=lambda _type, topic, *_args: subscriptions.append(topic),
    )
    if transport is not None:
        transport.node = node
    bridge = NS(node=node, id="robot_0", navigation_frame="robot_0/odom")
    if transport is not None:
        bridge.peer_transport = transport
    PeerCoordinator(bridge, {"deployment_start_pose": {"x": 0, "y": 0}})
    return publishers, subscriptions


def test_peer_coordinator_topics_follow_the_transport(monkeypatch):
    monkeypatch.setenv("SWARMDECK_PLANNING_FRAME_TEMPLATE", "{robot}/odom")
    publishers, subscriptions = _coordinator_topics(monkeypatch, None)
    assert {
        "/swarmdeck/exploration_reports",
        "/swarmdeck/intentions",
        "/swarmdeck/peer_poses",
    } <= set(publishers) & set(subscriptions)
    assert not any("/mesh/" in topic for topic in publishers + subscriptions)

    v2 = PeerTransport(None, "robot_0", "v2", ("robot_0", "robot_1"))
    publishers, subscriptions = _coordinator_topics(monkeypatch, v2)
    assert not [
        topic
        for topic in publishers + subscriptions
        if topic.startswith("/swarmdeck/") and "/mesh/" not in topic
    ]
    for channel in ("exploration_reports", "intentions", "peer_poses"):
        assert f"/swarmdeck/mesh/tx/robot_0/{channel}" in publishers
        for source in ("robot_0", "robot_1"):
            assert f"/swarmdeck/mesh/rx/robot_0/{source}/{channel}" in subscriptions
    assert "/robot_0/map_authority" in subscriptions


def test_sim_architecture_survives_a_failed_config_fetch(sim_module, tmp_path):
    scenario = tmp_path / "scenario.yaml"
    scenario.write_text("exploration_architecture: v2\nfleet: {robot_count: 2}\n")
    assert sim_module.sim_exploration_architecture(None, str(scenario)) == "v2"
    assert sim_module.sim_exploration_architecture({}, str(scenario)) == "v2"
    assert sim_module.sim_exploration_architecture(None, None) == "legacy"


def test_sim_architecture_conflict_fails_startup(sim_module, tmp_path):
    scenario = tmp_path / "scenario.yaml"
    scenario.write_text("exploration_architecture: v2\n")
    with pytest.raises(ValueError, match="conflict"):
        sim_module.sim_exploration_architecture(
            {"exploration_architecture": "legacy"}, str(scenario)
        )
    with pytest.raises(OSError):
        sim_module.sim_exploration_architecture(None, str(tmp_path / "missing.yaml"))


def test_sim_bridges_share_one_fleet_transport(sim_module):
    bridges = sim_module.build_bridges(
        MagicMock(),
        "http://backend",
        "robot_",
        ["bunker", "spot"],
        {},
        {},
        architecture="v2",
    )
    assert [b.peer_transport.architecture for b in bridges] == ["v2", "v2"]
    assert [b.peer_transport.robot_ids for b in bridges] == [
        ("robot_0", "robot_1"),
        ("robot_0", "robot_1"),
    ]
    legacy = sim_module.build_bridges(
        MagicMock(), "http://backend", "robot_", ["bunker"], {}, {}
    )
    assert legacy[0].peer_transport.architecture == "legacy"
