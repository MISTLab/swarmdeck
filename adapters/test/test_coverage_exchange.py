import json
import sys
from types import SimpleNamespace as NS

import pytest

from adapters.coverage_exchange import CoverageExchange, decode_snapshot
from adapters.mesh_transport import PeerTransport, mesh_rx_topic


class Node:
    def __init__(self):
        self.sent, self.callbacks = {}, {}

    def create_publisher(self, _kind, topic, _depth):
        self.sent.setdefault(topic, [])
        return NS(publish=self.sent[topic].append)

    def create_subscription(self, _kind, topic, callback, _depth):
        self.callbacks[topic] = callback
        return callback


def snapshot(source=1):
    return dict(
        version=1,
        source_robot=source,
        robot_type=0,
        boot=17,
        sequence=1,
        deployment_frame="deployment:run",
        offers=[],
        results=[],
        cells=[],
        component_id="component",
        geometry_revision="geometry",
        evidence=dict(
            map_epoch=1, map_revision=9, solution_order=[7, 1], solution_origin=1
        ),
    )


@pytest.fixture
def exchange(monkeypatch):
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=NS))
    node = Node()
    transport = PeerTransport(node, "robot_0", ["robot_0", "robot_1"], mesh=True)
    bridge = NS(id="robot_0", node=node, peer_transport=transport)
    current = dict(
        mission_id="run",
        component_id="component",
        geometry_revision="geometry",
        map_epoch=1,
        solution_order=[7, 1],
        solution_origin=1,
    )
    authority = NS(bridge=bridge, current=lambda: current)
    return CoverageExchange(authority), node, current


def test_actual_mesh_source_and_deployment_bind_peer_attempt(exchange):
    link, node, _ = exchange
    receive = node.callbacks[mesh_rx_topic("robot_0", "robot_1", "coverage_link")]
    value = snapshot(2)
    message = lambda sender="robot_1": NS(
        data=json.dumps(dict(robot_id=sender, snapshot=value))
    )
    receive(message())
    received = node.sent["/robot_0/mgg/coverage_peer_state"]
    assert len(received) == 1 and json.loads(received[0].data) == value
    receive(message("robot_0"))  # Cannot impersonate another topic's source.
    value["source_robot"] = 1
    receive(message())
    value["source_robot"] = 2
    value["deployment_frame"] = "deployment:previous"
    receive(message())
    assert len(received) == 1


@pytest.mark.parametrize("robot_type", [0, 3])
def test_trail_position_and_heading_cross_the_mesh_unchanged(exchange, robot_type):
    # Fleet intent: MGG adds where a robot (a drone too) is and is heading to
    # the trail it already sends. The relay carries them as it does the trail,
    # under the same deployment check, each new position as a new sequence.
    link, node, _ = exchange
    intent = dict(
        robot_type=robot_type,
        trail=[[0.0, 0.0], [2.0, 0.1]],
        position=[3.1, 0.2],
        heading=[11.5, -4.0],
    )
    sent = node.sent["/swarmdeck/mesh/tx/robot_0/coverage_link"]
    own = dict(snapshot(), **intent)
    link.receive_local(NS(data=json.dumps(own)))
    moved = dict(own, sequence=2, position=[3.6, 0.2])
    link.receive_local(NS(data=json.dumps(moved)))
    assert [json.loads(m.data)["snapshot"] for m in sent] == [own, moved]
    link.receive_local(NS(data=json.dumps(dict(moved, position=[9.0, 9.0]))))
    assert len(sent) == 2  # A changed snapshot under an old sequence is not sent.
    receive = node.callbacks[mesh_rx_topic("robot_0", "robot_1", "coverage_link")]
    peer = dict(snapshot(2), **intent)
    receive(NS(data=json.dumps(dict(robot_id="robot_1", snapshot=peer))))
    received = node.sent["/robot_0/mgg/coverage_peer_state"]
    assert [json.loads(m.data) for m in received] == [peer]
    stale = dict(peer, sequence=2, deployment_frame="deployment:previous")
    receive(NS(data=json.dumps(dict(robot_id="robot_1", snapshot=stale))))
    assert len(received) == 1


def test_periodic_snapshot_retransmits_without_inventing_results(exchange):
    link, node, current = exchange
    value = snapshot()
    for _ in range(2):
        link.receive_local(NS(data=json.dumps(value)))
    sent = node.sent["/swarmdeck/mesh/tx/robot_0/coverage_link"]
    assert len(sent) == 2 and sent[0].data == sent[1].data
    assert json.loads(sent[0].data)["snapshot"]["results"] == []
    assert link.status() is None
    link.receive_operator(NS(data=json.dumps(value)))
    assert link.status() == dict(cells=[], deployment_frame="deployment:run")
    current["geometry_revision"] = "corrected"
    assert link.status() is None
    current["mission_id"] = "new-run"
    link.receive_local(NS(data=json.dumps(value)))
    assert len(sent) == 2


def test_operator_unreachable_requires_actual_failure_for_every_type():
    value = snapshot()
    entry = dict(
        cell=dict(x=2, y=-1, z=0, layer="ground"),
        state="unreachable",
        eligible_types=7,
        failures=[],
    )
    value["cells"] = [entry]
    with pytest.raises(ValueError, match="every eligible"):
        decode_snapshot(json.dumps(value))
    for kind in range(3):
        entry["failures"].append(
            dict(
                robot_type=kind,
                terminal=True,
                source_robot=kind + 1,
                planner_epoch=17,
                attempt_sequence=4,
                reason="no_local_progress",
            )
        )
    assert decode_snapshot(json.dumps(value))["cells"] == [entry]
    entry["failures"][1]["terminal"] = False
    with pytest.raises(ValueError, match="every eligible"):
        decode_snapshot(json.dumps(value))


def test_invalid_or_oversize_envelope_does_not_reach_native(exchange):
    link, node, _ = exchange
    for data in ("null", "[]", "not json", "x" * 65537):
        link.receive_peer(NS(data=data), "robot_1")
    assert node.sent["/robot_0/mgg/coverage_peer_state"] == []


def test_delayed_local_boot_or_sequence_cannot_replace_operator_evidence(exchange):
    link, node, _ = exchange
    value = snapshot()
    link.receive_local(NS(data=json.dumps(value)))
    value["sequence"] = 3
    link.receive_local(NS(data=json.dumps(value)))
    value["sequence"] = 2
    link.receive_local(NS(data=json.dumps(value)))
    assert link.heads["mesh"]["sequence"] == 3
    value["boot"] = 1  # Boot is opaque: clock rollback is not a stale boot.
    value["sequence"] = 1
    link.receive_local(NS(data=json.dumps(value)))
    assert link.boot == 1
    value["boot"] = 17
    value["sequence"] = 99
    link.receive_local(NS(data=json.dumps(value)))
    assert link.boot == 1
    assert len(node.sent["/swarmdeck/mesh/tx/robot_0/coverage_link"]) == 3


def test_operator_sequence_is_independent_and_never_sent_over_mesh(exchange):
    link, node, _ = exchange
    value = snapshot()
    value["sequence"] = 10
    link.receive_local(NS(data=json.dumps(value)))
    value["sequence"] = 2
    link.receive_operator(NS(data=json.dumps(value)))
    assert link.local["sequence"] == 2
    assert len(node.sent["/swarmdeck/mesh/tx/robot_0/coverage_link"]) == 1
    value["boot"] = 20
    value["sequence"] = 1
    link.receive_local(NS(data=json.dumps(value)))
    assert link.status() is None  # New planner cannot reuse the old operator claim.
