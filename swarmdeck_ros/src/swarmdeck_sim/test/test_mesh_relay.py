"""The mesh relay delivers peer channels over a fake ROS graph."""

import ast
import json
from collections import defaultdict
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
import swarmdeck_mesh_relay as relay_module  # noqa: E402

from adapters.mesh_transport import PeerTransport  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
ROBOTS = ("robot_0", "robot_1", "robot_2")


class Graph:
    """Topic name → subscriber callbacks, delivering synchronously."""

    def __init__(self):
        self.subscribers = defaultdict(list)
        self.publishers = []
        self.now_s = 0.0

    def node(self):
        graph = self

        class Node:
            def create_publisher(self, _type, topic, _qos):
                graph.publishers.append(topic)
                return NS(
                    publish=lambda msg: [
                        cb(msg) for cb in list(graph.subscribers[topic])
                    ]
                )

            def create_subscription(self, _type, topic, callback, _qos):
                graph.subscribers[topic].append(callback)
                return NS(topic=topic)

            def get_clock(self):
                return NS(now=lambda: NS(nanoseconds=int(round(graph.now_s * 1e9))))

            def get_logger(self):
                return NS(warning=lambda *_: None, info=lambda *_: None)

        return Node()

    def publish(self, topic, msg):
        for callback in list(self.subscribers[topic]):
            callback(msg)


def serialize(msg):
    """Stand-in for rclpy's CDR: a header plus the string bytes."""
    return b"\x00\x01\x00\x00" + msg.data.encode() + b"\x00"


def connectivity(epoch, tick, links, rate=2.0, unlimited=False, cap=True):
    """A snapshot reaching only the robot pairs in ``links`` (either way)."""
    nodes = ("base_station", *ROBOTS)
    routes = []
    for source in nodes:
        for destination in nodes:
            up = source == destination or {source, destination} in links
            routes.append(
                {
                    "source": source,
                    "destination": destination,
                    "reachable": up,
                    "hops": (0 if source == destination else 1) if up else None,
                    "rate_mbps": (
                        (300.0 if source == destination else rate) if up else 0.0
                    ),
                }
            )
    return NS(
        data=json.dumps(
            {
                "version": 1,
                "epoch": epoch,
                "tick": tick,
                "sim_s": tick / 100.0,
                "range_m": 50.0,
                "unlimited": unlimited,
                "cap_bandwidth": cap,
                "base_station": "base_station",
                "routes": routes,
            }
        )
    )


@pytest.fixture
def mesh():
    graph = Graph()
    wall = [0.0]
    relay = relay_module.MeshRelay(
        graph.node(), list(ROBOTS), serialize=serialize, wall_clock=lambda: wall[0]
    )
    received = defaultdict(list)
    transports = {}
    for robot in ROBOTS:
        transport = PeerTransport(graph.node(), robot, ROBOTS, mesh=True)
        transports[robot] = transport
        for channel in relay_module.MESH_CHANNELS:
            transport.create_subscription(
                str,
                channel,
                lambda msg, robot=robot, channel=channel: received[
                    (robot, channel)
                ].append(msg),
                20,
            )

    def advance(seconds, snapshot=None):
        graph.now_s = seconds
        wall[0] = seconds
        if snapshot is not None:
            graph.publish(relay_module.CONNECTIVITY_TOPIC, snapshot)

    def send(robot, channel, data):
        msg = NS(data=data)
        transports[robot].create_publisher(str, channel, 20).publish(msg)
        return msg

    return NS(graph=graph, relay=relay, received=received, advance=advance, send=send)


def test_relay_routes_real_publish_receive(mesh):
    link = [{"robot_0", "robot_1"}]
    mesh.advance(0.0, connectivity(1, 0, link))
    mesh.advance(1.0, connectivity(1, 100, link))
    sent = mesh.send("robot_0", "peer_poses", '{"robot_id":"robot_0","x":1}')

    assert mesh.received[("robot_1", "peer_poses")] == [sent]
    assert mesh.received[("robot_2", "peer_poses")] == []
    # Its own message comes back to the sender, as on a shared topic.
    assert mesh.received[("robot_0", "peer_poses")] == [sent]
    counters = mesh.relay.gate.counters()
    assert counters["robot_0"]["robot_1"]["peer_poses"]["delivered_bytes"] == len(
        serialize(sent)
    )
    assert counters["robot_0"]["robot_2"]["peer_poses"]["drops"] == {"disconnected": 1}


def test_shared_keeps_topics_and_the_mesh_isolates_recipients(mesh):
    graph = Graph()
    shared = PeerTransport(graph.node(), "robot_0")
    shared.create_publisher(str, "intentions", 20)
    shared.create_subscription(str, "intentions", lambda _msg: None, 20)
    assert graph.publishers == ["/swarmdeck/intentions"]
    assert list(graph.subscribers) == ["/swarmdeck/intentions"]

    # robot_0 reaches robot_2 only; robot_1 is out of range of both.
    link = [{"robot_0", "robot_2"}]
    mesh.advance(0.0, connectivity(1, 0, link))
    mesh.advance(1.0, connectivity(1, 100, link))
    sent = mesh.send("robot_0", "intentions", '{"robot_id":"robot_0"}')
    assert mesh.received[("robot_2", "intentions")] == [sent]
    assert mesh.received[("robot_1", "intentions")] == []
    assert mesh.received[("robot_0", "intentions")] == [sent]
    # No v2 robot listens on a shared topic, and self delivery is not charged.
    assert not any(
        topic.startswith("/swarmdeck/") and "/mesh/" not in topic
        for topic in mesh.graph.subscribers
        if topic != relay_module.CONNECTIVITY_TOPIC
    )
    counters = mesh.relay.gate.counters()
    assert "robot_0" not in counters["robot_0"]
    assert counters["robot_0"]["robot_2"]["intentions"]["delivered_msgs"] == 1


def test_coverage_link_is_opaque(mesh):
    link = [{"robot_0", "robot_1"}]
    mesh.advance(0.0, connectivity(1, 0, link))
    mesh.advance(1.0, connectivity(1, 100, link))
    for data in ('{"schema":"coverage-link-v9","cells":[[1,2,3]]}', "not json {"):
        sent = mesh.send("robot_0", "coverage_link", data)
        received = mesh.received[("robot_1", "coverage_link")][-1]
        assert received.data == sent.data


def test_relay_fails_closed_without_fresh_connectivity_and_keeps_no_queue(mesh):
    link = [{"robot_0", "robot_1"}]
    mesh.send("robot_0", "peer_poses", "before any snapshot")
    assert mesh.received[("robot_1", "peer_poses")] == []

    mesh.advance(0.0, connectivity(1, 0, link))
    mesh.advance(1.0, connectivity(1, 100, link))
    mesh.advance(1.5, connectivity(1, 150, []))
    mesh.send("robot_0", "peer_poses", "while disconnected")
    mesh.advance(2.0, connectivity(1, 200, link))
    assert mesh.received[("robot_1", "peer_poses")] == []
    mesh.advance(2.5, connectivity(1, 250, link))
    sent = mesh.send("robot_0", "peer_poses", "after reconnect")
    assert mesh.received[("robot_1", "peer_poses")] == [sent]

    # A malformed snapshot is not adopted; the last one ages out.
    mesh.advance(2.6, NS(data='{"version": 1, "epoch": NaN}'))
    mesh.advance(4.6)
    mesh.send("robot_0", "peer_poses", "stale routes")
    assert mesh.received[("robot_1", "peer_poses")] == [sent]
    drops = mesh.relay.gate.counters()["robot_0"]["robot_1"]["peer_poses"]["drops"]
    assert drops == {"stale": 2, "disconnected": 1}

    # Fresh routes again: no credit survives the stale interval, so the
    # first message after recovery is dropped, and the next interval pays.
    mesh.advance(4.7, connectivity(1, 470, link))
    mesh.send("robot_0", "peer_poses", "right after recovery")
    assert mesh.received[("robot_1", "peer_poses")] == [sent]
    mesh.advance(5.2, connectivity(1, 520, link))
    later = mesh.send("robot_0", "peer_poses", "after a fresh interval")
    assert mesh.received[("robot_1", "peer_poses")] == [sent, later]
    drops = mesh.relay.gate.counters()["robot_0"]["robot_1"]["peer_poses"]["drops"]
    assert drops == {"stale": 2, "disconnected": 1, "budget": 1}


def _mesh_relay_actions():
    """session.launch.py's mesh_relay_actions, without the launch package."""
    launch = REPO / "swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py"
    tree = ast.parse(launch.read_text())
    function = next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == "mesh_relay_actions"
    )
    namespace = {"REPO": REPO, "sys": sys, "ExecuteProcess": lambda **kw: kw}
    exec(compile(ast.Module([function], []), str(launch), "exec"), namespace)
    return namespace["mesh_relay_actions"]


def test_session_starts_the_relay():
    actions = _mesh_relay_actions()
    (relay,) = actions({}, "robot_", 3)
    cmd = relay["cmd"]
    assert Path(cmd[1]) == Path(relay_module.__file__).resolve()
    assert cmd[2:4] == ["--robots", "robot_0,robot_1,robot_2"]
    assert cmd[-1] == "use_sim_time:=true"
    cmake = (REPO / "swarmdeck_ros/src/swarmdeck_sim/CMakeLists.txt").read_text()
    assert "nodes/swarmdeck_mesh_relay.py" in cmake


def test_relay_comms_mode_debug_override(mesh):
    # Disconnected in realistic mode -> dropped.
    mesh.advance(0.0, connectivity(1, 0, []))
    mesh.advance(1.0, connectivity(1, 100, []))
    mesh.send("robot_0", "peer_poses", "dropped")
    assert mesh.received[("robot_1", "peer_poses")] == []

    # Flip perfect_comms debug override ON via /swarmdeck/mesh/comms_mode -> delivered.
    mesh.graph.publish(
        relay_module.COMMS_MODE_TOPIC, json.dumps({"perfect_comms": True})
    )
    sent = mesh.send("robot_0", "peer_poses", "delivered-in-debug")
    assert mesh.received[("robot_1", "peer_poses")] == [sent]

    # Flip back to realistic mode -> dropped again.
    mesh.graph.publish(
        relay_module.COMMS_MODE_TOPIC, json.dumps({"perfect_comms": False})
    )
    mesh.send("robot_0", "peer_poses", "dropped-again")
    assert mesh.received[("robot_1", "peer_poses")] == [sent]
