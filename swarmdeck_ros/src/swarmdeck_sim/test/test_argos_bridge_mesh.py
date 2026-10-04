"""SDB4 framing, validation and epoch fencing through the socket server."""

import copy
import json
import struct
from unittest.mock import Mock

import pytest

from test_argos_bridge_packets import Socket, bridge, packet, rig  # noqa: F401


def snapshot(disconnected=False):
    nodes = ("base_station", "robot_0", "robot_1")
    routes = []
    for source in nodes:
        for destination in nodes:
            reachable = not disconnected or source == destination
            hops = abs(nodes.index(source) - nodes.index(destination))
            routes.append(
                dict(
                    source=source,
                    destination=destination,
                    reachable=reachable,
                    hops=hops if reachable else None,
                    rate_mbps=(
                        (300.0 if hops == 0 else 61.6 / hops) if reachable else 0.0
                    ),
                )
            )
    return dict(
        version=1,
        range_m=50.0,
        unlimited=False,
        cap_bandwidth=True,
        base_station="base_station",
        routes=routes,
    )


def mesh_block(tick=100, payload=None):
    raw = json.dumps(snapshot() if payload is None else payload).encode()
    return struct.pack("<II", tick, len(raw)) + raw


def observation(tick=100, block=None, magic=b"SDB4"):
    robots = b"".join(
        b"\x07" + rid.encode() + packet(tick, hits=1)[2:]
        for rid in ("robot_0", "robot_1")
    )
    return (
        struct.pack("<4sIII", magic, tick, 100, 2)
        + robots
        + (mesh_block(tick) if block is None else block)
    )


class Connection(Socket):
    def __init__(self, data):
        super().__init__(data)
        self.closed = False
        self.command_bytes = bytearray()

    def close(self):
        self.closed = True

    def sendall(self, data):
        self.command_bytes.extend(data)


def serve(rig, *streams):
    node, robot = rig
    robots = {rid: copy.deepcopy(robot) for rid in ("robot_0", "robot_1")}
    for robot in robots.values():
        robot.velocity_at = lambda _: (0.0, 0.0)
        robot.pending_teleport = None
    node.robots = robots
    node._robot = robots.__getitem__
    node.pub_clock = Mock()
    node.pub_mesh = Mock()
    node.world_reset_pending = False
    node.running = True
    connections = [Connection(data) for data in streams]
    pending = iter(connections)

    def accept():
        try:
            return next(pending), None
        except StopIteration:
            node.running = False
            raise OSError("test server stopped")

    node.server = Mock(accept=accept)
    node._serve()
    published = [
        json.loads(c.args[0].data) for c in node.pub_mesh.publish.call_args_list
    ]
    return node, connections, published


def test_sdb4_mesh_after_sensor_blocks(rig):
    node, (sock,), published = serve(rig, observation())
    assert len(published) == 1
    assert published[0]["sim_s"] == 1.0
    assert published[0]["tick"] == 100
    assert published[0]["epoch"] == 4
    route = next(
        r
        for r in published[0]["routes"]
        if r["source"] == "base_station" and r["destination"] == "robot_1"
    )
    assert route["hops"] == 2
    assert route["rate_mbps"] == pytest.approx(30.8)
    assert sock.command_bytes[:5] == b"SDCM2"
    assert struct.unpack_from("<II", sock.command_bytes, 5) == (100, 2)
    for robot in node.robots.values():
        robot.pub_points.publish.assert_called_once()
        robot.pub_image.publish.assert_called_once()
    assert sock.closed


def test_sdb3_is_rejected_not_misparsed(rig):
    node, (sock,), published = serve(rig, observation(magic=b"SDB3", block=b""))
    assert published == []
    assert sock.closed
    assert sock.command_bytes == b""
    node.pub_clock.publish.assert_not_called()


def test_mesh_reconnect_and_rewind_change_epoch(rig):
    reset = snapshot(disconnected=True)
    _, sockets, published = serve(
        rig,
        observation() + observation(10, mesh_block(10, reset)),
        observation(20, mesh_block(20, reset)),
    )
    assert [p["epoch"] for p in published] == [4, 5, 6]
    assert [p["tick"] for p in published] == [100, 10, 20]
    for p in published[1:]:
        assert p["routes"] == reset["routes"]
    assert all(sock.closed for sock in sockets)


@pytest.mark.parametrize(
    "bad",
    [
        "nan",
        "infinity",
        "overflow",
        "oversize",
        "truncated",
        "utf8",
        "json",
        "missing_pair",
        "duplicate",
        "future_tick",
        "stale_tick",
        "bad_hops",
        "missing_medium",
        "missing_hops",
    ],
)
def test_mesh_rejects_nan_oversize_and_truncation(rig, bad):
    payload = snapshot()
    if bad in ("nan", "infinity", "overflow"):
        payload["routes"][1]["rate_mbps"] = float("nan" if bad == "nan" else "inf")
        block = mesh_block(payload=payload)
        if bad == "overflow":
            block = block.replace(b"Infinity", b"1e999999")
    elif bad == "oversize":
        block = struct.pack("<II", 100, 1024 * 1024 + 1)
    elif bad == "truncated":
        block = mesh_block()[:-1]
    elif bad in ("utf8", "json"):
        block = struct.pack("<II", 100, 1) + (b"\xff" if bad == "utf8" else b"{")
    elif bad in ("missing_pair", "duplicate"):
        (
            payload["routes"].pop()
            if bad == "missing_pair"
            else payload["routes"].append(payload["routes"][0])
        )
        block = mesh_block(payload=payload)
    elif bad in ("future_tick", "stale_tick"):
        block = mesh_block(101 if bad == "future_tick" else 0)
    elif bad == "missing_hops":
        payload = snapshot(disconnected=True)
        del payload["routes"][1]["hops"]
        block = mesh_block(payload=payload)
    elif bad == "bad_hops":
        payload["routes"][1]["hops"] = None
        block = mesh_block(payload=payload)
    else:
        block = struct.pack("<II", 100, 0)
    _, (sock,), published = serve(
        rig, observation(200 if bad == "stale_tick" else 100, block)
    )
    assert published == []
    assert sock.closed
    assert sock.command_bytes == b""


def test_mesh_unreachable_hops_are_null(rig):
    payload = snapshot(disconnected=True)
    _, _, published = serve(rig, observation(block=mesh_block(payload=payload)))
    assert len(published) == 1
    assert all(r["hops"] is None for r in published[0]["routes"] if not r["reachable"])


def test_mesh_invalid_snapshot_then_reconnect_has_no_cached_routes(rig):
    reset = snapshot(disconnected=True)
    _, sockets, published = serve(
        rig,
        observation() + observation(10, mesh_block(10)[:-1]),
        observation(20, mesh_block(20, reset)),
    )
    assert [p["epoch"] for p in published] == [4, 6]
    assert published[-1]["routes"] == reset["routes"]
    assert all(sock.closed for sock in sockets)


def test_visual_consumer_drains_mesh_before_next_observation(monkeypatch, tmp_path):
    import importlib.util
    from pathlib import Path

    path = Path(__file__).resolve().parents[4] / "tests/integration/run_visual_test.py"
    spec = importlib.util.spec_from_file_location("mesh_visual_test", path)
    visual = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(visual)
    sock = Connection(observation() + observation(110))
    server = Mock()
    server.accept.return_value = (sock, None)
    monkeypatch.setattr(visual.socket, "socket", lambda *_: server)
    rgbs, depths, scans, poses = visual.capture(str(tmp_path / "bridge.sock"), 2)
    for products in (rgbs, depths, scans, poses):
        assert set(products) == {"robot_0", "robot_1"}
    assert sock.command_bytes.count(b"SDCM2") == 2
    assert sock.data.read() == b""
    assert sock.closed


def test_mesh_qos_is_reliable_volatile_depth_one(rig, monkeypatch, tmp_path):
    from types import SimpleNamespace as NS

    monkeypatch.setattr(bridge.ArgosBridge, "create_publisher", Mock(), raising=False)
    monkeypatch.setattr(bridge.ArgosBridge, "create_service", Mock(), raising=False)
    monkeypatch.setattr(bridge.ArgosBridge, "get_logger", Mock(), raising=False)
    monkeypatch.setattr(bridge, "QoSProfile", NS, raising=False)
    monkeypatch.setattr(
        bridge, "QoSReliabilityPolicy", NS(RELIABLE="reliable"), raising=False
    )
    monkeypatch.setattr(
        bridge, "QoSDurabilityPolicy", NS(VOLATILE="volatile"), raising=False
    )
    monkeypatch.setattr(
        bridge, "QoSHistoryPolicy", NS(KEEP_LAST="keep_last"), raising=False
    )
    monkeypatch.setattr(bridge, "Trigger", object, raising=False)
    monkeypatch.setattr(bridge.socket, "socket", Mock())
    monkeypatch.setattr(bridge.threading, "Thread", Mock())

    # In non-ROS tests Node is object; replace that base's __init__ via a shim.
    class Node:
        def __init__(self, *args):
            pass

    monkeypatch.setattr(bridge, "super", lambda: Node(), raising=False)
    node = bridge.ArgosBridge(str(tmp_path / "bridge.sock"))
    calls = [
        c
        for c in node.create_publisher.call_args_list
        if c.args[1] == "/swarmdeck/mesh_connectivity"
    ]
    assert len(calls) == 1
    qos = calls[0].args[2]
    assert (qos.reliability, qos.durability, qos.depth) == ("reliable", "volatile", 1)
