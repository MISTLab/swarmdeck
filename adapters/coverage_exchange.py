"""Carry native operational attempts over the existing mesh, without inferring failures."""

import json
import os

from adapters.mesh_transport import PeerTransport, mesh_rx_topic

MAX_BYTES = 65536
MAX_OPERATOR_BYTES = 4 * 1024 * 1024


def decode_snapshot(data, max_bytes=MAX_BYTES):
    if not isinstance(data, str) or len(data.encode("utf-8")) > max_bytes:
        raise ValueError("coverage snapshot size")
    value = json.loads(data)
    if (
        not isinstance(value, dict)
        or type(value.get("version")) is not int
        or value.get("version") != 1
    ):
        raise ValueError("coverage snapshot version")
    for field in ("source_robot", "boot", "sequence"):
        if type(value.get(field)) is not int or not 0 <= value[field] < 2**64:
            raise ValueError("coverage snapshot identity")
    if type(value.get("robot_type")) is not int or not 0 <= value["robot_type"] <= 3:
        raise ValueError("coverage robot type")
    if not isinstance(value.get("deployment_frame"), str):
        raise ValueError("coverage deployment")
    for field in ("offers", "results", "cells"):
        if not isinstance(value.get(field), list):
            raise ValueError("coverage snapshot entries")
    if len(value["offers"]) > 16 or len(value["results"]) > 16:
        raise ValueError("coverage active attempt limit")
    for entry in value["cells"]:
        if not isinstance(entry, dict) or entry.get("state") not in (
            "blocked",
            "unreachable",
        ):
            raise ValueError("coverage cell state")
        cell = entry.get("cell")
        if not isinstance(cell, dict) or cell.get("layer") not in ("ground", "aerial"):
            raise ValueError("coverage cell layer")
        if not all(
            type(cell.get(axis)) is int and -(2**63) <= cell[axis] < 2**63
            for axis in ("x", "y", "z")
        ):
            raise ValueError("coverage cell coordinates")
        if cell["layer"] == "ground" and cell["z"] != 0:
            raise ValueError("coverage ground column")
        mask = entry.get("eligible_types")
        failures = entry.get("failures")
        if (
            type(mask) is not int
            or not 0 < mask < 16
            or not isinstance(failures, list)
            or len(failures) > 4
        ):
            raise ValueError("coverage failure types")
        completed = set()
        for failure in failures:
            if not isinstance(failure, dict):
                raise ValueError("coverage failure")
            kind = failure.get("robot_type")
            if type(kind) is not int or not 0 <= kind <= 3 or not mask & (1 << kind):
                raise ValueError("coverage failure type")
            if type(failure.get("terminal")) is not bool:
                raise ValueError("coverage failure completion")
            if (
                not isinstance(failure.get("reason"), str)
                or not 0 < len(failure["reason"]) <= 128
            ):
                raise ValueError("coverage failure reason")
            for field in ("source_robot", "planner_epoch", "attempt_sequence"):
                if (
                    type(failure.get(field)) is not int
                    or not 0 <= failure[field] < 2**64
                ):
                    raise ValueError("coverage failure provenance")
            if failure["terminal"]:
                completed.add(kind)
        if entry["state"] == "unreachable" and any(
            mask & (1 << kind) and kind not in completed for kind in range(4)
        ):
            raise ValueError("unreachable without every eligible type")
    return value


class CoverageExchange:
    """Native code owns offer selection, revision checks and completion policy.

    The relay binds the envelope to the actual mesh source. Repeated native
    snapshots are deliberately delivered: their sequence makes replay
    idempotent and periodic publication recovers dropped mesh packets.
    """

    def __init__(self, authority):
        from std_msgs.msg import String

        self.authority = authority
        self.bridge = authority.bridge
        self.message_type = String
        self.local = None
        self.retired_boots = set()
        self.boot = None
        self.heads = {}
        bridge = self.bridge
        transport = getattr(bridge, "peer_transport", None)
        if not isinstance(transport, PeerTransport):
            names = json.loads(os.environ.get("SWARMDECK_PEER_NAMES") or "[]")
            if not names:
                names = [bridge.id]
            transport = PeerTransport(bridge.node, bridge.id, robot_ids=names)
        self.names = tuple(transport.robot_ids) or (bridge.id,)
        self.indices = {name: i + 1 for i, name in enumerate(self.names)}
        if bridge.id not in self.indices:
            raise ValueError("coverage exchange robot missing from fleet")
        self.outbound = transport.create_publisher(String, "coverage_link", 10)
        self.inbound = bridge.node.create_publisher(
            String, f"/{bridge.id}/mgg/coverage_peer_state", 10
        )
        self.subscription = bridge.node.create_subscription(
            String, f"/{bridge.id}/mgg/coverage_attempts", self.receive_local, 10
        )
        try:
            from rclpy.qos import QoSProfile, DurabilityPolicy

            operator_qos = QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
        except ImportError:
            operator_qos = 1
        self.operator_subscription = bridge.node.create_subscription(
            String,
            f"/{bridge.id}/mgg/coverage_failures",
            self.receive_operator,
            operator_qos,
        )
        if transport.architecture == "v2":
            self.peers = [
                bridge.node.create_subscription(
                    String,
                    mesh_rx_topic(bridge.id, source, "coverage_link"),
                    lambda message, source=source: self.receive_peer(message, source),
                    10,
                )
                for source in self.names
                if source != bridge.id
            ]
        else:
            self.peers = transport.create_subscription(
                String, "coverage_link", self.receive_peer, 10
            )

    def in_deployment(self, value):
        current = self.authority.current()
        return current is not None and value["deployment_frame"] == (
            "deployment:" + current["mission_id"]
        )

    def receive_local(self, message):
        try:
            value = decode_snapshot(message.data)
            if value["source_robot"] != self.indices[
                self.bridge.id
            ] or not self.in_deployment(value):
                return
            if not self.accept_local(value, "mesh"):
                return
            envelope = json.dumps(
                {"robot_id": self.bridge.id, "snapshot": value}, allow_nan=False
            )
            if len(envelope.encode("utf-8")) <= MAX_BYTES:
                self.outbound.publish(self.message_type(data=envelope))
        except (ValueError, TypeError, KeyError, AttributeError):
            return

    def accept_local(self, value, channel):
        if value["boot"] in self.retired_boots:
            return False
        if self.boot is not None and value["boot"] != self.boot:
            if len(self.retired_boots) >= 64:
                return False
            self.retired_boots.add(self.boot)
            self.heads.clear()
            self.local = None
        self.boot = value["boot"]
        previous = self.heads.get(channel)
        if previous is not None and (
            value["sequence"] < previous["sequence"]
            or (value["sequence"] == previous["sequence"] and value != previous)
        ):
            return False
        self.heads[channel] = value
        return True

    def receive_operator(self, message):
        try:
            value = decode_snapshot(message.data, MAX_OPERATOR_BYTES)
            if value["source_robot"] != self.indices[
                self.bridge.id
            ] or not self.in_deployment(value):
                return
            if self.accept_local(value, "operator"):
                self.local = value
        except (ValueError, TypeError, KeyError, AttributeError):
            return

    def receive_peer(self, message, source=None):
        try:
            if len(message.data.encode("utf-8")) > MAX_BYTES:
                return
            envelope = json.loads(message.data)
            sender = envelope["robot_id"]
            if sender == self.bridge.id or sender not in self.indices:
                return
            if source is not None and sender != source:
                return
            encoded = json.dumps(envelope["snapshot"], allow_nan=False)
            value = decode_snapshot(encoded)
            if value["source_robot"] != self.indices[sender] or not self.in_deployment(
                value
            ):
                return
            self.inbound.publish(self.message_type(data=encoded))
        except (ValueError, TypeError, KeyError, AttributeError):
            return

    def status(self):
        value, current = self.local, self.authority.current()
        if value is None or current is None or not self.in_deployment(value):
            return None
        evidence = value.get("evidence") or {}
        if any(
            current.get(field) is None
            for field in (
                "component_id",
                "geometry_revision",
                "map_epoch",
                "solution_order",
                "solution_origin",
            )
        ):
            return None
        if not all(
            (
                value.get("component_id") == current.get("component_id"),
                value.get("geometry_revision") == current.get("geometry_revision"),
                evidence.get("map_epoch") == current.get("map_epoch"),
                evidence.get("solution_order") == current.get("solution_order"),
                evidence.get("solution_origin") == current.get("solution_origin"),
            )
        ):
            return None
        return {"cells": value["cells"], "deployment_frame": value["deployment_frame"]}
