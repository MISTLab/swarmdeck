#!/usr/bin/env python3
"""Deliver simulated robot-to-robot traffic over mesh routes only (spec §9.2).

In the simulator each robot publishes its peer channels on
``/swarmdeck/mesh/tx/<robot>/<channel>`` and hears each source on
``/swarmdeck/mesh/rx/<robot>/<source>/<channel>`` (adapters/mesh_transport.py).
This node is the only publisher of the ``rx`` topics: it copies a message to a
recipient when one MeshGate, fed by the bridge's ``/swarmdeck/mesh_connectivity``
snapshots, allows it. Messages are counted in serialized ROS bytes and passed on
undecoded; nothing is queued. Until the first fresh snapshot nothing passes.

    swarmdeck_mesh_relay.py --robots robot_0,robot_1 --ros-args -p use_sim_time:=true
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

# The adapters package sits at the repository root in the source tree, and at
# /app (already on the path) in the sim image.
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from adapters.exploration_telemetry import emit_event
from adapters.mesh_transport import (  # noqa: E402
    COMMS_MODE_TOPIC,
    CONNECTIVITY_TOPIC,
    MESH_CHANNELS,
    MeshGate,
    reject_json_constant,
    mesh_rx_topic,
    mesh_topics,
)

try:
    import rclpy
    from rclpy.qos import (
        QoSDurabilityPolicy,
        QoSHistoryPolicy,
        QoSProfile,
        QoSReliabilityPolicy,
    )
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String
except ImportError:  # Unit tests drive the relay through a fake node.
    rclpy = None
    serialize_message = None
    String = None

PEER_DEPTH = 20


def connectivity_qos():
    """The bridge's publisher QoS: reliable, volatile, depth 1."""
    if rclpy is None:
        return 1
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
    )


def comms_mode_qos():
    """Latched debug comms override QoS: reliable, transient-local, depth 1."""
    if rclpy is None:
        return 1
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class MeshRelay:
    """One MeshGate for every peer channel of the fleet, wired onto ``node``."""

    def __init__(
        self,
        node,
        robot_ids: list[str],
        *,
        serialize=None,
        wall_clock=time.monotonic,
    ) -> None:
        self.node = node
        self.robot_ids = list(robot_ids)
        self.gate = MeshGate(self.robot_ids)
        self.serialize = serialize or serialize_message
        self.wall_clock = wall_clock
        self._event_second = None
        node.create_subscription(
            String, CONNECTIVITY_TOPIC, self.on_connectivity, connectivity_qos()
        )
        node.create_subscription(
            String, COMMS_MODE_TOPIC, self.on_comms_mode, comms_mode_qos()
        )
        # (source, channel) -> [(destination, rx publisher)]
        self.recipients: dict[tuple[str, str], list] = {}
        for channel in MESH_CHANNELS:
            for source in self.robot_ids:
                self.recipients[(source, channel)] = [
                    (
                        destination,
                        node.create_publisher(
                            String,
                            mesh_rx_topic(destination, source, channel),
                            PEER_DEPTH,
                        ),
                    )
                    for destination in self.robot_ids
                ]
                tx, _ = mesh_topics(source, self.robot_ids, channel)
                node.create_subscription(
                    String,
                    tx,
                    lambda msg, source=source, channel=channel: self.relay(
                        source, channel, msg
                    ),
                    PEER_DEPTH,
                )

    def add_cslam_routes(self, sensor_type="lidar", *, message_loader=None) -> None:
        """Wire only the manifest's peer endpoints, with their generated types.

        Depths match C-SLAM, but both sides are volatile: reconnecting or late
        subscribers must never replay DDS history around the gate. C-SLAM's
        local-descriptor types share a topic and cannot coexist in FastDDS.
        The lidar default matches peer.launch.py's hardcoded lidar handler;
        change both together when deploying a camera-based fleet.
        """
        if sensor_type not in ("lidar", "stereo", "rgbd"):
            raise ValueError(f"unknown C-SLAM sensor type {sensor_type!r}")
        unused_type = (
            "cslam_common_interfaces/msg/LocalImageDescriptors"
            if sensor_type == "lidar"
            else "cslam_common_interfaces/msg/LocalPointCloudDescriptors"
        )
        if self.robot_ids != [f"robot_{i}" for i in range(len(self.robot_ids))]:
            raise ValueError("C-SLAM mesh peers must be named robot_<index> in order")
        if message_loader is None:
            from rosidl_runtime_py.utilities import get_message

            message_loader = get_message
        manifest = (
            Path(__file__).resolve().parents[4] / "deploy/cslam/mesh_endpoints.json"
        )
        entries = json.loads(manifest.read_text())["endpoints"]
        for entry in entries:
            if entry["scope"] != "peer" or entry["message_type"] == unused_type:
                continue
            message_type = message_loader(entry["message_type"])
            indices = (
                range(len(self.robot_ids)) if "{N}" in entry["channel"] else [None]
            )
            for index in indices:
                channel = entry["channel"].format(N=index)
                owner = self.robot_ids[index] if index is not None else None
                sources = (
                    [owner] if entry["publisher_owner"] == "robot_N" else self.robot_ids
                )
                destinations = (
                    [owner]
                    if entry["subscriber_owners"] == ["robot_N"]
                    else self.robot_ids
                )
                for source in sources:
                    recipients = [
                        (
                            destination,
                            self.node.create_publisher(
                                message_type,
                                f"/swarmdeck/mesh/rx/{destination}/{source}/{channel}",
                                entry["qos"]["depth"],
                            ),
                        )
                        for destination in destinations
                    ]
                    tx = f"/swarmdeck/mesh/tx/{source}/{channel}"
                    self.node.create_subscription(
                        message_type,
                        tx,
                        lambda msg, source=source, channel=channel, recipients=recipients: self._relay_to(
                            source, channel, msg, recipients
                        ),
                        entry["qos"]["depth"],
                    )

    def sim_s(self) -> float:
        return self.node.get_clock().now().nanoseconds / 1e9

    def on_comms_mode(self, msg) -> None:
        raw = getattr(msg, "data", msg)
        try:
            payload = json.loads(raw, parse_constant=reject_json_constant)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return
        perfect = payload.get("perfect_comms")
        if type(perfect) is not bool:
            return
        if self.gate.perfect_override != perfect:
            self.gate.perfect_override = perfect
            logger = getattr(self.node, "get_logger", None)
            if callable(logger):
                mode_name = "perfect (debug)" if perfect else "realistic multi-hop"
                logger().info(f"mesh relay comms mode switched to {mode_name}")

    def on_connectivity(self, msg) -> None:
        try:
            snapshot = json.loads(msg.data, parse_constant=reject_json_constant)
            self.gate.update(snapshot, self.wall_clock())
        except (TypeError, ValueError) as exc:
            # Not adopted: the routes in force age out instead.
            self.node.get_logger().warning(f"mesh snapshot rejected: {exc}")
            return
        if self.gate.snapshot is not snapshot:
            return
        second = (snapshot["epoch"], int(snapshot["sim_s"]))
        if second != self._event_second:
            self._emit_counters(snapshot["sim_s"])
            self._event_second = second

    def _emit_counters(self, stamp):
        # Retain counters() nesting in every fragment, never truncate counters.
        counters = self.gate.counters()
        for source in self.robot_ids:
            destinations = counters.get(source, {})
            try:
                emit_event("mesh", source, {source: destinations}, stamp)
                continue
            except ValueError:
                if not destinations:
                    raise
            for destination, channels in destinations.items():
                try:
                    emit_event("mesh", source, {source: {destination: channels}}, stamp)
                    continue
                except ValueError:
                    if not channels:
                        raise
                for channel, stats in channels.items():
                    # A single oversize unit is an error, not missing evidence.
                    emit_event(
                        "mesh", source, {source: {destination: {channel: stats}}}, stamp
                    )

    def relay(self, source: str, channel: str, msg) -> None:
        self._relay_to(source, channel, msg, self.recipients[(source, channel)])

    def _relay_to(self, source: str, channel: str, msg, recipients) -> None:
        nbytes = len(self.serialize(msg))
        sim_s, wall_s = self.sim_s(), self.wall_clock()
        for destination, publisher in recipients:
            if self.gate.allow(source, destination, nbytes, channel, sim_s, wall_s):
                publisher.publish(msg)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--robots", required=True, help="comma-separated fleet robot IDs"
    )
    parser.add_argument(
        "--cslam-sensor-type", choices=("lidar", "stereo", "rgbd"), default="lidar"
    )
    args, ros_args = parser.parse_known_args(argv if argv is not None else sys.argv[1:])
    robot_ids = [robot for robot in args.robots.split(",") if robot]
    rclpy.init(args=ros_args)
    node = rclpy.create_node("swarmdeck_mesh_relay")
    try:
        relay = MeshRelay(node, robot_ids)
        relay.add_cslam_routes(args.cslam_sensor_type)
        node.get_logger().info(f"relaying peer channels for {', '.join(robot_ids)}")
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
