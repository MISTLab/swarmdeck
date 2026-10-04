"""C-SLAM relay contract, also executable with real ROS and no pytest dependency.

SWARMDECK_TEST_REAL_ROS=1 selects actual DDS, generated messages and CDR sizes.
The host uses a typed graph with transient-local history, never mocks MeshGate.
"""

import json
import os
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "swarmdeck_ros/src/swarmdeck_sim/nodes"))
import swarmdeck_mesh_relay as relay_module

REAL_ROS = os.environ.get("SWARMDECK_TEST_REAL_ROS") == "1"
MANIFEST = json.loads((REPO / "deploy/cslam/mesh_endpoints.json").read_text())
PEERS = [entry for entry in MANIFEST["endpoints"] if entry["scope"] == "peer"]
ROBOTS = ["robot_0", "robot_1", "robot_2"]

if REAL_ROS:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.serialization import serialize_message
    from rosidl_runtime_py.utilities import get_message
    from cslam.epoch_fence import EpochFence
else:
    # Exercise the very same implementation that Dockerfile.cslam patches in.
    epoch_patch = (REPO / "deploy/patches/cslam-map-epoch.patch").read_text()
    epoch_source = epoch_patch.split("+++ b/cslam/cslam/epoch_fence.py\n", 1)[1]
    epoch_source = epoch_source.split("--- a/", 1)[0]
    epoch_namespace = {}
    exec(
        "\n".join(
            line[1:] for line in epoch_source.splitlines() if line.startswith("+")
        ),
        epoch_namespace,
    )
    EpochFence = epoch_namespace["EpochFence"]
    _message_types = {}

    def get_message(name):
        if name not in _message_types:
            _message_types[name] = type(name.rsplit("/", 1)[-1], (NS,), {})
        return _message_types[name]

    def serialize_message(msg):
        return b"\x00\x01\x00\x00" + json.dumps(vars(msg), sort_keys=True).encode()


def qos(depth=100, transient=False):
    if not REAL_ROS:
        return NS(depth=depth, transient=transient)
    return QoSProfile(
        depth=depth,
        durability=(
            DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE
        ),
    )


class FakeGraph:
    def __init__(self):
        self.subscriptions = []
        self.publishers = []

    def create_publisher(self, message_type, topic, profile):
        history = []

        def publish(msg):
            if getattr(profile, "transient", False):
                history[:] = [msg]
            for sub_type, sub_topic, callback in self.subscriptions:
                if (sub_type, sub_topic) == (message_type, topic):
                    callback(msg)

        pub = NS(publish=publish)
        self.publishers.append((message_type, topic, profile, history))
        return pub

    def create_subscription(self, message_type, topic, callback, profile):
        self.subscriptions.append((message_type, topic, callback))
        if getattr(profile, "transient", False):
            for pub_type, pub_topic, _, history in self.publishers:
                if (pub_type, pub_topic) == (message_type, topic):
                    for msg in history:
                        callback(msg)

    def get_logger(self):
        return NS(warning=lambda *_: None)


def snapshot(tick, connected=True, epoch=1):
    routes = []
    for source in [*ROBOTS, "base_station"]:
        for destination in [*ROBOTS, "base_station"]:
            up = connected or source == destination
            routes.append(
                dict(
                    source=source,
                    destination=destination,
                    reachable=up,
                    hops=(0 if source == destination else 1) if up else None,
                    rate_mbps=(300.0 if source == destination else 2.0) if up else 0.0,
                )
            )
    return NS(
        data=json.dumps(
            dict(
                version=1,
                epoch=epoch,
                tick=tick,
                sim_s=tick / 100,
                range_m=50.0,
                unlimited=False,
                cap_bandwidth=True,
                base_station="base_station",
                routes=routes,
            )
        )
    )


class MeshCslamDelivery(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        if REAL_ROS:
            rclpy.init()
            self.node = rclpy.create_node("mesh_delivery_test")
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
        else:
            self.node = FakeGraph()
        self.addCleanup(self.close)
        self.relay = relay_module.MeshRelay(
            self.node, ROBOTS, serialize=serialize_message, wall_clock=lambda: self.now
        )
        self.relay.sim_s = lambda: self.now
        sensor_type = "lidar"
        if self._testMethodName.endswith("LocalImageDescriptors"):
            sensor_type = "stereo"
        elif "registration_" in self._testMethodName:
            sensor_type = self._testMethodName.rsplit("_", 1)[1]
        self.sensor_type = sensor_type
        self.relay.add_cslam_routes(sensor_type, message_loader=get_message)

    def close(self):
        if REAL_ROS:
            self.executor.shutdown()
            self.node.destroy_node()
            rclpy.shutdown()

    def spin(self, seconds=0.15):
        if REAL_ROS:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                self.executor.spin_once(timeout_sec=0.01)

    def publisher(self, message_type, topic, transient=False):
        pub = self.node.create_publisher(message_type, topic, qos(transient=transient))
        if REAL_ROS:
            deadline = time.monotonic() + 5
            while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
                self.spin(0.02)
            self.assertGreater(pub.get_subscription_count(), 0, topic)
        return pub

    def subscribe(self, message_type, topic, transient=False, callback=None):
        received = []
        self.node.create_subscription(
            message_type, topic, callback or received.append, qos(transient=transient)
        )
        self.spin(0.1)
        return received

    def update(self, tick, connected=True, epoch=1):
        self.now = tick / 100
        self.relay.on_connectivity(snapshot(tick, connected, epoch))

    def send(self, pub, msg):
        pub.publish(msg)
        self.spin()

    def peer_case(self, entry):
        # For directed channels {N}=1, so source 0 addresses robot 1. For
        # per-source channels {N}=0, so heartbeat source 0 broadcasts.
        index = 0 if entry["publisher_owner"] == "robot_N" else 1
        channel = entry["channel"].format(N=index)
        message_type = get_message(entry["message_type"])
        sent = message_type()
        received = {
            robot: self.subscribe(
                message_type, f"/swarmdeck/mesh/rx/{robot}/robot_0/{channel}"
            )
            for robot in ROBOTS
        }
        legacy = self.subscribe(message_type, entry["logical_topic"].format(N=index))
        pub = self.publisher(message_type, f"/swarmdeck/mesh/tx/robot_0/{channel}")
        self.update(0, False)
        self.update(100, False)
        self.send(pub, sent)
        self.assertEqual(received["robot_1"], [])
        self.assertEqual(received["robot_2"], [])
        self.update(150)
        self.update(200)
        self.send(pub, sent)
        self.assertEqual(received["robot_1"], [sent])
        directed = entry["subscriber_owners"] == ["robot_N"]
        self.assertEqual(received["robot_2"], [] if directed else [sent])
        self.assertEqual(legacy, [])
        for destination in (["robot_1"] if directed else ["robot_1", "robot_2"]):
            counters = self.relay.gate.counters()["robot_0"][destination][channel]
            self.assertEqual(counters["delivered_bytes"], len(serialize_message(sent)))
            self.assertEqual(counters["drops"], {"disconnected": 1})

    def test_transient_local_does_not_replay_disconnected_history(self):
        message_type = get_message("cslam_common_interfaces/msg/InterRobotLoopClosure")
        tx = "/swarmdeck/mesh/tx/robot_0/cslam_inter_robot_loop_closure"
        rx = "/swarmdeck/mesh/rx/robot_1/robot_0/cslam_inter_robot_loop_closure"
        pub = self.publisher(message_type, tx, transient=True)
        self.update(0, False)
        self.send(pub, message_type())
        self.update(50)
        self.update(100)
        late_subscriber_received = self.subscribe(message_type, rx)
        self.spin(0.3)
        self.assertEqual(late_subscriber_received, [])
        sent = message_type()
        self.send(pub, sent)
        self.assertEqual(late_subscriber_received, [sent])
        # Even a message delivered while connected is not retained by rx.
        later = self.subscribe(message_type, rx)
        self.spin(0.3)
        self.assertEqual(later, [])
        if REAL_ROS:
            for endpoint in self.node.get_publishers_info_by_topic(rx):
                self.assertEqual(
                    endpoint.qos_profile.durability, DurabilityPolicy.VOLATILE
                )
            for endpoint in self.node.get_subscriptions_info_by_topic(tx):
                self.assertEqual(
                    endpoint.qos_profile.durability, DurabilityPolicy.VOLATILE
                )

    def test_local_and_operator_streams_unchanged(self):
        self.update(0, False)
        for entry in MANIFEST["endpoints"]:
            if entry["scope"] == "peer":
                continue
            with self.subTest(topic=entry["logical_topic"], type=entry["message_type"]):
                message_type = get_message(entry["message_type"])
                topic = (
                    entry["logical_topic"]
                    .replace("{N}", "0")
                    .replace("{evaluation.gps_topic}", "gps")
                )
                received = []
                sub = self.node.create_subscription(
                    message_type, topic, received.append, qos()
                )
                pub = self.publisher(message_type, topic)
                sent = message_type()
                self.send(pub, sent)
                self.assertEqual(received, [sent])
                if REAL_ROS:
                    self.node.destroy_subscription(sub)
                    self.node.destroy_publisher(pub)
        self.assertEqual(self.relay.gate.counters(), {})

    def test_epoch_fence_still_rejects_stale_payload(self):
        from uuid import uuid4

        mission = str(uuid4())
        fence = EpochFence(mission, 1, 0, 3)
        message_type = get_message("cslam_common_interfaces/msg/InterRobotLoopClosure")
        adopted_old_epoch = []
        adopted = []

        def receive(msg):
            if fence.accept(msg, (0, 1)):
                adopted.append(msg)
                if msg.map_epoch == 0:
                    adopted_old_epoch.append(msg)

        self.subscribe(
            message_type,
            "/swarmdeck/mesh/rx/robot_1/robot_0/cslam_inter_robot_loop_closure",
            callback=receive,
        )
        pub = self.publisher(
            message_type, "/swarmdeck/mesh/tx/robot_0/cslam_inter_robot_loop_closure"
        )
        self.update(0)
        self.update(100)
        for epoch in (1, 0):
            msg = message_type()
            msg.mission_id = mission
            msg.publisher_robot_id = 0
            msg.map_epoch = epoch
            msg.robot_map_epochs = [epoch, 0, 0]
            self.send(pub, msg)
        self.assertEqual(len(adopted), 1)
        self.assertEqual(adopted_old_epoch, [])
        self.assertEqual(fence.epochs[0], 1)

    def test_channels_share_one_pair_budget(self):
        entry = next(
            entry for entry in PEERS if entry["family"] == "inter_robot_closures"
        )
        message_type = get_message(entry["message_type"])
        rx = "/swarmdeck/mesh/rx/robot_1/robot_0/cslam_inter_robot_loop_closure"
        received = self.subscribe(message_type, rx)
        pub = self.publisher(
            message_type, "/swarmdeck/mesh/tx/robot_0/cslam_inter_robot_loop_closure"
        )
        self.update(0)
        self.update(100)
        self.assertTrue(
            self.relay.gate.allow("robot_0", "robot_1", 250000, "coverage_link", 1, 1)
        )
        self.send(pub, message_type())
        self.assertEqual(received, [])
        self.assertEqual(
            self.relay.gate.counters()["robot_0"]["robot_1"][entry["channel"]]["drops"],
            {"budget": 1},
        )


def _registration_case(self):
    topic = "/swarmdeck/mesh/tx/robot_0/cslam_local_descriptors"
    expected = "cslam_common_interfaces/msg/" + (
        "LocalPointCloudDescriptors"
        if self.sensor_type == "lidar"
        else "LocalImageDescriptors"
    )
    if REAL_ROS:
        types = {
            info.topic_type for info in self.node.get_subscriptions_info_by_topic(topic)
        }
    else:
        types = {
            next(name for name, cls in _message_types.items() if cls is message_type)
            for message_type, name, _ in self.node.subscriptions
            if name == topic
        }
    self.assertEqual(types, {expected})


for _sensor_type in ("lidar", "stereo", "rgbd"):
    setattr(
        MeshCslamDelivery,
        "test_descriptor_registration_" + _sensor_type,
        _registration_case,
    )


# unittest cases, not pytest-only parametrization: every manifest peer type is
# mandatory in both the host red/green run and the real-ROS command in the plan.
for _entry in PEERS:

    def _case(self, entry=_entry):
        self.peer_case(entry)

    setattr(
        MeshCslamDelivery,
        "test_every_cslam_family_is_disconnected_"
        + _entry["message_type"].rsplit("/", 1)[1],
        _case,
    )


class MeshCslamDeployment(unittest.TestCase):
    def test_scenario_sets_peer_architecture(self):
        from deploy import simulation_launch as launch

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            config = root / "scenario.yaml"
            for value, expected in (("", "legacy"), ("legacy", "legacy"), ("v2", "v2")):
                config.write_text(
                    "fleet:\n  robot_count: 3\n  robot_prefix: robot_\n"
                    + (f"exploration_architecture: {value}\n" if value else "")
                )
                args = launch.parser().parse_args(["--scenario", str(config)])
                with (
                    patch.object(launch, "STATE_ROOT", root),
                    patch.dict(
                        os.environ, {"SWARMDECK_EXPLORATION_ARCHITECTURE": "v2"}
                    ),
                ):
                    spec = launch.build_spec(args, "mesh-test")
                    environment = launch.process_environment(spec)
                self.assertEqual(
                    environment["SWARMDECK_EXPLORATION_ARCHITECTURE"], expected
                )
            config.write_text(
                "fleet:\n  robot_count: 3\n  robot_prefix: robot_\nexploration_architecture: v3\n"
            )
            with (
                patch.object(launch, "STATE_ROOT", root),
                self.assertRaises(ValueError),
            ):
                launch.build_spec(args, "mesh-test")

    def test_compose_passes_peer_architecture_and_sim_packages_manifest(self):
        compose = (REPO / "deploy/compose/docker-compose.yml").read_text()
        peer_env = compose.split("environment: &peer-env", 1)[1].split("volumes:", 1)[0]
        self.assertIn(
            'SWARMDECK_EXPLORATION_ARCHITECTURE: "${SWARMDECK_EXPLORATION_ARCHITECTURE:-legacy}"',
            peer_env,
        )
        dockerfile = (REPO / "deploy/docker/Dockerfile.sim").read_text()
        self.assertIn(
            "COPY deploy/cslam/mesh_endpoints.json /app/deploy/cslam/mesh_endpoints.json",
            dockerfile,
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
