#!/usr/bin/env python3
"""Inter-robot transforms for MGG's roadmap merge.

MGG merges another robot's roadmap only with the transform from that robot's
planning frame into its own (``neighbour_pose_source: topic``). This node
publishes those transforms for one robot on ``/<robot>/mgg/neighbour_transforms``
as ``tf2_msgs/TFMessage``: ``header.frame_id`` is the robot's planning frame,
``child_frame_id`` the neighbour's, and the transform is T_ours_theirs.

Two sources, chosen with ``--robot-poses`` (``SWARMDECK_ROBOT_POSES``):

``cslam`` (the default, and the only one on hardware)
    C-SLAM's inter-robot estimate. Each peer's map authority
    (``/<robot>/map_authority``) carries ``T_component_planning``, its planning
    frame in its map component. Two robots in the same component give
    T_ours_theirs = inv(T_component_ours) @ T_component_theirs. Robots in
    different components have no transform, and share nothing, until C-SLAM
    links them.

``ground_truth`` (simulation only)
    The simulator's pose. The ARGoS bridge publishes ``/<robot>/ground_truth``
    (world <- base) beside ``/<robot>/odom`` (odom <- base) at the same tick,
    so world <- odom = ground_truth @ inv(odom) for every robot, from the start.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import threading
import time

import numpy as np

SOURCES = ("cslam", "ground_truth")
PUBLISH_PERIOD_S = 1.0
# Ground-truth samples kept per robot to pair with an odometry stamp.
MAX_TRUTH_SAMPLES = 400
# Odometry without a ground-truth sample of its own tick pairs with one this
# close; a robot at 0.5 m/s moves 2.5 cm in it.
MAX_PAIRING_GAP_NS = 50_000_000
MAX_AUTHORITY_BYTES = 32_768
# A placement not refreshed for this long (by a map authority, or by a paired
# ground-truth and odometry sample) is withdrawn: its source has stopped, and
# republishing the last value would keep MGG's TTL alive forever. Three of the
# peer bridge's 1 s authority heartbeats.
SOURCE_TTL_S = 3.0


def pose_matrix(position, orientation):
    """4x4 transform of a position (x, y, z) and a quaternion (x, y, z, w)."""
    x, y, z, w = (float(v) for v in orientation)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not norm > 1e-9 or not all(math.isfinite(float(v)) for v in position):
        raise ValueError("invalid pose")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    result = np.eye(4)
    result[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    result[:3, 3] = [float(v) for v in position]
    return result


def quaternion(rotation):
    """(x, y, z, w) of a proper rotation matrix."""
    m = np.asarray(rotation, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        return (
            (m[2, 1] - m[1, 2]) / s,
            (m[0, 2] - m[2, 0]) / s,
            (m[1, 0] - m[0, 1]) / s,
            0.25 * s,
        )
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    q[3] = (m[k, j] - m[j, k]) / s
    return tuple(q)


def rigid_transform(value):
    """A finite 4x4 rigid transform, or None."""
    try:
        matrix = np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        return None
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        return None
    rotation = matrix[:3, :3]
    if (
        not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6)
        or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-4)
        or np.linalg.det(rotation) <= 0.0
    ):
        return None
    return matrix


class CslamPoses:
    """Planning frames placed in C-SLAM map components, from map authorities.

    When two robots are in the same C-SLAM component, their relative transform
    comes directly from C-SLAM (`T_component_planning`). When they are still in
    separate C-SLAM components but both have a valid placement in the same
    surveyed deployment frame (from `/<robot>/mgg/mapping_snapshot`), fall back
    to the deployment-frame transform so peer roadmaps can merge immediately.
    """

    def __init__(self, clock=time.monotonic):
        self.placements = {}
        self.deployment_placements = {}
        self.clock = clock
        self._lock = threading.Lock()

    def update(self, robot, authority):
        """Record `robot`'s map authority (a parsed JSON dict)."""
        placement = None
        if (
            isinstance(authority, dict)
            and authority.get("robot_id") == robot
            and authority.get("state") != "resetting"
        ):
            component = authority.get("component_id")
            frame = str(authority.get("planning_frame") or "").lstrip("/")
            transform = rigid_transform(authority.get("T_component_planning"))
            if isinstance(component, str) and component and frame:
                if transform is not None:
                    placement = (component, frame, transform, self.clock())
        with self._lock:
            if placement is None:
                self.placements.pop(robot, None)
            else:
                self.placements[robot] = placement

    def update_deployment(
        self, robot, deployment_frame, component_id, t_deployment_component
    ):
        """Record `robot`'s deployment-frame placement from MappingSnapshot."""
        dep = None
        if (
            isinstance(deployment_frame, str)
            and deployment_frame
            and isinstance(component_id, str)
            and component_id
        ):
            transform = rigid_transform(t_deployment_component)
            if transform is not None:
                dep = (deployment_frame, component_id, transform)
        with self._lock:
            if dep is None:
                self.deployment_placements.pop(robot, None)
            else:
                self.deployment_placements[robot] = dep

    def transforms(self, robot):
        """(own frame, {peer: (peer frame, T_ours_theirs)}) for peers in
        `robot`'s component (or sharing `robot`'s deployment frame), each
        refreshed within SOURCE_TTL_S."""
        now = self.clock()
        with self._lock:
            fresh = {
                name: placement
                for name, placement in self.placements.items()
                if now - placement[3] <= SOURCE_TTL_S
            }
            deployments = dict(self.deployment_placements)
        own = fresh.get(robot)
        if own is None:
            return None, {}
        component, frame, t_component_ours, _ = own
        ours_component = np.linalg.inv(t_component_ours)
        own_dep = deployments.get(robot)
        own_dep_valid = own_dep is not None and own_dep[1] == component
        ours_deployment = (
            np.linalg.inv(own_dep[2] @ t_component_ours) if own_dep_valid else None
        )
        result = {}
        for peer, (peer_component, peer_frame, t_component_theirs, _) in sorted(
            fresh.items()
        ):
            if peer == robot:
                continue
            if peer_component == component:
                result[peer] = (peer_frame, ours_component @ t_component_theirs)
                continue
            if not own_dep_valid:
                continue
            peer_dep = deployments.get(peer)
            if (
                peer_dep is not None
                and peer_dep[0] == own_dep[0]
                and peer_dep[1] == peer_component
            ):
                result[peer] = (
                    peer_frame,
                    ours_deployment @ (peer_dep[2] @ t_component_theirs),
                )
        return frame, result


class GroundTruthPoses:
    """Odometry frames placed in the simulator's world frame."""

    def __init__(self, clock=time.monotonic):
        self.truth = {}
        self.world_odom = {}
        self.clock = clock

    def add_truth(self, robot, stamp_ns, t_world_base):
        samples = self.truth.setdefault(robot, {})
        samples[stamp_ns] = t_world_base
        while len(samples) > MAX_TRUTH_SAMPLES:
            del samples[next(iter(samples))]

    def add_odometry(self, robot, stamp_ns, frame, t_odom_base):
        """Pair odometry with the ground truth of its tick (the bridge stamps
        both from the tick counter), or the nearest within
        MAX_PAIRING_GAP_NS, and place the odometry frame in the world."""
        samples = self.truth.get(robot, {})
        t_world_base = samples.get(stamp_ns)
        if t_world_base is None and samples:
            nearest = min(samples, key=lambda stamp: abs(stamp - stamp_ns))
            if abs(nearest - stamp_ns) <= MAX_PAIRING_GAP_NS:
                t_world_base = samples[nearest]
        frame = str(frame).lstrip("/")
        if t_world_base is None or not frame:
            return False
        self.world_odom[robot] = (
            frame,
            t_world_base @ np.linalg.inv(t_odom_base),
            self.clock(),
        )
        return True

    def transforms(self, robot):
        """Like CslamPoses.transforms: only frames placed by a pair within
        SOURCE_TTL_S."""
        now = self.clock()
        fresh = {
            name: placement
            for name, placement in self.world_odom.items()
            if now - placement[2] <= SOURCE_TTL_S
        }
        own = fresh.get(robot)
        if own is None:
            return None, {}
        frame, t_world_ours, _ = own
        ours_world = np.linalg.inv(t_world_ours)
        return frame, {
            peer: (peer_frame, ours_world @ t_world_theirs)
            for peer, (peer_frame, t_world_theirs, _) in sorted(fresh.items())
            if peer != robot
        }


def selected_source(value=None):
    source = (value or os.environ.get("SWARMDECK_ROBOT_POSES") or "cslam").lower()
    if source not in SOURCES:
        raise ValueError(f"SWARMDECK_ROBOT_POSES must be one of {', '.join(SOURCES)}")
    return source


def peer_domain_id(env=None):
    """Return the cross-robot peer ROS_DOMAIN_ID when it differs from local."""
    source = os.environ if env is None else env
    raw_peer = (source.get("SWARMDECK_PEER_DOMAIN_ID") or "").strip()
    if not raw_peer:
        return None
    try:
        peer_id = int(raw_peer)
    except ValueError as exc:
        raise ValueError(
            f"SWARMDECK_PEER_DOMAIN_ID must be an integer, not {raw_peer!r}"
        ) from exc
    raw_local = (source.get("ROS_DOMAIN_ID") or "0").strip()
    try:
        local_id = int(raw_local) if raw_local else 0
    except ValueError:
        local_id = 0
    return peer_id if peer_id != local_id else None


def peer_robot_id_map(robot, peers, env=None):
    """Return {robot_name: 1-based MGG robot_id} from SWARMDECK_PEER_NAMES, or None."""
    source = os.environ if env is None else env
    raw = (source.get("SWARMDECK_PEER_NAMES") or "").strip()
    if not raw:
        return None
    try:
        names = json.loads(raw)
    except ValueError:
        return None
    if not isinstance(names, list) or robot not in names:
        return None
    if not all(isinstance(n, str) and n for n in names):
        return None
    return {name: idx + 1 for idx, name in enumerate(names)}


def qualified_peer_frame(peer, frame, cross_domain):
    """Disambiguate a peer's planning frame when bridging across ROS domains."""
    clean = str(frame or "").lstrip("/")
    if not cross_domain or not clean:
        return clean
    prefix = f"{peer}/"
    return clean if clean.startswith(prefix) else f"{prefix}{clean}"


def should_relay_peer_pose(payload: str, robot: str, *, outbound: bool) -> bool:
    """Return True when a ``/swarmdeck/peer_poses`` JSON payload should cross
    the local <-> peer-domain bridge without echoing back to its sender."""
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        return False
    if not isinstance(data, dict):
        return False
    sender = str(data.get("robot_id") or "")
    if not sender:
        return False
    return sender == robot if outbound else sender != robot


class Announcements:
    """Logs once when a neighbour has no transform and once when it gains one."""

    def __init__(self, robot, source, log):
        self.robot, self.source, self.log = robot, source, log
        self.missing = set()
        self.present = set()

    def update(self, peers, placed):
        for peer in peers:
            if peer in placed and peer not in self.present:
                self.present.add(peer)
                self.missing.discard(peer)
                self.log(f"{self.robot}: sharing roadmaps with {peer} ({self.source})")
            elif peer not in placed and peer not in self.missing:
                self.missing.add(peer)
                self.present.discard(peer)
                reason = (
                    "not in the same C-SLAM map component yet"
                    if self.source == "cslam"
                    else "no ground truth and odometry received yet"
                )
                self.log(
                    f"{self.robot}: no transform to {peer} ({reason}); its "
                    "roadmap is not merged"
                )


def transform_message(frame, peer_frame, transform, stamp):
    from geometry_msgs.msg import TransformStamped

    message = TransformStamped()
    message.header.stamp = stamp
    message.header.frame_id = frame
    message.child_frame_id = peer_frame
    t = message.transform
    t.translation.x, t.translation.y, t.translation.z = (
        float(v) for v in transform[:3, 3]
    )
    q = quaternion(transform[:3, :3])
    t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w = (float(v) for v in q)
    return message


def run(robot, peers, source):
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node("robot_poses", namespace=f"/{robot}/mgg")
    publisher = node.create_publisher(
        TFMessage, f"/{robot}/mgg/neighbour_transforms", 10
    )
    announcements = Announcements(robot, source, node.get_logger().info)
    peer_domain = peer_domain_id() if source == "cslam" else None
    peer_ctx = None
    peer_node = None
    peer_executor = None
    peer_thread = None

    if source == "cslam":
        poses = CslamPoses()

        def on_authority(peer, relay_pub=None):
            def handle(message):
                if len(message.data) > MAX_AUTHORITY_BYTES:
                    return
                try:
                    poses.update(peer, json.loads(message.data))
                except ValueError:
                    poses.update(peer, None)
                if relay_pub is not None:
                    relay_pub.publish(message)

            return handle

        if peer_domain is not None:
            peer_ctx = rclpy.Context()
            peer_ctx.init(domain_id=peer_domain)
            peer_node = rclpy.create_node(
                "robot_poses_peer", namespace=f"/{robot}/mgg", context=peer_ctx
            )
            own_authority_peer_pub = peer_node.create_publisher(
                String, f"/{robot}/map_authority", 5
            )
            node.create_subscription(
                String,
                f"/{robot}/map_authority",
                on_authority(robot, relay_pub=own_authority_peer_pub),
                5,
            )
            for peer in peers:
                peer_node.create_subscription(
                    String, f"/{peer}/map_authority", on_authority(peer), 5
                )

            id_map = peer_robot_id_map(robot, peers)
            own_id = id_map.get(robot) if id_map else None
            if own_id is not None:
                try:
                    from mgg_msgs.msg import Graph
                except ImportError:
                    node.get_logger().warning(
                        "mgg_msgs unavailable; skipping cross-domain /mgg/graphs relay"
                    )
                else:
                    peer_graph_pub = peer_node.create_publisher(
                        Graph, "/mgg/graphs", 10
                    )
                    local_graph_pub = node.create_publisher(Graph, "/mgg/graphs", 10)

                    def on_local_graph(msg):
                        if not msg.vertices or msg.vertices[0].robot_id != own_id:
                            return
                        msg.header.frame_id = qualified_peer_frame(
                            robot, msg.header.frame_id, True
                        )
                        peer_graph_pub.publish(msg)

                    def on_peer_graph(msg):
                        if not msg.vertices or msg.vertices[0].robot_id == own_id:
                            return
                        local_graph_pub.publish(msg)

                    node.create_subscription(Graph, "/mgg/graphs", on_local_graph, 10)
                    peer_node.create_subscription(
                        Graph, "/mgg/graphs", on_peer_graph, 10
                    )
                    node.get_logger().info(
                        f"{robot}: bridging map_authority and /mgg/graphs "
                        f"(robot_id={own_id}) across peer domain {peer_domain}"
                    )

            # Bridge 10 Hz /swarmdeck/peer_poses (Phase 3 CBF-QP kinematics)
            # across peer_domain so hardware robots on distinct ROS_DOMAIN_IDs
            # exchange live 3D positions & velocities once C-SLAM merges them.
            peer_pose_tx = peer_node.create_publisher(
                String, "/swarmdeck/peer_poses", 20
            )
            local_pose_rx = node.create_publisher(String, "/swarmdeck/peer_poses", 20)

            def on_local_peer_pose(msg):
                if should_relay_peer_pose(msg.data, robot, outbound=True):
                    peer_pose_tx.publish(msg)

            def on_peer_peer_pose(msg):
                if should_relay_peer_pose(msg.data, robot, outbound=False):
                    local_pose_rx.publish(msg)

            node.create_subscription(
                String, "/swarmdeck/peer_poses", on_local_peer_pose, 20
            )
            peer_node.create_subscription(
                String, "/swarmdeck/peer_poses", on_peer_peer_pose, 20
            )
            node.get_logger().info(
                f"{robot}: bridging /swarmdeck/peer_poses across peer domain {peer_domain}"
            )

            peer_executor = SingleThreadedExecutor(context=peer_ctx)
            peer_executor.add_node(peer_node)

            def _spin_peer():
                try:
                    peer_executor.spin()
                except (KeyboardInterrupt, ExternalShutdownException):
                    pass
                except Exception:
                    if peer_ctx.ok():
                        node.get_logger().error("peer domain spin stopped unexpectedly")

            peer_thread = threading.Thread(
                target=_spin_peer, name="robot_poses_peer_spin", daemon=True
            )
            peer_thread.start()
        else:
            for peer in [robot, *peers]:
                node.create_subscription(
                    String, f"/{peer}/map_authority", on_authority(peer), 5
                )
            try:
                from mgg_msgs.msg import MappingSnapshot
                from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            except ImportError:
                pass
            else:
                snap_qos = QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )

                def on_snapshot(peer):
                    def handle(msg):
                        if not msg.deployment_transform_available:
                            poses.update_deployment(peer, None, None, None)
                            return
                        tf = msg.deployment_from_component
                        t, q = tf.translation, tf.rotation
                        try:
                            mat = pose_matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
                        except ValueError:
                            poses.update_deployment(peer, None, None, None)
                            return
                        poses.update_deployment(
                            peer, msg.deployment_frame, msg.component_id, mat
                        )

                    return handle

                for peer in [robot, *peers]:
                    node.create_subscription(
                        MappingSnapshot,
                        f"/{peer}/mgg/mapping_snapshot",
                        on_snapshot(peer),
                        snap_qos,
                    )
    else:
        poses = GroundTruthPoses()

        def stamp_ns(message):
            return (
                message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            )

        def matrix(message):
            pose = message.pose.pose
            p, q = pose.position, pose.orientation
            return pose_matrix((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

        def on_truth(peer):
            return lambda m: poses.add_truth(peer, stamp_ns(m), matrix(m))

        def on_odometry(peer):
            return lambda m: poses.add_odometry(
                peer, stamp_ns(m), m.header.frame_id, matrix(m)
            )

        for peer in [robot, *peers]:
            node.create_subscription(
                Odometry, f"/{peer}/ground_truth", on_truth(peer), 10
            )
            node.create_subscription(Odometry, f"/{peer}/odom", on_odometry(peer), 10)

    cross_domain = peer_domain is not None

    def publish():
        frame, placed = poses.transforms(robot)
        announcements.update(peers, placed if frame else {})
        if not frame or not placed:
            return
        stamp = node.get_clock().now().to_msg()
        publisher.publish(
            TFMessage(
                transforms=[
                    transform_message(
                        frame,
                        qualified_peer_frame(peer, peer_frame, cross_domain),
                        transform,
                        stamp,
                    )
                    for peer, (peer_frame, transform) in placed.items()
                ]
            )
        )

    node.create_timer(PUBLISH_PERIOD_S, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # ros2 launch stops the group with a signal, which shuts the context
        # down under a spin that may be building its wait set.
        if rclpy.ok():
            raise
    finally:
        if peer_executor is not None:
            peer_executor.shutdown()
        if peer_ctx is not None:
            peer_ctx.try_shutdown()
        if peer_thread is not None:
            peer_thread.join(timeout=2.0)
        if peer_node is not None:
            peer_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--robot", required=True)
    parser.add_argument("--peers", required=True, help="JSON list of robot names")
    parser.add_argument("--robot-poses", choices=SOURCES, default=None)
    args, _ = parser.parse_known_args(argv)
    peers = json.loads(args.peers)
    names = [args.robot, *peers]
    if not all(
        isinstance(n, str) and re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", n) for n in names
    ):
        raise ValueError("robot names must be ROS namespace components")
    run(
        args.robot,
        [p for p in peers if p != args.robot],
        selected_source(args.robot_poses),
    )


if __name__ == "__main__":
    main()
