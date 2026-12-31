"""Directional mesh topics for C-SLAM peer endpoints (exploration v2, spec §9.2).

The Python mirror of ``cslam/mesh_topics.h``; both are checked against the
same case table, ``deploy/cslam/tests/mesh_topic_cases.json``.

With the mesh disabled every function returns its legacy input unchanged, so
the peer keeps its upstream topics and QoS byte for byte. With it enabled a
peer publishes on its own transmit topic and hears each source robot on a
directional receive topic; the simulation's mesh relay is the only bridge
between the two, so robot-to-robot traffic cannot bypass the mesh gate:

    /swarmdeck/mesh/tx/robot_<local>/<channel>
    /swarmdeck/mesh/rx/robot_<local>/robot_<source>/<channel>

``<channel>`` is the logical topic resolved in the peer's ``/r<local>``
namespace, without its leading slash and with ``/`` replaced by ``_``:
``/cslam/inter_robot_loop_closure`` is ``cslam_inter_robot_loop_closure`` and
``cslam/get_pose_graph`` on robot 1 is ``r1_cslam_get_pose_graph``. C-SLAM
robot index N is the mesh robot ``robot_N``. Mesh endpoints are volatile: a
late subscriber must not be handed history that the mesh never delivered.
"""

MESH_TOPICS_PARAMETER = "swarmdeck.mesh_topics"
MESH_TOPIC_ROOT = "/swarmdeck/mesh"


def mesh_robot_name(robot):
    if isinstance(robot, bool) or not isinstance(robot, int) or robot < 0:
        raise ValueError(
            f"C-SLAM robot index must be a non-negative int, not {robot!r}"
        )
    return f"robot_{robot}"


def mesh_channel(local_robot, logical_topic):
    """The mesh channel of ``logical_topic`` as resolved on ``local_robot``."""
    mesh_robot_name(local_robot)
    if not isinstance(logical_topic, str) or not logical_topic.strip("/"):
        raise ValueError(f"invalid logical topic {logical_topic!r}")
    if logical_topic.startswith("/"):
        resolved = logical_topic[1:]
    else:
        resolved = f"r{local_robot}/{logical_topic}"
    return resolved.replace("/", "_")


def mesh_publish_topic(local_robot, logical_topic, enabled):
    if not enabled:
        return logical_topic
    channel = mesh_channel(local_robot, logical_topic)
    return f"{MESH_TOPIC_ROOT}/tx/{mesh_robot_name(local_robot)}/{channel}"


def mesh_receive_topic(local_robot, source_robot, logical_topic, enabled):
    if not enabled:
        return logical_topic
    channel = mesh_channel(local_robot, logical_topic)
    return (
        f"{MESH_TOPIC_ROOT}/rx/{mesh_robot_name(local_robot)}/"
        f"{mesh_robot_name(source_robot)}/{channel}"
    )


def mesh_sources(local_robot, robot_count, enabled):
    """The sources a peer subscription is opened for: the single legacy
    subscription when disabled, one receive topic per robot when enabled
    (a robot's own messages come back through the relay)."""
    mesh_robot_name(local_robot)
    if not enabled:
        return [local_robot]
    if local_robot >= robot_count:
        raise ValueError(f"robot {local_robot} is outside a fleet of {robot_count}")
    return list(range(robot_count))


def mesh_qos(qos, enabled):
    """``qos`` unchanged when disabled; the same profile made volatile when
    enabled. An integer depth is already volatile and stays an integer."""
    if not enabled or isinstance(qos, int):
        return qos
    from rclpy.qos import DurabilityPolicy, QoSProfile

    return QoSProfile(
        history=qos.history,
        depth=qos.depth,
        reliability=qos.reliability,
        durability=DurabilityPolicy.VOLATILE,
        lifespan=qos.lifespan,
        deadline=qos.deadline,
        liveliness=qos.liveliness,
        liveliness_lease_duration=qos.liveliness_lease_duration,
        avoid_ros_namespace_conventions=qos.avoid_ros_namespace_conventions,
    )


def mesh_topics_enabled(node):
    """The node's ``swarmdeck.mesh_topics`` parameter, false unless set."""
    if not node.has_parameter(MESH_TOPICS_PARAMETER):
        node.declare_parameter(MESH_TOPICS_PARAMETER, False)
    return bool(node.get_parameter(MESH_TOPICS_PARAMETER).value)
