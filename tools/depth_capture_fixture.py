#!/usr/bin/env python3
"""Extract one recorded ARGoS frame offline; no ROS nodes, playback or networking.

The supplied recording has odometry but no /tf or /tf_static. Reconstruct TF from
recorded odometry and the *declared* RobotSpec static mounts, exactly as bringup
publishes them. This is not a measured hardware extrinsic. OAK data should use
an NPZ with its actual capture-stamped optical transform instead.
"""

import argparse
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [
    str(ROOT),
    str(ROOT / "adapters/protocol"),
    str(ROOT / "swarmdeck_ros/src/swarmdeck_sim/scenario"),
]


def main():
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs_py import point_cloud2
    from spawn_fleet import robot_spec
    from autonomy.cslam import pose_matrix
    from autonomy.capture_providers import endpoint_preserving_sample
    from adapters.perception.depth_projection import _depth_metres

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--robot", default="robot_0")
    parser.add_argument(
        "--platform", default="bunker", choices=("bunker", "scout_mini", "spot")
    )
    parser.add_argument("--frame", type=int, default=0)
    args = parser.parse_args()
    spec = robot_spec(args.platform)

    def messages(topics):
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="mcap"),
            rosbag2_py.ConverterOptions("", ""),
        )
        types = {
            t.name: get_message(t.type)
            for t in reader.get_all_topics_and_types()
            if t.name in topics
        }
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
        while reader.has_next():
            topic, raw, _ = reader.read_next()
            yield topic, deserialize_message(raw, types[topic])

    def ns(message):
        return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec

    prefix = "/" + args.robot
    depth_topic, info_topic = (
        prefix + "/camera/depth_image",
        prefix + "/camera/camera_info",
    )
    image, info, count = None, None, 0
    for topic, message in messages({depth_topic, info_topic}):
        if topic == info_topic:
            info = message
        else:
            if count == args.frame:
                image = message
            count += 1
        if image is not None and info is not None:
            break
    if image is None or info is None:
        raise ValueError("recording lacks requested frame/calibration")
    stamp = ns(image)
    if image.header.frame_id != info.header.frame_id or any(info.d):
        raise ValueError("expected matching rectified depth CameraInfo")
    tf = Buffer(cache_time=Duration(seconds=2))
    cloud = None
    odom_stamps = []
    for topic, message in messages({prefix + "/scan/points", prefix + "/odom"}):
        if abs(ns(message) - stamp) > 300_000_000:
            continue
        if topic.endswith("/odom"):
            transform = TransformStamped()
            transform.header = message.header
            transform.child_frame_id = message.child_frame_id
            transform.transform.translation.x = message.pose.pose.position.x
            transform.transform.translation.y = message.pose.pose.position.y
            transform.transform.translation.z = message.pose.pose.position.z
            transform.transform.rotation = message.pose.pose.orientation
            tf.set_transform(transform, "recorded_odometry")
            odom_stamps.append(ns(message))
        elif cloud is None or abs(ns(message) - stamp) < abs(ns(cloud) - stamp):
            cloud = message
    if cloud is None or abs(ns(cloud) - stamp) > 100_000_000:
        raise ValueError("no capture-time lidar within 0.1 s")
    for wanted in (stamp, ns(cloud)):
        before = [s for s in odom_stamps if s <= wanted]
        after = [s for s in odom_stamps if s >= wanted]
        if (
            not before
            or not after
            or wanted - max(before) > 100_000_000
            or min(after) - wanted > 100_000_000
        ):
            raise ValueError(
                "capture-time odometry missing/stale; no receive-time fallback"
            )
    base = args.robot + "/base_link"
    for frame, x, z in (
        (image.header.frame_id, spec.camera_x, spec.camera_z),
        (cloud.header.frame_id, spec.lidar_x, spec.lidar_z),
    ):
        transform = TransformStamped()
        transform.header.frame_id = base
        transform.child_frame_id = frame
        transform.transform.translation.x = x
        transform.transform.translation.z = z
        transform.transform.rotation.w = 1.0
        tf.set_transform_static(transform, "RobotSpec_declared_mount")
    # Anchor is the base at image time. Camera body frame uses x-forward;
    # projection requires optical z-forward.
    optical = np.array(
        [
            [0, 0, 1, spec.camera_x],
            [-1, 0, 0, 0],
            [0, -1, 0, spec.camera_z],
            [0, 0, 0, 1.0],
        ]
    )
    transform = tf.lookup_transform_full(
        base,
        Time(nanoseconds=stamp),
        cloud.header.frame_id,
        Time(nanoseconds=ns(cloud)),
        args.robot + "/odom",
    )
    from types import SimpleNamespace

    t = np.asarray(
        pose_matrix(
            SimpleNamespace(
                position=transform.transform.translation,
                orientation=transform.transform.rotation,
            )
        )
    )
    points = point_cloud2.read_points_numpy(
        cloud, field_names=("x", "y", "z"), skip_nans=True
    )
    points = endpoint_preserving_sample(points, 4096)
    points = points @ t[:3, :3].T + t[:3, 3]
    depth = _depth_metres(image)
    if depth is None:
        raise ValueError("unsupported recorded depth")
    odom_transform = tf.lookup_transform(
        args.robot + "/odom", base, Time(nanoseconds=stamp)
    )
    odom_pose = np.asarray(
        pose_matrix(
            SimpleNamespace(
                position=odom_transform.transform.translation,
                orientation=odom_transform.transform.rotation,
            )
        )
    )
    np.savez_compressed(
        args.output,
        depth_m=depth,
        K=np.asarray(info.k).reshape(3, 3),
        T_keyframe_optical=optical,
        T_odom_keyframe=odom_pose,
        stamp_ns=np.int64(stamp),
        pose_stamp_ns=np.int64(stamp),
        lidar_points=points,
        lidar_origin=t[:3, 3],
        floor_z=np.float64(-spec.base_height),
        label=f"RECORDED {args.bag.name}/{args.robot} frame {args.frame}; TF reconstructed from recorded odometry + declared {args.platform} RobotSpec mounts; no TF topics in bag",
    )
    print(
        args.output,
        "stamp_ns",
        stamp,
        "lidar_delta_ns",
        ns(cloud) - stamp,
        "depth_shape",
        depth.shape,
    )


if __name__ == "__main__":
    main()
