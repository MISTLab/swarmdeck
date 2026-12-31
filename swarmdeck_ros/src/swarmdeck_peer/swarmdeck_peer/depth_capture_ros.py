"""Thin ROS adapter for the independently testable depth capture module."""

import json
from bisect import bisect_left
from dataclasses import replace
from threading import Lock
import time
from urllib.request import urlopen

import numpy as np
from rclpy.time import Time

from adapters.perception.depth_projection import _depth_metres
from autonomy.cslam import pose_matrix
from autonomy.map_epochs import read_map_epoch, robot_run_id
from swarmdeck_peer.depth_capture import (
    consumers_support_depth,
    fleet_supports_depth,
    DepthConfig,
    DepthWorker,
    depth_enabled,
    project_depth,
    prepare_observation,
    DepthRejected,
)


class BridgeDepthCapture:
    def __init__(self, bridge, parameters):
        self.bridge = bridge
        p = parameters
        platform = json.loads(p["peer_platforms"] or "{}").get(
            bridge.robot, p["depth_platform"]
        )
        self.enabled = depth_enabled(p["depth_enabled"], platform)
        if self.enabled and (
            not p["depth_topic"] or not (p["depth_info_topic"] or p["color_info_topic"])
        ):
            raise ValueError("enabled depth requires depth and camera-info topics")
        self.capable = False
        self.server_url = str(p["server_url"]).rstrip("/")
        self.server_contract = 0 if self.server_url else 1
        self.server_capabilities = {}
        self.checked_server_at = -float("inf")
        self.anchor = None
        self.last_key = None
        self.pending = None
        self.state_lock = Lock()
        self.odom_stamps = []
        self.counters = dict(
            dropped_anchor=0,
            dropped_sync=0,
            empty=0,
            published=0,
            replaced_pending=0,
            coalesced=0,
            stationary_flushes=0,
        )
        self.config = (
            DepthConfig(
                stride=int(p["depth_stride"]),
                min_m=float(p["depth_min_m"]),
                range_m=float(p["depth_range_m"]),
                resolution_m=bridge.core.mapper.resolution_m,
                max_pose_age_s=float(p["depth_max_pose_age_s"]),
                hz=float(p["depth_hz"]),
            )
            if self.enabled
            else None
        )
        self.worker = (
            DepthWorker(self._process, self.config.hz) if self.enabled else None
        )
        if self.enabled:
            from tf2_msgs.msg import TFMessage

            # Observe actual dynamic odometry sample times, not tf2's requested
            # interpolation stamp. A missing direct odom->base edge fails closed.
            self.tf_subscription = bridge.sensor_node.create_subscription(
                TFMessage, "/tf", self._tf_samples, 100
            )

    def _tf_samples(self, message):
        b = self.bridge
        for transform in message.transforms:
            if transform.header.frame_id.strip("/") == b.odom_frame.strip(
                "/"
            ) and transform.child_frame_id.strip("/") == b.base.strip("/"):
                self.record_odometry_stamp(self._stamp(transform))

    @staticmethod
    def _stamp(message):
        return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec

    def record_odometry_stamp(self, stamp):
        with self.state_lock:
            index = bisect_left(self.odom_stamps, stamp)
            if index == len(self.odom_stamps) or self.odom_stamps[index] != stamp:
                self.odom_stamps.insert(index, stamp)
            self.odom_stamps = self.odom_stamps[-2048:]

    def _check_odometry(self, stamp):
        with self.state_lock:
            stamps = self.odom_stamps
            index = bisect_left(stamps, stamp)
            if index < len(stamps) and stamps[index] == stamp:
                return
            limit = int(self.config.max_pose_age_s * 1e9)
            if (
                index == 0
                or index == len(stamps)
                or stamps[index] - stamps[index - 1] > limit
            ):
                raise DepthRejected("pose", "depth odometry gap exceeds pose age")

    def set_anchor(self, key, local_pose, stamp_ns, *, observed_at_ns=None):
        # Called only by the keyframe executor. Select once from the existing
        # bounded cache; a later image never retargets an older keyframe.
        self.anchor = (
            key,
            np.asarray(local_pose),
            stamp_ns if observed_at_ns is None else observed_at_ns,
        )
        if self.worker is None:
            return
        b = self.bridge
        with b._shared_lock:
            images = tuple(b.depth_images.values())
            info = b.depth_info if b.separate_depth_info else b.color_info
        if not images or info is None:
            self.counters["dropped_sync"] += 1
            return
        message = min(
            images,
            key=lambda image: (abs(self._stamp(image) - stamp_ns), self._stamp(image)),
        )
        if abs(self._stamp(message) - stamp_ns) > 100_000_000:
            self.counters["dropped_sync"] += 1
            return
        self.submit(message, info)

    def submit(self, message, info):
        if (
            self.worker is not None
            and self.anchor is not None
            and info is not None
            and self.anchor[0] != self.last_key
        ):
            self.worker.submit((message, info, self.anchor))

    def _commit_pending(self):
        # Only the owning executor calls this, immediately followed by _apply
        # (either the next lidar capture's, or the stationary snapshot flush).
        with self.state_lock:
            pending, self.pending = self.pending, None
        if pending is None:
            return False
        key, commit = pending
        record = read_map_epoch(self.bridge.root)
        if (
            self.anchor is None
            or key != self.anchor[0]
            or key != max(self.bridge.core.local_poses)
            or not record
            or record["run_id"] != self.bridge.core.run_id
        ):
            self.counters["dropped_anchor"] += 1
            return False
        commit()
        self.last_key = key
        self.counters["published"] += 1
        return True

    def capture_keyframe(self, *args, **kwargs):
        """Coalesce prepared depth and the next lidar into one executor revision.

        Never wait for the worker. Commit while its anchor is still current,
        before the new keyframe moves it on. Even a rejected/failed lidar call
        must finish placing committed depth before an executor timer can run.
        """
        committed = self._commit_pending()
        revision = self.bridge.core.revision
        try:
            return self.bridge.core.capture(*args, **kwargs)
        finally:
            if committed:
                if self.bridge.core.revision == revision:
                    self.bridge.core._apply()
                else:
                    self.counters["coalesced"] += 1

    def _publish_revision(self):
        """Snapshot tick flush: a stationary robot must not wait for motion."""
        if self._commit_pending():
            self.bridge.core._apply()
            self.counters["stationary_flushes"] += 1

    def _process(self, item):
        from swarmdeck_peer.cslam_bridge import transform_pose

        # Negotiation runs only on this worker, never the sensor executor.
        # The native worker must first publish a lidar-only product of this run.
        from swarmdeck_peer.cslam_bridge import planning_product_root

        try:
            status_path = planning_product_root(self.bridge.root) / "mola/worker.json"
            with status_path.open("rb") as stream:
                status = json.loads(stream.read(4096))
            if self.server_url and time.monotonic() - self.checked_server_at >= 5.0:
                self.server_contract = 0
                self.server_capabilities = {}
                self.checked_server_at = time.monotonic()
                with urlopen(
                    self.server_url
                    + "/api/autonomy/capabilities?mission_id="
                    + self.bridge.core.mission_id,
                    timeout=0.5,
                ) as response:
                    self.server_capabilities = json.loads(response.read(65536))
            if self.server_url:
                core = self.bridge.core
                expected_runs = {
                    name: robot_run_id(
                        core.mission_id, name, core.robot_map_epochs[index]
                    )
                    for index, name in core.robot_names.items()
                }
                self.server_contract = int(
                    fleet_supports_depth(self.server_capabilities, expected_runs)
                )
            self.capable = consumers_support_depth(
                status, self.bridge.core.run_id, self.server_contract
            )
        except (OSError, ValueError):
            self.capable = False
        if not self.capable:
            raise DepthRejected(
                "capability",
                "depth blocked: native/server observation contract not confirmed for this run",
            )
        message, info, (key, local_pose, anchor_stamp) = item
        if key == self.last_key:
            return
        if self.anchor is None or self.anchor[0] != key:
            self.counters["dropped_anchor"] += 1
            return
        b = self.bridge
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        frame = message.header.frame_id
        if (
            not frame
            or frame != info.header.frame_id
            or any(float(d) != 0 for d in info.d)
        ):
            raise ValueError("depth requires matching rectified CameraInfo frame")
        if (message.width, message.height) != (info.width, info.height):
            raise ValueError("depth/CameraInfo dimensions differ")
        self._check_odometry(stamp)
        depth = _depth_metres(message)
        if depth is None:
            raise ValueError("unsupported depth encoding")

        def lookup(requested_stamp):
            transform = b.tf.lookup_transform(
                b.odom_frame, frame, Time(nanoseconds=requested_stamp)
            )
            pose_stamp = (
                transform.header.stamp.sec * 1_000_000_000
                + transform.header.stamp.nanosec
            )
            mount = np.asarray(pose_matrix(transform_pose(transform.transform)))
            if b.color_frame_convention == "body":
                mount = mount @ np.array(
                    [[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]]
                )
            return np.linalg.inv(local_pose) @ mount, pose_stamp

        observation = project_depth(
            depth, np.asarray(info.k).reshape(3, 3), stamp, lookup, self.config
        )
        if b.peer_mask is not None:
            if not b.peer_mask.can_place_peers(stamp):
                raise DepthRejected("peer_mask", "depth peers cannot be placed")
            # PeerBodyMask's API takes this robot's BASE at image time (not
            # odom). Pass through odom to that base, then back to the anchor.
            base = b.tf.lookup_transform(b.odom_frame, b.base, Time(nanoseconds=stamp))
            T_odom_base = np.asarray(pose_matrix(transform_pose(base.transform)))
            T_base_key = np.linalg.inv(T_odom_base) @ local_pose
            points_base = observation.points @ T_base_key[:3, :3].T + T_base_key[:3, 3]
            points_base = b.peer_mask.apply(points_base, stamp)
            T_key_base = np.linalg.inv(T_base_key)
            observation = replace(
                observation,
                points=points_base @ T_key_base[:3, :3].T + T_key_base[:3, 3],
            )
        commit = prepare_observation(
            b.core.mapper,
            key,
            local_pose,
            observation,
            frame,
            capture_stamp_ns=anchor_stamp,
        )
        if commit is None:
            self.counters["empty"] += 1
            return
        with self.state_lock:
            if self.anchor is None or self.anchor[0] != key:
                self.counters["dropped_anchor"] += 1
                return
            if self.pending is not None:
                self.counters["replaced_pending"] += 1
            self.pending = (key, commit)

    def close(self):
        if self.worker:
            self.worker.close()

    def status(self):
        return {
            "enabled": self.enabled and self.capable,
            "requested": self.enabled,
            "source": "depth",
            **(self.worker.status() if self.worker else {}),
            **self.counters,
        }
