"""Thin ROS adapter for the independently testable depth capture module."""

import json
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
    store_observation,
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
        self.config = DepthConfig(
            stride=int(p["depth_stride"]),
            min_m=float(p["depth_min_m"]),
            range_m=float(p["depth_range_m"]),
            resolution_m=bridge.core.mapper.resolution_m,
            max_pose_age_s=float(p["depth_max_pose_age_s"]),
            hz=float(p["depth_hz"]),
        )
        self.ready = bridge.create_guard_condition(self._publish_revision)
        self.worker = (
            DepthWorker(self._process, self.config.hz) if self.enabled else None
        )

    def submit(self, message, info):
        if (
            self.worker is not None
            and self.anchor is not None
            and info is not None
            and self.anchor[0] != self.last_key
        ):
            self.worker.submit((message, info, self.anchor))

    def _publish_revision(self):
        record = read_map_epoch(self.bridge.root)
        if record and record["run_id"] == self.bridge.core.run_id:
            self.bridge.core._apply()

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
            raise ValueError(
                "depth blocked: native/server observation contract not confirmed for this run"
            )
        message, info, (key, local_pose) = item
        if key == self.last_key:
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
        record = read_map_epoch(b.root)
        if not record or record["run_id"] != b.core.run_id:
            return
        if store_observation(b.core.mapper, key, local_pose, observation, frame):
            self.last_key = key
            self.ready.trigger()

    def close(self):
        if self.worker:
            self.worker.close()

    def status(self):
        return {
            "enabled": self.enabled and self.capable,
            "requested": self.enabled,
            "source": "depth",
            **(dict(self.worker.counters) if self.worker else {}),
        }
