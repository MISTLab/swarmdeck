#!/usr/bin/env python3
"""Hardware adapter: a real ROS 2 robot -> SwarmDeck adapter protocol.

    python3 adapter_ros2.py --robot-id spot_0 --config robot.yaml

One process per robot, running ON the robot (or on a machine that shares its ROS
graph). This and `adapter_sim` are the only components that know about both ROS
and the SwarmDeck protocol; the backend stays ROS-free.

WHY THIS IS NOT `adapter_sim` WITH DIFFERENT TOPIC NAMES
--------------------------------------------------------
`adapter_sim` bridges four simulated robots from one process and may assume the
simulator's conventions: every topic under `/<ns>/`, a `<ns>/tf` that carries the
whole chain, `navigation_frame` named by us, and a lidar whose extrinsics we chose. None
of that survives contact with a real robot, where the driver names topics, the
URDF names frames, and TF is global rather than namespaced.

So everything here is CONFIGURED, not assumed:

  * topic names come from a YAML file, one per robot type
  * frames come from that file too, and the pose is resolved through tf2 rather
    than by composing transforms we happened to recognise
  * capabilities are declared from what is actually configured, so a robot with
    no camera advertises none rather than advertising one and timing out

The protocol rule "never send a capability you cannot honour" is enforced here by
construction: a capability is only advertised if its topic or action is present
in the configuration AND resolves at runtime.

HARDWARE VALIDATION
-------------------
The generic adapter is unit-tested, and the Asimov profile has been smoke-tested
against a live Unitree G1: its native odometry, camera, point cloud, TF, and
command-velocity bridge are all discovered at runtime. Other hardware profiles
still require the same topic, QoS, and frame validation described in
docs/operations/hardware-bringup.md.
"""

from __future__ import annotations

import argparse
import asyncio
import math
import signal
import sys
import threading
from contextlib import nullcontext
import time
import urllib.request
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
import websockets
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import (
    BatteryState,
    CameraInfo,
    CompressedImage,
    Image,
    PointCloud2,
)
from tf2_ros import Buffer, TransformListener

# Hardware containers run this file directly, so make the repository's shared
# perception helpers importable without requiring a Python package install.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "protocol"))

from adapters.perception.depth_projection import (
    point_for_bbox,
    point_for_depth_image,
    transform_point,
    transform_points,
)
from adapters.runtime import (
    AdapterDetectionMixin,
    AdapterGoalOwnershipMixin,
    AdapterHelloMixin,
    AdapterLinkMixin,
    AdapterPixelProjectionMixin,
    AdapterSensorMixin,
    AdapterTelemetryMixin,
    deep_merge,
    goal_lock_if_free,
    load_yaml_profile,
    stamp_seconds,
    yaw_of,
)
from adapters.cbf_avoidance import (
    GroundCbfConfig,
    GroundCbfFilter,
    StaticGridBarrier,
    apply_ground_cbf,
    body_twist_to_world_velocity,
)
from adapters.local_motion_fence import (
    POSE_STALE_S,
    bridge_local_fence,
    local_fence_command,
    local_fence_tick,
    newer_sample,
    odometry_speed,
    ros_clock_seconds,
)
from adapters.route_progress import bridge_route_watchdog
from adapters.session import run_adapter_session
from adapters.navigation_result import navigation_failure_reason
from adapters.tilt_guard import AttitudeSample, roll_pitch_of
from ros2_defaults import DEFAULTS

# The detector needs OpenCV and the inference sidecar's client; a robot image
# built without them still runs, just without perception.
try:
    from adapters.perception.object_detector import ObjectDetector, track_ids
except ImportError as exc:  # pragma: no cover - depends on the robot's install
    ObjectDetector = None
    track_ids = None
    OBJECT_DETECTOR_IMPORT_ERROR = exc
else:
    OBJECT_DETECTOR_IMPORT_ERROR = None

# Nav2 follows validated MGG trajectories through `FollowPath`.
try:
    from nav2_msgs.action import FollowPath
except ImportError:  # pragma: no cover - depends on the robot's install
    FollowPath = None

try:
    from std_srvs.srv import Trigger
except ImportError:  # pragma: no cover - depends on the robot's install
    Trigger = None

try:
    from std_msgs.msg import String
except ImportError:  # pragma: no cover - depends on the robot's install
    String = None

try:
    from spot_msgs.action import Trajectory
except ImportError:  # pragma: no cover - depends on the robot's install
    Trajectory = None

try:
    from spot_msgs.srv import SetStandHeight, SetVelocity
except ImportError:  # pragma: no cover - depends on the robot's install
    SetStandHeight = None
    SetVelocity = None

# Spot and Unitree G1 humanoid body services.
BODY_ACTIONS = (
    "claim",
    "release",
    "sit",
    "stand",
    "damping",
    "lie_to_stand",
    "lock_stand",
    "walk_mode",
    "run_mode",
    "wave",
    "set_height",
)
# Trigger names that are not GUI body actions: motors, software e-stop allow,
# tablet keepalive clear, and the SDK stop used because Clearpath's ROS 2
# Trajectory server does not honour cancel/preempt.
BODY_SERVICE_NAMES = (
    *BODY_ACTIONS,
    "power_on",
    "stop",
    "estop_release",
    "clear_keepalive",
)
# Missing these is normal on non-Spot robots; do not warn.
OPTIONAL_BODY_SERVICES = frozenset({"power_on", "estop_release", "clear_keepalive"})
# Whole-route FollowPath handles a local path preempted, whose result has not
# come back. Nav2 ends a preempted goal at once, so a handful covers it.
MAX_PREEMPTED_ROUTE_HANDLES = 8


class HardwareBridge(
    AdapterHelloMixin,
    AdapterDetectionMixin,
    AdapterGoalOwnershipMixin,
    AdapterLinkMixin,
    AdapterPixelProjectionMixin,
    AdapterSensorMixin,
    AdapterTelemetryMixin,
):
    """One real robot's ROS interface, expressed as the SwarmDeck protocol."""

    adapter_name = "adapter_ros2/0.1.0"
    coordinate_frame = "local"
    # The configured speed of the hardware v2 ground controller: every v2
    # hardware platform (botman, aslan) runs
    # swarmdeck_nav/config/botman_nav2_params_v2.yaml, vx_max 0.4 m/s. An
    # unqualified fence halves it. A robot config's `local_motion_fence`
    # overrides it.
    LOCAL_FENCE_LIMITS = {"max_speed_mps": 0.4}

    _TRACK_IDS = staticmethod(track_ids) if track_ids is not None else None

    # Deliberately stale: before anyone has connected, the safe answer to
    # "is the operator there?" is no. Only teleop depends on the answer;
    # autonomy carries on without the link.
    _last_link_at: float = 0.0
    _target_body_height: float = 0.0

    def __init__(self, node: Node, robot_id: str, cfg: dict, http_url: str) -> None:
        self.node = node
        self.id = robot_id
        self.cfg = cfg
        self.http_url = http_url
        self.t0 = time.monotonic()
        self.navigation_frame = cfg["navigation_frame"]
        self.base_frame = cfg["base_frame"]
        topics = cfg["topics"]

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)

        self.planned_path: list[dict[str, float]] = []
        self._global_planned_path: list[dict[str, float]] = []
        self._local_planned_path: list[dict[str, float]] = []
        self._plan_frame_warned = False
        self.battery: float | None = None
        self.nav_status = "idle"
        self._nav_failure_reason: str | None = None
        self.mode = "idle"
        self.goal: dict[str, float] | None = None
        self._goal_handle = None
        self._goal_generation = 0
        # Never hold _goal_lock while waiting on anything the ROS spin thread
        # must process (service replies, action futures): that thread's
        # callbacks take this lock too. See adapters/protocol/README.md.
        self._goal_lock = threading.RLock()
        self._nav_execution_enabled = False
        self._nav_enable_on_accept = False
        # The FollowPath handle the route progress watchdog cancelled. Its late
        # CANCELED result must not overwrite the failure recorded for it.
        self._route_stalled_handle = None
        # When Spot's lateral velocity is zero, an arbitrary (x, y) body goal
        # is not executable as one holonomic trajectory. Keep the map target
        # across a short rotate/drive/rotate sequence instead.
        self._trajectory_target: dict[str, float] | None = None
        self._trajectory_step = ""
        self._trajectory_step_count = 0
        self._trajectory_step_error: float | None = None
        self._last_drive_at = 0.0
        self._camera_encoding_warned = False
        # Newest frame awaiting detection, as (jpeg, header). The ROS callback
        # only ever assigns it; run_detection() consumes it from a worker thread.
        self._detect_pending: tuple[bytes, Any] | None = None
        self._camera_depth_image: Image | None = None
        self._camera_info: CameraInfo | None = None
        self._camera_color_info: CameraInfo | None = None
        self._camera_depth_cloud: PointCloud2 | None = None
        perception = cfg.get("perception", {})
        self._detector = None
        self._detection_enabled = bool(perception.get("enabled", True))
        if self._detection_enabled and (
            topics.get("camera") or topics.get("camera_compressed")
        ):
            if ObjectDetector is None:
                self._detection_enabled = False
                node.get_logger().warn(
                    f"[{self.id}] camera detection disabled: "
                    f"{OBJECT_DETECTOR_IMPORT_ERROR}"
                )
            else:
                self._detector = ObjectDetector(
                    perception.get("sensitivity", 0.55),
                    perception.get("detector_url") or None,
                    classes=perception.get("classes"),
                )
        self._detection_period_s = max(0.05, float(perception.get("period_s", 0.2)))
        self._last_detection_at = 0.0
        self._detections: list[dict] | None = None
        self._last_depth_warning_at = 0.0
        self._pose_warned = False

        if topics.get("odom"):
            node.create_subscription(
                Odometry, topics["odom"], self._on_odom, qos_profile_sensor_data
            )
        if topics.get("plan"):
            node.create_subscription(NavPath, topics["plan"], self._on_plan, 10)
        if topics.get("local_plan"):
            node.create_subscription(
                NavPath, topics["local_plan"], self._on_local_plan, 10
            )
        if topics.get("battery"):
            battery_topic = topics["battery"]
            msg_cls = BatteryState
            if "bunker_status" in battery_topic:
                try:
                    from bunker_msgs.msg import BunkerStatus

                    msg_cls = BunkerStatus
                except ImportError:
                    try:
                        from rosidl_runtime_py.utilities import get_message

                        msg_cls = (
                            get_message("bunker_msgs/msg/BunkerStatus") or BatteryState
                        )
                    except Exception:
                        pass
            elif "battery_states" in battery_topic:
                # Spot exposes its two packs as spot_msgs/BatteryStateArray,
                # not sensor_msgs/BatteryState. The callback reduces the pack
                # levels to the conservative whole-robot value.
                try:
                    from spot_msgs.msg import BatteryStateArray

                    msg_cls = BatteryStateArray
                except ImportError:
                    try:
                        from rosidl_runtime_py.utilities import get_message

                        msg_cls = (
                            get_message("spot_msgs/msg/BatteryStateArray")
                            or BatteryState
                        )
                    except Exception:
                        pass
            node.create_subscription(
                msg_cls, battery_topic, self._on_battery, qos_profile_sensor_data
            )
        # Prefer compressed: a raw camera stream at full rate is the single most
        # expensive thing an adapter can subscribe to over a robot's network.
        # Frames stay on-robot for detection; the operator picture is WebRTC.
        if topics.get("camera_compressed"):
            node.create_subscription(
                CompressedImage,
                topics["camera_compressed"],
                self._on_camera_compressed,
                qos_profile_sensor_data,
            )
        elif topics.get("camera"):
            node.create_subscription(
                Image, topics["camera"], self._on_camera_raw, qos_profile_sensor_data
            )
        if topics.get("camera_depth_points"):
            node.create_subscription(
                PointCloud2,
                topics["camera_depth_points"],
                self._on_camera_depth_cloud,
                qos_profile_sensor_data,
            )
        if topics.get("camera_depth"):
            node.create_subscription(
                Image,
                topics["camera_depth"],
                self._on_camera_depth,
                qos_profile_sensor_data,
            )
        if topics.get("camera_info"):
            node.create_subscription(
                CameraInfo,
                topics["camera_info"],
                self._on_camera_info,
                qos_profile_sensor_data,
            )
        if topics.get("camera_color_info"):
            node.create_subscription(
                CameraInfo,
                topics["camera_color_info"],
                self._on_camera_color_info,
                qos_profile_sensor_data,
            )
        if topics.get("nav_cmd_vel"):
            node.create_subscription(
                Twist, topics["nav_cmd_vel"], self._on_nav_cmd_vel, 10
            )
        # Phase 3: reciprocal shifted-point CBF-QP multi-robot collision avoidance
        # matching simulation (uses C-SLAM component-frame peer kinematics when
        # maps merge, plus MGG's local traversability grid for static walls).
        self.cbf_radius_m = max(0.35, float(cfg.get("footprint_radius") or 0.48))
        self._world_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_cbf_result = None
        fence_cfg = cfg.get("local_motion_fence") or {}
        self._ground_cbf: GroundCbfFilter | None = GroundCbfFilter(
            GroundCbfConfig(
                ego_radius_m=self.cbf_radius_m,
                max_linear_mps=float(fence_cfg.get("max_speed_mps", 1.5)),
                max_angular_radps=0.9,
            )
        )
        self._cbf_static_grid: StaticGridBarrier | None = StaticGridBarrier()
        node.create_subscription(
            OccupancyGrid,
            f"/{self.id}/mgg/local_planner/traversability",
            self._on_traversability_grid,
            QoSProfile(
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

        self.pub_cmd = (
            node.create_publisher(Twist, topics["cmd_vel"], 10)
            if topics.get("cmd_vel")
            else None
        )
        path_action_name = cfg.get("actions", {}).get("follow_path")
        self.path_client = None
        if path_action_name and FollowPath is not None:
            self.path_client = ActionClient(node, FollowPath, path_action_name)

        traj_name = cfg.get("actions", {}).get("trajectory")
        self.traj_client = None
        if traj_name and Trajectory is not None:
            self.traj_client = ActionClient(node, Trajectory, traj_name)

        self._body_clients: dict[str, Any] = {}
        if Trigger is not None:
            for name, topic in (cfg.get("services") or {}).items():
                if name in BODY_SERVICE_NAMES and topic:
                    self._body_clients[name] = node.create_client(Trigger, topic)

        body_cmd_topic = (cfg.get("topics") or {}).get("body_cmd")
        self.pub_body_cmd = None
        if body_cmd_topic and String is not None:
            self.pub_body_cmd = node.create_publisher(String, body_cmd_topic, 10)

        body_pose_topic = (cfg.get("topics") or {}).get("body_pose")
        self.pub_body_pose = None
        if body_pose_topic and Pose is not None:
            self.pub_body_pose = node.create_publisher(Pose, body_pose_topic, 10)
        self._target_body_height: float = 0.0

        max_velocity_name = (cfg.get("services") or {}).get("max_velocity")
        self._velocity_client = None
        if max_velocity_name and SetVelocity is not None:
            self._velocity_client = node.create_client(SetVelocity, max_velocity_name)

        stand_height_name = (cfg.get("services") or {}).get("set_stand_height")
        self._stand_height_client = None
        if stand_height_name and SetStandHeight is not None:
            self._stand_height_client = node.create_client(
                SetStandHeight, stand_height_name
            )

        # The deadman runs off the ROBOT's clock, not the operator link.
        #
        # It used to be called from the websocket tx loop, which is the one place
        # it cannot be trusted: a wedged TCP connection — the normal shape of a
        # Wi-Fi link at the edge of coverage, where it stops delivering without
        # ever resetting — blocks `await ws.send()` on the write buffer, and the
        # watchdog stopped with it. websockets only gives up after
        # ping_interval + ping_timeout, so the robot would keep executing its
        # last commanded velocity for up to ~40 s with nobody watching.
        #
        # `link_watchdog` stops teleop when the operator link goes stale (never
        # an autonomous goal, which carries on out of contact). It shares this
        # timer because it depends on the same property: it runs off the
        # robot's clock, not off the link it is watching.
        self._last_link_at = time.monotonic()
        # Newest operator drive intent, applied by the timer rather than inline.
        # See `note_drive_command`.
        self._pending_drive: tuple[float, float] | None = None
        # 20 Hz: fast enough that latching adds at most 50 ms to teleop response
        # (the GUI only repeats every 120 ms), and finer than `drive_timeout_s`.
        self._watchdog_timer = node.create_timer(0.05, self._watchdogs)
        from adapters.exploration import configure_exploration
        from adapters.objective_planning import configure_objective_planning

        configure_exploration(self)
        configure_objective_planning(self)

    # ------------------------------------------------------------- capabilities

    def capabilities(self) -> list[str]:
        """Only what this robot can actually honour (protocol rule 4)."""
        caps: list[str] = []
        if getattr(self, "exploration", None) is not None:
            caps.append("explore")
        if getattr(self, "objective_planner", None) is not None:
            caps.append("plan_objective")
        if self.path_client is not None or self.traj_client is not None:
            caps.append("navigate")
        if self.cfg["topics"].get("camera") or self.cfg["topics"].get(
            "camera_compressed"
        ):
            caps.append("camera")
        if self.cfg["topics"].get("battery"):
            caps.append("battery")
        if self.cfg.get("network_iface"):
            caps.append("network")
        if self.pub_cmd is not None:
            caps.append("estop")
        services = self.cfg.get("services") or {}
        topics = self.cfg.get("topics") or {}
        if (
            any(services.get(name) for name in BODY_ACTIONS)
            or bool(topics.get("body_cmd"))
            or getattr(self, "pub_body_cmd", None) is not None
        ):
            caps.append("body")
        # A camera click is projected with the same depth the detections use.
        if (
            "camera" in caps
            and (
                (topics.get("camera_depth") and topics.get("camera_info"))
                or topics.get("camera_depth_points")
            )
            and self._pixel_goals_in_planning_frame()
        ):
            caps.append("project_pixel")
        return caps

    # ------------------------------------------------------------- ROS inputs

    def _on_plan(self, msg: NavPath) -> None:
        self._receive_plan(msg, local=False)

    def _on_local_plan(self, msg: NavPath) -> None:
        """Keep DWB's currently selected local trajectory for the UI."""
        self._receive_plan(msg, local=True)

    def _receive_plan(self, msg: NavPath, *, local: bool) -> None:
        """Publish the planner's intended route, in ``navigation_frame``.

        Nav2's global and DWB local plans normally already use ``navigation_frame``.
        Keeping the transform path here as well makes this safe for a controller
        or vendor planner that publishes its route in another connected frame,
        and avoids drawing a perfectly plausible route at the wrong place.
        """
        if not msg.poses:
            if local:
                self._local_planned_path = []
            else:
                self._global_planned_path = []
            self.planned_path = (
                self._local_planned_path
                if len(self._local_planned_path) > 1
                else self._global_planned_path
            )
            return

        frame = str(getattr(msg.header, "frame_id", "") or "").lstrip("/")
        if not frame or frame == self.navigation_frame:
            points = np.array(
                [
                    [ps.pose.position.x, ps.pose.position.y, ps.pose.position.z]
                    for ps in msg.poses
                ],
                dtype=np.float64,
            )
        else:
            try:
                stamp = getattr(msg.header, "stamp", None)
                tf_time = (
                    rclpy.time.Time.from_msg(stamp)
                    if stamp is not None
                    else rclpy.time.Time()
                )
                tf = self.tf_buffer.lookup_transform(
                    self.navigation_frame, frame, tf_time
                )
            except Exception as exc:
                if not self._plan_frame_warned:
                    self._plan_frame_warned = True
                    self.node.get_logger().warn(
                        f"[{self.id}] no {self.navigation_frame} -> {frame} transform for "
                        f"the {'local' if local else 'global'} planned path; "
                        f"not publishing it: {exc}"
                    )
                if local:
                    self._local_planned_path = []
                else:
                    self._global_planned_path = []
                self.planned_path = (
                    self._local_planned_path
                    if len(self._local_planned_path) > 1
                    else self._global_planned_path
                )
                return
            points = np.array(
                [
                    [ps.pose.position.x, ps.pose.position.y, ps.pose.position.z]
                    for ps in msg.poses
                ],
                dtype=np.float64,
            )
            points = transform_points(points, tf.transform)
            if points is None:
                if local:
                    self._local_planned_path = []
                else:
                    self._global_planned_path = []
                self.planned_path = (
                    self._local_planned_path
                    if len(self._local_planned_path) > 1
                    else self._global_planned_path
                )
                return

        # Planner paths can contain thousands of poses. Keep enough detail for
        # a smooth line while preventing one robot_state from monopolising the
        # websocket payload.
        max_points = 120
        if len(points) > max_points:
            indices = np.linspace(0, len(points) - 1, max_points, dtype=int)
            points = points[indices]
        path = [
            {"x": round(float(x), 3), "y": round(float(y), 3)} for x, y in points[:, :2]
        ]
        if local:
            self._local_planned_path = path
        else:
            self._global_planned_path = path
        self.planned_path = (
            self._local_planned_path
            if len(self._local_planned_path) > 1
            else self._global_planned_path
        )

    def _on_camera_compressed(self, msg: CompressedImage) -> None:
        if msg.format and "jpeg" not in msg.format.lower():
            return
        jpeg = bytes(msg.data)
        # Queue for detection; do NOT run inference here. See run_detection().
        self._detect_pending = (jpeg, getattr(msg, "header", None))

    def _on_camera_raw(self, msg: Image) -> None:
        # Detection takes JPEG internally. Imported lazily so a robot with no
        # camera needs no OpenCV. Hardware video is produced separately by the
        # H.264 RTSP media publisher; this conversion never goes to the backend.
        try:
            import cv2
        except ImportError:
            return
        frame = self._image_to_bgr(msg)
        if frame is None:
            if not self._camera_encoding_warned:
                self._camera_encoding_warned = True
                self.node.get_logger().warn(
                    f"[{self.id}] cannot decode camera encoding "
                    f"{getattr(msg, 'encoding', '?')!r}; detection has no frames"
                )
            return
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return
        jpeg = buf.tobytes()
        self._detect_pending = (jpeg, getattr(msg, "header", None))

    def run_detection(self) -> None:
        """Detect on the newest queued frame. Runs OFF the ROS executor thread.

        Inference is a blocking HTTP round trip to the sidecar (up to
        `timeout_s`), and `_depth_map_position` adds a tf2 lookup per detection.
        Called from a subscription callback, as it used to be, all of that ran
        inside the single-threaded executor and stalled every other callback on
        the node — odometry, the map, and the very TF the pose report depends
        on — several times a second. `adapter_sim` has always run detection off
        the ROS thread; this is the same arrangement.
        """
        pending = self._detect_pending
        self._detect_pending = None
        if pending is None or not self._detection_due():
            return
        jpeg, image_header = pending
        try:
            import cv2

            frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                self._detect_bgr(frame, due_checked=True, image_header=image_header)
        except (ValueError, TypeError):
            return

    def _depth_image_kwargs(self, depth_header) -> dict | None:
        """Extra args for `point_for_depth_image`, or None to skip this frame.

        `camera_color_info` means the operator image and the depth image are
        not the same grid.  Sampling depth as if it were RGB-aligned would
        put the marker in the wrong place, so a missing optical TF is a skip
        rather than a fallback.
        """
        color_info = self._camera_color_info
        if color_info is None:
            return {}
        color_frame = getattr(getattr(color_info, "header", None), "frame_id", "") or ""
        depth_frame = getattr(depth_header, "frame_id", "") or ""
        if not color_frame or not depth_frame or color_frame == depth_frame:
            return {"color_camera_info": color_info}
        try:
            stamp_msg = getattr(depth_header, "stamp", None)
            stamp = (
                rclpy.time.Time.from_msg(stamp_msg)
                if stamp_msg is not None
                else rclpy.time.Time()
            )
            try:
                tf = self.tf_buffer.lookup_transform(
                    color_frame, depth_frame, stamp, timeout=Duration(seconds=0.1)
                )
            except Exception:
                tf = self.tf_buffer.lookup_transform(
                    color_frame, depth_frame, rclpy.time.Time()
                )
            return {
                "color_camera_info": color_info,
                "depth_to_color": tf.transform,
            }
        except Exception as exc:
            now = time.monotonic()
            if now - self._last_depth_warning_at >= 10.0:
                self._last_depth_warning_at = now
                self.node.get_logger().warn(
                    f"[{self.id}] cannot join colour detection to depth: {exc}"
                )
            return None

    def _depth_map_position(
        self, bbox, image_header=None, polygon=None
    ) -> dict[str, float] | None:
        return self._depth_hit(bbox, image_header, polygon)[0]

    def _depth_hit(
        self, bbox, image_header=None, polygon=None, *, with_height=False
    ) -> tuple[dict[str, float] | None, str | None]:
        """`_depth_map_position`, with the reason when there is no position.

        `with_height` adds the hit's `height` above the robot's floor: its
        navigation-frame z less base_frame's, plus `perception.base_height_m`
        (base_frame above the floor). Left out when the pose has no z.
        """
        perception = self.cfg.get("perception", {})
        image_time = self._stamp_seconds(image_header)
        max_age = float(perception.get("depth_max_age_s", 1.0))
        min_range = float(perception.get("depth_min_m", 0.15))
        max_range = float(perception.get("depth_max_m", 8.0))
        camera_point = None
        source_header = None
        # Why there is no point, by the last source that was tried.
        reason = "no_depth"

        depth_image = self._camera_depth_image
        camera_info = self._camera_info
        if depth_image is not None and camera_info is not None:
            depth_header = getattr(depth_image, "header", None)
            depth_time = self._stamp_seconds(depth_header)
            if (
                image_time is None
                or depth_time is None
                or abs(image_time - depth_time) <= max_age
            ):
                extra = self._depth_image_kwargs(depth_header)
                if extra is None:
                    reason = "no_tf"
                else:
                    configured_scale = perception.get("depth_scale")
                    camera_point = point_for_depth_image(
                        depth_image,
                        camera_info,
                        bbox,
                        polygon=polygon,
                        min_range_m=min_range,
                        max_range_m=max_range,
                        depth_scale=(
                            None
                            if configured_scale is None
                            else float(configured_scale)
                        ),
                        **extra,
                    )
                    source_header = depth_header
            else:
                reason = "stale_depth"

        cloud = self._camera_depth_cloud
        if camera_point is None and cloud is not None:
            cloud_header = getattr(cloud, "header", None)
            cloud_time = self._stamp_seconds(cloud_header)
            if (
                image_time is None
                or cloud_time is None
                or abs(image_time - cloud_time) <= max_age
            ):
                camera_point = point_for_bbox(
                    cloud,
                    bbox,
                    polygon=polygon,
                    min_range_m=min_range,
                    max_range_m=max_range,
                )
                source_header = cloud_header
                reason = "no_depth"
            else:
                reason = "stale_depth"
        if camera_point is None or source_header is None:
            return None, reason
        frame_id = getattr(source_header, "frame_id", "")
        if not frame_id:
            return None, "no_tf"
        try:
            if frame_id == self.navigation_frame:
                map_point = camera_point
            else:
                stamp_msg = getattr(source_header, "stamp", None)
                stamp = (
                    rclpy.time.Time.from_msg(stamp_msg)
                    if stamp_msg is not None
                    else rclpy.time.Time()
                )
                try:
                    tf = self.tf_buffer.lookup_transform(
                        self.navigation_frame,
                        frame_id,
                        stamp,
                        timeout=Duration(seconds=0.1),
                    )
                except Exception:
                    tf = self.tf_buffer.lookup_transform(
                        self.navigation_frame, frame_id, rclpy.time.Time()
                    )
                map_point = transform_point(camera_point, tf.transform)
            if map_point is None:
                return None, "no_depth"
            position = {
                "x": round(float(map_point[0]), 3),
                "y": round(float(map_point[1]), 3),
            }
            if with_height:
                base = self.map_pose()
                if "z" in base:
                    position["height"] = round(
                        float(map_point[2])
                        - float(base["z"])
                        + float(perception.get("base_height_m", 0.0)),
                        3,
                    )
            return position, None
        except Exception as exc:
            now = time.monotonic()
            if now - self._last_depth_warning_at >= 10.0:
                self._last_depth_warning_at = now
                self.node.get_logger().warn(
                    f"[{self.id}] cannot place camera detection in {self.navigation_frame}: {exc}"
                )
            return None, "no_tf"

    # ------------------------------------------------------------- pose

    def map_pose(self) -> dict[str, float]:
        """The robot's pose in its navigation-map frame, via tf2.

        A tf2 lookup rather than composing transforms we recognise by name.
        `adapter_sim` can compose `navigation_frame -> odom -> base_link` because we
        built that tree; a real robot's tree has links we do not know about, and
        hardcoding a chain through them is how an adapter ends up reporting a
        pose that is subtly wrong (this project has already made that mistake
        once, with a 0.47 m error nobody noticed).

        Falls back to raw odometry only if TF is unavailable, and says so once —
        reporting the map origin forever would look like a stationary robot.
        """
        try:
            tf = self.tf_buffer.lookup_transform(
                self.navigation_frame, self.base_frame, rclpy.time.Time()
            )
            t = tf.transform
            return {
                "x": t.translation.x,
                "y": t.translation.y,
                "z": t.translation.z,
                "yaw": yaw_of(t.rotation),
            }
        except Exception:
            fallback = getattr(self, "_odom_pose", None)
            if fallback is None:
                return {"x": 0.0, "y": 0.0, "yaw": 0.0}
            if not self._pose_warned:
                self._pose_warned = True
                if getattr(self, "_odom_frame", "") == self.navigation_frame:
                    detail = (
                        f"using direct {self.navigation_frame}-frame odometry instead"
                    )
                else:
                    detail = (
                        "falling back to raw odometry, which DRIFTS. Check that SLAM "
                        "or localisation is running and publishing TF"
                    )
                self.node.get_logger().warn(
                    f"[{self.id}] no {self.navigation_frame} -> {self.base_frame} transform; "
                    f"{detail}."
                )
            return dict(fallback)

    # ------------------------------------------------------------- commands

    def drive(self, linear: float, angular: float) -> None:
        if self.pub_cmd is None:
            return
        with self._goal_lock:
            moving = abs(linear) > 1e-3 or abs(angular) > 1e-3
            # Operator motion always preempts autonomy. Changing nav_status
            # stops the isolated relay; cancel also terminates the ROS action.
            if moving:
                if (
                    self._nav_execution_enabled
                    or self._goal_handle is not None
                    or self._trajectory_target is not None
                    or bool(self._trajectory_step)
                ):
                    self.cancel_goal()
                else:
                    # A planner may own a generation while no action exists.
                    # Invalidate it without calling Spot's stop service for
                    # every subsequent joystick sample.
                    self._goal_generation += 1
                    self.goal = None
                    self.planned_path = []
                    self._local_planned_path = []
                    self._global_planned_path = []
                    self.nav_status = "cancelled"
            twist = Twist()
            twist.linear.x = float(linear)
            twist.angular.z = float(angular)
            self.pub_cmd.publish(twist)
            self.mode = "teleop" if moving else self.mode
            self._last_drive_at = time.monotonic() if moving else 0.0

    def stop(self) -> None:
        exploration = getattr(self, "exploration", None)
        with self._goal_lock:
            # Ended in the goal-lock section a zone-expiry restart starts in.
            if exploration is not None:
                exploration.stop()
            self.cancel_goal()
            self.mode = "estop"

    def set_stand_height(self, height: float) -> bool:
        """Command Spot's stand height in range [-0.15, 0.15] meters relative to default."""
        try:
            h = float(height)
        except (ValueError, TypeError):
            self.node.get_logger().warn(f"[{self.id}] invalid stand height {height!r}")
            return False
        clamped_h = max(-0.15, min(0.15, h))
        self._target_body_height = clamped_h

        # 1. Update Spot mobility parameters via /body_pose so walking (cmd_vel)
        # and locomotion commands maintain this body height offset.
        if getattr(self, "pub_body_pose", None) is not None and Pose is not None:
            pose = Pose()
            pose.position.x = 0.0
            pose.position.y = 0.0
            pose.position.z = float(clamped_h)
            pose.orientation.x = 0.0
            pose.orientation.y = 0.0
            pose.orientation.z = 0.0
            pose.orientation.w = 1.0
            self.pub_body_pose.publish(pose)

        # 2. Call /set_stand_height service to immediately update the stand posture if standing.
        client = self._stand_height_client
        if client is not None and SetStandHeight is not None:
            if client.wait_for_service(timeout_sec=1.0):
                req = SetStandHeight.Request()
                req.height = float(clamped_h)
                future = client.call_async(req)
                deadline = time.monotonic() + 5.0
                while not future.done() and time.monotonic() < deadline:
                    time.sleep(0.05)
                if future.done():
                    try:
                        resp = future.result()
                        ok = bool(getattr(resp, "success", True))
                        message = str(getattr(resp, "message", "") or "")
                        if ok:
                            self.node.get_logger().info(
                                f"[{self.id}] set_stand_height({clamped_h:+.2f}m): ok"
                                + (f" ({message})" if message else "")
                            )
                        else:
                            self.node.get_logger().warn(
                                f"[{self.id}] set_stand_height({clamped_h:+.2f}m): refused"
                                + (f" ({message})" if message else "")
                            )
                    except Exception as exc:
                        self.node.get_logger().warn(
                            f"[{self.id}] set_stand_height failed: {exc}"
                        )
        return True

    def body_command(
        self, action: str, height: float | None = None, **kwargs: Any
    ) -> str | None:
        """Claim/release the body lease, sit/stand, or adjust stand height.

        `stand` powers the motors first when `services.power_on` is set —
        Clearpath's `/stand` fails if the robot is still sitting unpowered.
        `claim` also releases the software e-stop and drops a leftover tablet
        keepalive; without that, `/power_on` returns KeepaliveMotorsOffError
        and the GUI button looks like a no-op. Each call is a Trigger;
        failures are logged and not retried here.

        Returns the refusal reason (unknown action, the action's own service
        missing or not succeeding), or None; the session reports it.
        """
        action = str(action or "")
        if action == "set_height" or (action == "stand" and height is not None):
            if height is not None:
                if not self.set_stand_height(height):
                    return f"invalid stand height {height!r}"
                return None
        if action not in BODY_ACTIONS:
            return f"unknown body action {action!r}"
        pub = getattr(self, "pub_body_cmd", None)
        if pub is not None and String is not None:
            msg = String()
            msg.data = action
            pub.publish(msg)
            return None
        if action == "claim":
            ok = self._call_trigger("claim")
            self._call_trigger("estop_release")
            self._call_trigger("clear_keepalive")
            return self._body_refusal("claim", ok)
        if action == "stand":
            self._call_trigger("estop_release")
            self._call_trigger("clear_keepalive")
            self._call_trigger("power_on")
            ok = self._call_trigger("stand")
            if self._target_body_height != 0.0:
                self.set_stand_height(self._target_body_height)
            return self._body_refusal("stand", ok)
        return self._body_refusal(action, self._call_trigger(action))

    def _body_refusal(self, name: str, ok: bool) -> str | None:
        """The reason a body action's own Trigger did not succeed, or None.
        Optional helper services (e-stop release, keepalive, power) stay
        logged only, as before."""
        if ok:
            return None
        if self._body_clients.get(name) is None or Trigger is None:
            return f"body command {name!r} has no service configured"
        return f"body service {name!r} did not succeed"

    def _call_trigger(self, name: str) -> bool:
        client = self._body_clients.get(name)
        if client is None or Trigger is None:
            if name not in OPTIONAL_BODY_SERVICES:
                self.node.get_logger().warn(
                    f"[{self.id}] body command {name!r} has no service configured"
                )
            return False
        if not client.wait_for_service(timeout_sec=3.0):
            self.node.get_logger().warn(
                f"[{self.id}] body service {name!r} is not up "
                "(is spot_driver running?)"
            )
            return False
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 20.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done():
            self.node.get_logger().warn(f"[{self.id}] body service {name!r} timed out")
            return False
        try:
            resp = future.result()
        except Exception as exc:
            self.node.get_logger().warn(
                f"[{self.id}] body service {name!r} failed: {exc}"
            )
            return False
        ok = bool(getattr(resp, "success", True))
        message = str(getattr(resp, "message", "") or "")
        if ok:
            self.node.get_logger().info(
                f"[{self.id}] body {name}: ok" + (f" ({message})" if message else "")
            )
        else:
            self.node.get_logger().warn(
                f"[{self.id}] body {name}: refused"
                + (f" ({message})" if message else "")
            )
        return ok

    def _call_trigger_async(self, name: str) -> bool:
        """Start a Trigger request without holding up the control path.

        This is reserved for commands such as Spot's SDK stop where waiting for
        the service response would delay the operator's next velocity command.
        Ordinary body transitions remain synchronous so their required order
        (claim, e-stop release, power on, stand) is preserved.
        """
        client = self._body_clients.get(name)
        if client is None or Trigger is None:
            if name not in OPTIONAL_BODY_SERVICES:
                self.node.get_logger().warn(
                    f"[{self.id}] body command {name!r} has no service configured"
                )
            return False
        try:
            if not client.wait_for_service(timeout_sec=0.0):
                self.node.get_logger().warn(
                    f"[{self.id}] body service {name!r} is not up "
                    "(is spot_driver running?)"
                )
                return False
            future = client.call_async(Trigger.Request())
        except Exception as exc:
            self.node.get_logger().warn(
                f"[{self.id}] body service {name!r} failed to start: {exc}"
            )
            return False

        def report_result(done) -> None:
            try:
                resp = done.result()
            except Exception as exc:
                self.node.get_logger().warn(
                    f"[{self.id}] body service {name!r} failed: {exc}"
                )
                return
            ok = bool(getattr(resp, "success", True))
            message = str(getattr(resp, "message", "") or "")
            log = self.node.get_logger().info if ok else self.node.get_logger().warn
            state = "ok" if ok else "refused"
            log(
                f"[{self.id}] body {name}: {state}"
                + (f" ({message})" if message else "")
            )

        future.add_done_callback(report_result)
        return True

    def plan_objective(self, objective: str, goal: dict | None = None) -> bool:
        planner = getattr(self, "objective_planner", None)
        if planner is None:
            return False
        return planner.plan(objective, goal or {})

    def return_home(self, goal: dict | None = None) -> bool:
        planner = getattr(self, "objective_planner", None)
        return bool(planner and planner.return_home(goal))

    def follow_path(
        self,
        plan,
        expected_generation: int | None = None,
        not_after: float | None = None,
        pre_submit=None,
    ) -> int | bool | None:
        """Submit the complete validated MGG route to Nav2's controller."""
        if not plan.poses:
            return False
        if expected_generation is not None:
            with self._goal_lock:
                if expected_generation != self._goal_generation:
                    return None
                if not_after is not None and time.monotonic() >= not_after:
                    return None
        if self.path_client is None:
            if expected_generation is None:
                self.nav_status = "failed"
            return False
        remaining = (
            math.inf if not_after is None else max(0.0, not_after - time.monotonic())
        )
        if remaining <= 0.0:
            return None
        if (
            not self.path_client.server_is_ready()
            and not self.path_client.wait_for_server(timeout_sec=min(3.0, remaining))
        ):
            self.node.get_logger().warn(
                f"[{self.id}] FollowPath action server not available; path dropped"
            )
            if expected_generation is None:
                self.nav_status = "failed"
            return False

        from adapters.exploration import follow_path_goal

        msg = follow_path_goal(plan)

        final = plan.poses[-1]
        with self._goal_lock:
            if not_after is not None and time.monotonic() >= not_after:
                return None
            if (
                expected_generation is not None
                and expected_generation != self._goal_generation
            ):
                return None
            if pre_submit is not None and not pre_submit():
                return None
            if expected_generation is None:
                self.cancel_goal()
            generation = self._goal_generation
            # A whole route is not a spliced local path: no prefix fence.
            self._local_fence = None
            self._trajectory_target = None
            self._arm_goal({"x": final.x, "y": final.y}, relay_nav=True)
            self.goal.update(z=final.z, frame_id=plan.frame_id)
            self.planned_path = [{"x": pose.x, "y": pose.y} for pose in plan.poses]
            try:
                future = self.path_client.send_goal_async(msg)
            except Exception as exc:
                self.node.get_logger().warn(
                    f"[{self.id}] path submission failed: {exc}"
                )
                if expected_generation is None:
                    self._finish_goal("failed")
                else:
                    self._nav_execution_enabled = False
                    self.goal = None
                    self.planned_path = []
                    self.nav_status, self.mode = "active", "idle"
                return False
            self._follow_path_display = (generation, plan)
            self._reset_route_watchdog()
            future.add_done_callback(
                lambda f, g=generation: self._on_goal_response(f, g)
            )
            return generation

    # -- spliced local paths (exploration v2) ------------------------------
    #
    # The local planner extends the executing path every cycle. Each extension
    # is a new FollowPath goal that preempts the running one inside Nav2's
    # controller, so the robot never stops between plans; the relay stays
    # open and the replaced handle retires silently. The local motion fence
    # (adapters/local_motion_fence.py) caps every relayed command so the robot
    # can stop within the committed prefix of the accepted path.

    def splice_path(self, plan, expected_generation: int) -> int | bool | None:
        """Hand a validated ``LocalPath`` to the controller without stopping.

        Returns the goal generation once the goal is sent (the dispatch the
        splicer may accept on), None when ``expected_generation`` lost
        ownership, and False when nothing was sent. While a path of the same
        session executes behind an open relay, the relay stays open;
        otherwise it opens only when Nav2 accepts. The fence is armed with
        ``plan`` only on acceptance, and never after a Stop, cancel, teleop
        or ``fence_local_motion`` that came first. Never waits for the
        action server: a local path is due within a planning cycle.
        """
        route = plan.plan
        if not route.poses:
            return False
        with self._goal_lock:
            if expected_generation != self._goal_generation:
                return None
        if self.path_client is None or not self.path_client.server_is_ready():
            self.node.get_logger().warn(
                f"[{self.id}] FollowPath action server not available; "
                "local path dropped"
            )
            return False

        from adapters.exploration import follow_path_goal

        msg = follow_path_goal(route, reverse=any(plan.reverse))
        fence = bridge_local_fence(self)
        with self._goal_lock:
            if expected_generation != self._goal_generation:
                return None
            self._local_fence = fence  # a whole route may have dropped it
            continuous = (
                self._goal_handle is not None
                and self._nav_execution_enabled
                and fence.armed
                and fence.session_id == plan.session_id
            )
            if not continuous:
                fence.invalidate()
                self._trajectory_target = None
                final = route.poses[-1]
                self._arm_goal({"x": final.x, "y": final.y}, relay_nav=False)
                self._show_route(route)
            generation = self._goal_generation
            token = getattr(self, "_local_fence_token", 0)
            serial = getattr(self, "_splice_serial", 0) + 1
            self._splice_serial = serial
            try:
                future = self.path_client.send_goal_async(msg)
            except Exception as exc:
                self.node.get_logger().warn(
                    f"[{self.id}] local path submission failed: {exc}"
                )
                if not continuous:
                    self._nav_execution_enabled = False
                    self.goal = None
                    self.planned_path = []
                    self.nav_status, self.mode = "active", "idle"
                return False
            if not continuous:
                self._follow_path_display = (generation, route)
            self._note_pending_splice(serial)
            future.add_done_callback(
                lambda f: self._on_splice_response(f, generation, token, serial, plan)
            )
            return generation

    def _show_route(self, route) -> None:
        final = route.poses[-1]
        self.goal = {
            "x": float(final.x),
            "y": float(final.y),
            "z": float(final.z),
            "frame_id": route.frame_id,
        }
        self.planned_path = [{"x": pose.x, "y": pose.y} for pose in route.poses]

    def _splice_current(self, generation: int, token: int, serial: int) -> bool:
        """Whether a splice sent as ``serial`` may still execute. Caller locks."""
        return (
            generation == self._goal_generation
            and token == getattr(self, "_local_fence_token", 0)
            and serial > getattr(self, "_splice_accepted", 0)
            and self.nav_status == "active"
        )

    def _fail_splice(self) -> None:
        """Stop the executing path as well as the failed splice. Caller locks."""
        handle = self._goal_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
        self._finish_goal("failed")

    def _note_pending_splice(self, serial: int) -> None:
        """Remember that splice ``serial`` is in flight. Caller locks."""
        pending = set(getattr(self, "_pending_splices", ()))
        pending.add(serial)
        self._pending_splices = pending

    def _on_splice_result(self, future, generation, handle, serial) -> None:
        """The terminal of a goal ``splice_path`` sent as ``serial``.

        Continuous splices keep the goal generation, so only the current goal
        may end it: a replaced, fenced, failed or late goal settles silently,
        however many replacements followed. Nav2 may also deliver the current
        goal's preempted result before a newer splice's acceptance; that
        result waits until no splice sent after it is pending.
        """
        with self._goal_lock:
            if handle is not self._goal_handle or generation != self._goal_generation:
                if handle is getattr(self, "_route_stalled_handle", None):
                    self._route_stalled_handle = None
                return
            if any(later > serial for later in getattr(self, "_pending_splices", ())):
                deferred = list(getattr(self, "_deferred_results", []))
                deferred.append((future, generation, handle, serial))
                self._deferred_results = deferred
                return
            from adapters.local_execution import local_controller_result

            if local_controller_result(self, future):
                return
            self._on_goal_result(future, generation, handle)

    def _resolve_pending_splice(self, serial: int) -> None:
        """Release results no later pending splice holds back any more."""
        with self._goal_lock:
            pending = set(getattr(self, "_pending_splices", ()))
            pending.discard(serial)
            self._pending_splices = pending
            ready, waiting = [], []
            for entry in getattr(self, "_deferred_results", []):
                held = any(later > entry[3] for later in pending)
                (waiting if held else ready).append(entry)
            self._deferred_results = waiting
            # A replaced goal is no longer current and settles silently; any
            # other outcome (rejection, Stop, fence) is decided as usual.
            for entry in ready:
                self._on_splice_result(*entry)

    def _on_splice_response(self, future, generation, token, serial, plan) -> None:
        try:
            self._settle_splice(future, generation, token, serial, plan)
        finally:
            self._resolve_pending_splice(serial)

    def _settle_splice(self, future, generation, token, serial, plan) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            with self._goal_lock:
                if not self._splice_current(generation, token, serial):
                    return
                self.node.get_logger().warn(
                    f"[{self.id}] local path request failed: {exc}"
                )
                self._fail_splice()
            return
        with self._goal_lock:
            if not self._splice_current(generation, token, serial):
                # Stop, teleop, a fence or a newer splice won the race. The
                # late goal is cancelled once and never reopens the relay.
                if handle.accepted:
                    try:
                        handle.cancel_goal_async()
                    except Exception:
                        pass
                return
            if not handle.accepted:
                self.node.get_logger().warn(f"[{self.id}] local path rejected")
                self._fail_splice()
                return
            previous = self._goal_handle
            if previous is not None and previous is not getattr(
                self, "_splice_handle", None
            ):
                # A whole route preempted by a local path: its late result
                # goes through _on_goal_result, which must not end this goal.
                preempted = list(getattr(self, "_preempted_route_handles", []))
                preempted.append(previous)
                self._preempted_route_handles = preempted[-MAX_PREEMPTED_ROUTE_HANDLES:]
            self._goal_handle = handle
            self._splice_handle = handle
            self._splice_accepted = serial
            bridge_local_fence(self).arm(plan.session_id, plan)
            # A path break or restart within the route holds its stall clock
            # (adapters/route_progress.py route_progress_tick).
            bridge_route_watchdog(self).splice(plan.plan)
            self._show_route(plan.plan)
            self._follow_path_display = (generation, plan.plan)
            exploration = getattr(self, "exploration", None)
            if exploration is not None:
                exploration.controller_accepted(generation)
            try:
                result = handle.get_result_async()
                result.add_done_callback(
                    lambda f, g=generation, h=handle, n=serial: (
                        self._on_splice_result(f, g, h, n)
                    )
                )
            except Exception as exc:
                self.node.get_logger().warn(
                    f"[{self.id}] navigation result monitor failed: {exc}"
                )
                self._fail_splice()
                return
            self._nav_execution_enabled = True

    def fence_local_motion(self, reason: str) -> None:
        """Stop local-path motion now, whatever the cancel latency.

        For an invalidated prefix, Stop or the end of a session: the relay
        closes and a zero command goes out before the controller goal is
        cancelled. The goal generation and an active status are kept, so the
        owner can splice a replacement path; any splice already in flight is
        cancelled on acceptance instead of executing.
        """
        with self._goal_lock:
            self._local_fence_token = getattr(self, "_local_fence_token", 0) + 1
            fence = getattr(self, "_local_fence", None)
            if fence is not None:
                fence.invalidate()
            self._nav_execution_enabled = False
            self._nav_enable_on_accept = False
            if self.pub_cmd is not None:
                zero = Twist()
                zero.linear.x = 0.0
                zero.linear.y = 0.0
                zero.angular.z = 0.0
                self.pub_cmd.publish(zero)
            handle = self._goal_handle
            self._goal_handle = None
            if handle is not None:
                # Its late result is no longer current: _on_splice_result
                # settles it silently.
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass
            self.node.get_logger().warn(f"[{self.id}] local motion fenced: {reason}")

    def _on_traversability_grid(self, msg: OccupancyGrid) -> None:
        grid = getattr(self, "_cbf_static_grid", None)
        if grid is None:
            return
        info = msg.info
        grid.update(
            msg.data,
            int(info.width),
            int(info.height),
            float(info.resolution),
            float(info.origin.position.x),
            float(info.origin.position.y),
            frame_id=getattr(msg.header, "frame_id", ""),
            stamp_s=time.monotonic(),
        )

    def linear_velocity(self) -> tuple[float, float, float]:
        """Current odometry-frame linear velocity (vx, vy, vz) in m/s."""
        return getattr(self, "_world_velocity", (0.0, 0.0, 0.0))

    def is_cooperative_autonomy(self) -> bool:
        """True while autonomously executing a route (shares 50/50 CBF responsibility)."""
        return bool(
            getattr(self, "_nav_execution_enabled", False)
            and getattr(self, "nav_status", None) == "active"
        )

    def _on_nav_cmd_vel(self, msg) -> None:
        """Relay Nav2's smoothed command through reciprocal CBF-QP and the local motion fence."""
        if not self._nav_execution_enabled:
            return
        with goal_lock_if_free(self) as held:
            if not held or not self._nav_execution_enabled:
                return
            filtered = apply_ground_cbf(self, msg, time.monotonic())
            super()._on_nav_cmd_vel(local_fence_command(self, filtered))

    def _on_odom(self, msg) -> None:
        super()._on_odom(msg)
        # Where, how fast and when it was measured, for the local motion fence.
        p = msg.pose.pose.position
        try:
            yaw = yaw_of(msg.pose.pose.orientation)
            lin = msg.twist.twist.linear
            self._world_velocity = body_twist_to_world_velocity(
                yaw, float(lin.x), float(lin.y), float(lin.z)
            )
        except Exception:
            pass
        stamp = stamp_seconds(getattr(msg, "header", None))
        ros_now = ros_clock_seconds(self.node)
        mono_now = time.monotonic()
        self._local_pose = newer_sample(
            getattr(self, "_local_pose", None),
            (p.x, p.y, odometry_speed(msg)),
            stamp,
            ros_now,
            mono_now,
        )
        # Keep 6-DOF roll/pitch from raw odometry so TiltGuard remains live even
        # when odom_to_tf publishes a flattened planar TF for 2D Nav2 consumers.
        try:
            roll, pitch = roll_pitch_of(msg.pose.pose.orientation)
            self._odom_attitude = newer_sample(
                getattr(self, "_odom_attitude", None),
                (float(p.x), float(p.y), float(roll), float(pitch)),
                stamp,
                ros_now,
                mono_now,
            )
        except Exception:
            pass

    def _local_motion_sample(self, frame, *, after=None):
        """The odometry position in ``frame``, its speed and age; None if stale.

        Local paths are planned in the odometry frame, so the odometry topic
        is the pose; a path in any other frame is held at zero. The age counts
        from the message stamp, so a late delivery is stale.
        """
        target = str(frame or "").lstrip("/")
        odom_frame = str(getattr(self, "_odom_frame", "") or "").lstrip("/")
        pose = getattr(self, "_local_pose", None)
        if not target or target != odom_frame:
            if getattr(self, "_local_frame_warned", None) != target:
                self._local_frame_warned = target
                self.node.get_logger().warn(
                    f"[{self.id}] local path frame {target!r} is not the "
                    f"odometry frame {odom_frame!r}; local motion held"
                )
            return None
        if pose is None:
            return None
        age = time.monotonic() - pose.measured_at
        if after is not None and pose.measured_at <= after:
            return None
        if age > POSE_STALE_S:
            return None
        x, y, speed = pose.value
        return (x, y), speed, age

    def local_motion_fence_watchdog(self) -> None:
        """50 Hz: re-cap the relayed command as the robot nears the boundary."""
        try:
            with goal_lock_if_free(self) as held:
                if held:
                    local_fence_tick(self)
        except Exception as exc:
            self.node.get_logger().warn(
                f"[{self.id}] local motion fence watchdog failed: {exc}"
            )

    def _navigate_trajectory(self, goal: dict[str, float]) -> None:
        """Spot click-to-pose: map-frame goal -> body-frame Trajectory.

        Same path as `spot_high_level_controller`: TF `map` into `body`, then
        Clearpath `/trajectory`. The driver rejects any other frame_id.
        """
        if Trajectory is None or (
            not self.traj_client.server_is_ready()
            and not self.traj_client.wait_for_server(timeout_sec=3.0)
        ):
            self.node.get_logger().warn(
                f"[{self.id}] Spot trajectory action not available; goal dropped"
            )
            self.nav_status = "failed"
            return
        pose = self._goal_in_body(goal)
        if pose is None:
            self.nav_status = "failed"
            return
        if not self._apply_trajectory_velocity_limit():
            # A configured limit is a safety constraint, not a preference. Do
            # not let Spot execute at its unrestricted default merely because
            # the driver restarted or its service is temporarily unavailable.
            self.nav_status = "failed"
            self.mode = "idle"
            return
        with self._goal_lock:
            self._goal_generation += 1
            generation = self._goal_generation
            self._arm_goal(goal)
            if self._trajectory_is_diff_drive():
                self._trajectory_target = {
                    "x": float(goal["x"]),
                    "y": float(goal["y"]),
                }
                if "yaw" in goal and goal["yaw"] is not None:
                    self._trajectory_target["yaw"] = float(goal["yaw"])
                self._trajectory_step_count = 0
                self._continue_diff_trajectory(generation)
                return
            self._trajectory_target = None
            self._send_trajectory_pose(pose, generation, "holonomic")

    def _trajectory_is_diff_drive(self) -> bool:
        tcfg = self.cfg.get("trajectory") or {}
        control_mode = str(tcfg.get("control_mode") or "").strip().lower()
        if control_mode:
            return control_mode == "differential"
        # Backwards compatibility for profiles written before control_mode was
        # explicit. New Spot profiles keep a small non-zero SDK lateral limit:
        # an exactly zero-width velocity envelope makes its trajectory planner
        # report straight goals as BLOCKED on the current robot software.
        limit = tcfg.get("velocity_limit") or {}
        try:
            return math.isclose(float(limit.get("linear_y", 1.0)), 0.0, abs_tol=1e-9)
        except (TypeError, ValueError):
            return False

    def _body_trajectory_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = str(
            (self.cfg.get("trajectory") or {}).get("frame") or "body"
        )
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _progress_frame(self) -> str:
        """Frame to read remaining map-frame error from between diff-drive phases.

        Distinct from `trajectory.frame` (the frame_id Spot's driver requires
        on the outgoing command, and rejects any other value for). This is
        only ever used to compute numeric dx/dy/yaw internally — those numbers
        get repackaged by `_body_trajectory_pose` with `trajectory.frame` set
        again, so pointing this at a different, faster-updating frame never
        reaches the driver. See spot.yaml's `trajectory.progress_frame`
        comment for why Spot profiles set this to `body_fast`.
        """
        tcfg = self.cfg.get("trajectory") or {}
        frame = str(tcfg.get("progress_frame") or "").strip()
        return frame or str(tcfg.get("frame") or "body")

    def _continue_diff_trajectory(self, generation: int) -> None:
        """Issue the next rotate/straight/rotate step for a map-frame target."""
        if generation != self._goal_generation or self._trajectory_target is None:
            return
        tcfg = self.cfg.get("trajectory") or {}
        max_steps = max(1, int(tcfg.get("max_diff_drive_steps", 8)))
        if self._trajectory_step_count >= max_steps:
            self.node.get_logger().warn(
                f"[{self.id}] Spot differential trajectory did not converge "
                f"after {max_steps} steps"
            )
            self._finish_goal("failed")
            return

        relative = self._goal_in_body(
            self._trajectory_target, frame=self._progress_frame()
        )
        if relative is None:
            self._finish_goal("failed")
            return
        dx = float(relative.pose.position.x)
        dy = float(relative.pose.position.y)
        distance = math.hypot(dx, dy)
        position_tolerance = max(0.01, float(tcfg.get("position_tolerance_m", 0.15)))
        heading_tolerance = max(0.01, float(tcfg.get("heading_tolerance_rad", 0.08)))

        if distance > position_tolerance:
            bearing = math.atan2(dy, dx)
            # Do not ask Spot for a tiny in-place Trajectory rotation merely
            # because the map click is a few degrees off the body axis. The
            # Clearpath server commonly stops those commands immediately as
            # `not at goal`. If the resulting lateral miss is already inside
            # our position tolerance, drive the longitudinal projection now.
            if abs(dy) > position_tolerance:
                pose = self._body_trajectory_pose(0.0, 0.0, bearing)
                step = "align"
                step_error = abs(bearing)
            else:
                # Re-evaluate the map target after every completed action. Once
                # aligned, a body-x command is the differential-drive segment;
                # never pass the residual body-y error to Spot.
                pose = self._body_trajectory_pose(dx, 0.0, 0.0)
                step = "drive"
                step_error = distance
        elif "yaw" in self._trajectory_target:
            final_yaw = yaw_of(relative.pose.orientation)
            if abs(final_yaw) <= heading_tolerance:
                self.node.get_logger().info(
                    f"[{self.id}] Spot differential trajectory reached goal"
                )
                self._finish_goal("succeeded")
                return
            pose = self._body_trajectory_pose(0.0, 0.0, final_yaw)
            step = "final_turn"
            step_error = abs(final_yaw)
        else:
            self.node.get_logger().info(
                f"[{self.id}] Spot differential trajectory reached goal"
            )
            self._finish_goal("succeeded")
            return

        self._trajectory_step_count += 1
        self._trajectory_step_error = step_error
        self._send_trajectory_pose(pose, generation, step)

    def _send_trajectory_pose(
        self, pose: PoseStamped, generation: int, step: str
    ) -> None:
        tcfg = self.cfg.get("trajectory") or {}
        dur_s = max(1.0, float(tcfg.get("duration_s", 30.0)))
        msg = Trajectory.Goal()
        msg.target_pose = pose
        msg.duration.sec = int(dur_s)
        msg.duration.nanosec = int((dur_s - int(dur_s)) * 1e9)
        # Each differential phase is followed by a fresh map-frame error
        # check, so NEAR_GOAL is sufficient. The current Clearpath ROS 2 port
        # ignores this flag, but setting it correctly also supports newer
        # driver versions that honour it.
        msg.precise_positioning = (
            False
            if self._trajectory_target is not None
            else bool(tcfg.get("precise_positioning", True))
        )
        msg.disable_obstacle_avoidance = bool(
            tcfg.get("disable_obstacle_avoidance", False)
        )
        yaw = yaw_of(pose.pose.orientation)
        self.node.get_logger().info(
            f"[{self.id}] Spot trajectory step={step} "
            f"x={float(pose.pose.position.x):.3f} "
            f"y={float(pose.pose.position.y):.3f} yaw={yaw:.3f}"
        )
        with self._goal_lock:
            if generation != self._goal_generation:
                return
            self._trajectory_step = step
            try:
                future = self.traj_client.send_goal_async(msg)
            except Exception as exc:
                self.node.get_logger().warn(
                    f"[{self.id}] Spot trajectory submission failed: {exc}"
                )
                self._finish_goal("failed")
                return
            future.add_done_callback(
                lambda f, g=generation: self._on_goal_response(f, g)
            )

    def _apply_trajectory_velocity_limit(self) -> bool:
        """Apply Spot's configured mobility limit before accepting a goal.

        The limit lives in spot_driver rather than in the Trajectory action.
        Applying it for every goal makes the setting survive a driver restart
        that did not also restart this adapter.
        """
        limit = (self.cfg.get("trajectory") or {}).get("velocity_limit") or {}
        if not limit:
            return True
        client = self._velocity_client
        if client is None or SetVelocity is None:
            self.node.get_logger().warn(
                f"[{self.id}] trajectory velocity limit configured but "
                "spot_msgs/SetVelocity is unavailable; goal dropped"
            )
            return False
        if not client.wait_for_service(timeout_sec=3.0):
            self.node.get_logger().warn(
                f"[{self.id}] Spot max_velocity service is not up; goal dropped"
            )
            return False
        try:
            linear_x = float(limit["linear_x"])
            linear_y = float(limit.get("linear_y", linear_x))
            angular_z = float(limit["angular_z"])
        except (KeyError, TypeError, ValueError):
            self.node.get_logger().warn(
                f"[{self.id}] invalid trajectory velocity_limit; goal dropped"
            )
            return False
        if (
            not all(math.isfinite(v) for v in (linear_x, linear_y, angular_z))
            or linear_x <= 0.0
            or linear_y < 0.0
            or angular_z <= 0.0
        ):
            self.node.get_logger().warn(
                f"[{self.id}] trajectory linear_x/angular_z limits must be positive "
                "and linear_y must be non-negative; goal dropped"
            )
            return False

        request = SetVelocity.Request()
        request.velocity_limit.linear.x = linear_x
        request.velocity_limit.linear.y = linear_y
        request.velocity_limit.angular.z = angular_z
        future = client.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done():
            self.node.get_logger().warn(
                f"[{self.id}] Spot max_velocity service timed out; goal dropped"
            )
            return False
        try:
            response = future.result()
        except Exception as exc:
            self.node.get_logger().warn(
                f"[{self.id}] Spot max_velocity service failed: {exc}"
            )
            return False
        if not bool(getattr(response, "success", False)):
            message = str(getattr(response, "message", "") or "")
            self.node.get_logger().warn(
                f"[{self.id}] Spot rejected the trajectory velocity limit"
                + (f": {message}" if message else "")
            )
            return False
        return True

    def _arm_goal(self, goal: dict[str, float], *, relay_nav=False) -> None:
        self.goal = {"x": float(goal["x"]), "y": float(goal["y"])}
        self.nav_status = "active"
        self._nav_failure_reason = None
        self.mode = "nav"
        # Keep Nav2 output closed until this generation is accepted. The old
        # action can still publish while replacement acceptance is in flight.
        self._nav_execution_enabled = False
        self._nav_enable_on_accept = relay_nav

    def _goal_in_body(
        self, goal: dict[str, float], *, frame: str | None = None
    ) -> PoseStamped | None:
        frame = frame or str((self.cfg.get("trajectory") or {}).get("frame") or "body")
        try:
            tf = self.tf_buffer.lookup_transform(
                frame, self.navigation_frame, rclpy.time.Time()
            )
        except Exception as exc:
            self.node.get_logger().warn(
                f"[{self.id}] {self.navigation_frame} -> {frame} TF failed; goal dropped: {exc}"
            )
            return None
        xyz = transform_point((float(goal["x"]), float(goal["y"]), 0.0), tf.transform)
        if xyz is None:
            return None
        if "yaw" not in goal or goal["yaw"] is None:
            # A map click is a point, not a pose. Identity in the current body
            # frame tells Spot to keep the heading it had when the goal was
            # issued. Treating an absent yaw as map yaw zero made it reach the
            # point and then perform a surprising final turn.
            body_yaw = 0.0
        else:
            yaw = float(goal["yaw"])
            heading = transform_point(
                (math.cos(yaw), math.sin(yaw), 0.0),
                type(
                    "T",
                    (),
                    {
                        "rotation": tf.transform.rotation,
                        "translation": type("P", (), {"x": 0.0, "y": 0.0, "z": 0.0})(),
                    },
                )(),
            )
            if heading is None:
                return None
            body_yaw = math.atan2(float(heading[1]), float(heading[0]))
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = float(xyz[0])
        pose.pose.position.y = float(xyz[1])
        pose.pose.position.z = float(xyz[2])
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(body_yaw / 2.0)
        pose.pose.orientation.w = math.cos(body_yaw / 2.0)
        return pose

    def _on_goal_response(self, future, generation: int) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            with self._goal_lock:
                if generation != self._goal_generation:
                    return
                self.node.get_logger().warn(
                    f"[{self.id}] navigation goal response failed: {exc}"
                )
                self._finish_goal("failed")
            return
        # A cancellation or newer goal can win while send_goal_async is still
        # in flight. Cancel an accepted stale handle instead of abandoning an
        # action that would continue computing and publishing velocity forever.
        with self._goal_lock:
            if generation != self._goal_generation:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.node.get_logger().warn(
                    f"[{self.id}] navigation goal rejected"
                    + (
                        f" during {self._trajectory_step}"
                        if self._trajectory_step
                        else ""
                    )
                )
                self._finish_goal("failed")
                return
            self._goal_handle = handle
            exploration = getattr(self, "exploration", None)
            if exploration is not None:
                exploration.controller_accepted(generation)
            try:
                result = handle.get_result_async()
                result.add_done_callback(
                    lambda f, g=generation, h=handle: self._on_goal_result(f, g, h)
                )
            except Exception as exc:
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass
                self._nav_execution_enabled = False
                if self.pub_cmd is not None:
                    zero = Twist()
                    zero.linear.x = 0.0
                    zero.linear.y = 0.0
                    zero.angular.z = 0.0
                    self.pub_cmd.publish(zero)
                self.node.get_logger().warn(
                    f"[{self.id}] navigation result monitor failed: {exc}"
                )
                self._finish_goal("failed")
                return
            self._nav_execution_enabled = self._nav_enable_on_accept

    def _on_goal_result(self, future, generation: int, handle=None) -> None:
        with self._goal_lock:
            preempted = getattr(self, "_preempted_route_handles", [])
            if handle is not None and any(entry is handle for entry in preempted):
                # A whole route a local path replaced: its owner has moved on.
                self._preempted_route_handles = [
                    entry for entry in preempted if entry is not handle
                ]
                return
            if handle is not None and handle is getattr(
                self, "_route_stalled_handle", None
            ):
                # The route progress watchdog already recorded this goal's
                # failure and cancelled it. Its generation is still current,
                # possibly with a replacement route in flight, so this late
                # result must not relabel the outcome.
                self._route_stalled_handle = None
                return
            if generation != self._goal_generation:
                return
            self._finish_goal_result(future, generation)

    def _finish_goal_result(self, future, generation: int) -> None:
        from action_msgs.msg import GoalStatus

        try:
            outcome = future.result()
            status = outcome.status
        except Exception as exc:
            self.node.get_logger().warn(f"[{self.id}] navigation result failed: {exc}")
            self._finish_goal("failed")
            return
        result = getattr(outcome, "result", None)
        reason = navigation_failure_reason(
            result, aborted=status == GoalStatus.STATUS_ABORTED
        )
        reported_success = bool(getattr(result, "success", True))
        message = str(getattr(result, "message", "") or "")
        if status == GoalStatus.STATUS_SUCCEEDED and reported_success:
            if self._trajectory_target is not None:
                self.node.get_logger().info(
                    f"[{self.id}] Spot trajectory step={self._trajectory_step} complete"
                )
                self._goal_handle = None
                self._continue_diff_trajectory(generation)
                return
            self._finish_goal("succeeded")
            return
        if status == GoalStatus.STATUS_CANCELED:
            self._finish_goal("cancelled")
            return
        if (
            self._trajectory_target is not None
            and message == "not at goal"
            and self._diff_trajectory_made_progress()
        ):
            self.node.get_logger().info(
                f"[{self.id}] Spot trajectory step={self._trajectory_step} "
                "stopped early after making progress; recomputing target"
            )
            self._goal_handle = None
            self._continue_diff_trajectory(generation)
            return
        self.node.get_logger().warn(
            f"[{self.id}] navigation failed status={status}"
            + (f" step={self._trajectory_step}" if self._trajectory_step else "")
            + (f": {message}" if message else "")
        )
        self._finish_goal("failed", reason=reason)

    def _diff_trajectory_made_progress(self) -> bool:
        """Accept a driver `not at goal` only when TF proves useful motion."""
        target = self._trajectory_target
        before = self._trajectory_step_error
        if target is None or before is None:
            return False
        relative = self._goal_in_body(target, frame=self._progress_frame())
        if relative is None:
            return False
        dx = float(relative.pose.position.x)
        dy = float(relative.pose.position.y)
        tcfg = self.cfg.get("trajectory") or {}
        if self._trajectory_step == "drive":
            after = math.hypot(dx, dy)
            tolerance = max(0.01, float(tcfg.get("position_tolerance_m", 0.15)))
            minimum = max(0.005, float(tcfg.get("minimum_progress_m", 0.03)))
        elif self._trajectory_step == "align":
            after = abs(math.atan2(dy, dx))
            tolerance = max(0.01, float(tcfg.get("heading_tolerance_rad", 0.08)))
            minimum = max(0.005, float(tcfg.get("minimum_progress_rad", 0.02)))
        elif self._trajectory_step == "final_turn":
            after = abs(yaw_of(relative.pose.orientation))
            tolerance = max(0.01, float(tcfg.get("heading_tolerance_rad", 0.08)))
            minimum = max(0.005, float(tcfg.get("minimum_progress_rad", 0.02)))
        else:
            return False
        self.node.get_logger().info(
            f"[{self.id}] Spot trajectory step={self._trajectory_step} "
            f"remaining_error={after:.3f} previous_error={before:.3f}"
        )
        return after <= tolerance or after <= before - minimum

    def _finish_goal(self, status: str, *, reason: str | None = None) -> None:
        self._finish_goal_motion()
        self._nav_enable_on_accept = False
        self.nav_status = status
        self._nav_failure_reason = reason if status == "failed" else None
        self.mode = "idle"
        self.goal = None
        self.planned_path = []
        self._local_planned_path = []
        self._global_planned_path = []
        self._goal_handle = None
        self._trajectory_target = None
        self._trajectory_step = ""
        self._trajectory_step_count = 0
        self._trajectory_step_error = None
        self._reset_route_watchdog()
        # Exploration asks MGG for the next path on this terminal event rather
        # than on its next periodic tick, while the robot stands.
        exploration = getattr(self, "exploration", None)
        if exploration is not None:
            exploration.controller_finished()

    # -- route progress watchdog ------------------------------------------
    #
    # Nav2's SimpleProgressChecker measures displacement, so a robot rocking on
    # a step it cannot climb never produces `Failed to make progress`. The
    # shared watchdog in adapters/route_progress.py measures progress along
    # the FollowPath route instead and reports the same kind of failure.

    def _reset_route_watchdog(self) -> None:
        watchdog = getattr(self, "_route_watchdog", None)
        if watchdog is not None:
            watchdog.reset()

    def _route_progress_pose(self, frame) -> dict[str, float] | None:
        """The robot's XYZ pose and yaw in the route's frame, via tf2, or None."""
        if frame is None:
            return None
        target = str(frame).lstrip("/")
        if target == str(self.navigation_frame).lstrip("/"):
            return self.map_pose()
        try:
            tf = self.tf_buffer.lookup_transform(
                target, self.base_frame, rclpy.time.Time()
            )
            pose = {
                "x": float(tf.transform.translation.x),
                "y": float(tf.transform.translation.y),
                "z": float(tf.transform.translation.z),
                "yaw": float(yaw_of(tf.transform.rotation)),
            }
        except Exception:
            return None
        return pose

    def _attitude_sample(self) -> AttitudeSample | None:
        """Position and attitude of base_frame in the navigation frame, or None.

        Prefers fresh 6-DOF odometry attitude (so planar TF flattening never
        blinds TiltGuard), falling back to TF map -> base_frame.
        """
        odom_att = getattr(self, "_odom_attitude", None)
        if (
            odom_att is not None
            and (time.monotonic() - odom_att.measured_at) <= POSE_STALE_S
        ):
            x, y, roll, pitch = odom_att.value
            return AttitudeSample(x, y, roll, pitch)
        try:
            tf = self.tf_buffer.lookup_transform(
                self.navigation_frame, self.base_frame, rclpy.time.Time()
            )
            t = tf.transform
            roll, pitch = roll_pitch_of(t.rotation)
            return AttitudeSample(
                float(t.translation.x), float(t.translation.y), roll, pitch
            )
        except Exception:
            return None

    def _fail_route_progress(self, generation: int, reason: str) -> bool:
        """Retire the route as the controller no-progress failure it is.

        The goal generation stays current, exactly as after Nav2's own
        ``Failed to make progress`` abort, so the exploration and objective
        recovery paths keep their ownership of it and can submit a replacement
        route. The cancelled handle is remembered so its late result cannot
        relabel this failure. The velocity relay closes with the failure, and
        a zero command stops the driver that received the last relayed one.
        """
        with self._goal_lock:
            if generation != self._goal_generation or self.nav_status != "active":
                return False
            handle = self._goal_handle
            if handle is None:
                return False
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
            self._route_stalled_handle = handle
            self.node.get_logger().warn(
                f"[{self.id}] {reason}; cancelling the route as a controller "
                "no-progress failure"
            )
            self._finish_goal("failed", reason=reason)
            if self.pub_cmd is not None:
                zero = Twist()
                zero.linear.x = 0.0
                zero.linear.y = 0.0
                zero.angular.z = 0.0
                self.pub_cmd.publish(zero)
            return True

    def cancel_goal(self) -> int:
        with self._goal_lock:
            from adapters.local_execution import LocalPathExecutor

            executor = getattr(self, "local_executor", None)
            if isinstance(executor, LocalPathExecutor):
                executor.end("cancelled")
            # A latched drive must not re-apply after a cancel or stop.
            self._pending_drive = None
            fence = getattr(self, "_local_fence", None)
            if fence is not None:
                fence.invalidate()
            self._goal_generation += 1
            generation = self._goal_generation
            self._nav_execution_enabled = False
            self._nav_enable_on_accept = False
            if self.pub_cmd is not None:
                zero = Twist()
                zero.linear.x = 0.0
                zero.linear.y = 0.0
                zero.angular.z = 0.0
                self.pub_cmd.publish(zero)
            if self._goal_handle is not None:
                try:
                    self._goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self._goal_handle = None
            self.goal = None
            self.planned_path = []
            self._local_planned_path = []
            self._global_planned_path = []
            self.nav_status = "cancelled"
            self._nav_failure_reason = None
            self.mode = "idle"
            self._trajectory_target = None
            self._trajectory_step = ""
            self._trajectory_step_count = 0
            self._trajectory_step_error = None
            self._reset_route_watchdog()
        # Clearpath's ROS 2 Trajectory server never checks cancel/preempt
        # (the ROS 1 path that called spot_wrapper.stop() is commented out).
        # A zero cmd_vel preempts the SDK trajectory immediately. Also enqueue
        # `/stop` as a backstop, but never wait for that service round trip here:
        # drive() calls this inline before publishing the operator's command.
        if self.traj_client is not None:
            self._call_trigger_async("stop")
        return generation

    def stop_for_exit(self) -> None:
        """Flush a synchronous SDK stop before the ROS executor is torn down."""
        for _ in range(3):
            try:
                self.cancel_goal()
                self.drive(0.0, 0.0)
            except Exception:
                pass
            time.sleep(0.05)
        if self.traj_client is not None:
            self._call_trigger("stop")

    # ------------------------------------------------------------- uploads


async def run_robot(bridge: HardwareBridge, ws_url: str) -> None:
    """Connect, announce, then pump state until the link drops. Repeat.

    Protocol rule 2: reconnect with backoff and re-send `hello` every time.
    """
    await run_adapter_session(bridge, ws_url, connect=websockets.connect)


def load_config(path: str | None) -> dict:
    return load_yaml_profile(path, DEFAULTS)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument(
        "--robot-id",
        required=True,
        help="Stable identity, used as the key everywhere (rule 5)",
    )
    ap.add_argument(
        "--config", default="", help="YAML of topics/frames/rates for this robot type"
    )
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()

    cfg = load_config(args.config or None)
    ws_url = f"ws://{args.host}:{args.port}/adapter"
    http_url = f"http://{args.host}:{args.port}"

    rclpy.init()
    node = rclpy.create_node(f"swarmdeck_adapter_{args.robot_id}")
    bridge = HardwareBridge(node, args.robot_id, cfg, http_url)

    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    # SIGTERM, not just Ctrl-C. `docker stop`, a Compose recreate and a systemd
    # restart all send SIGTERM, whose DEFAULT action kills the interpreter
    # outright: the `finally` below never runs, nothing zeroes the driver, and
    # the robot keeps executing its last velocity with every deadman in this
    # process now gone. Stop first, then unwind through the normal path.
    def _on_signal(_signum: int, _frame: Any) -> None:
        bridge.stop_for_exit()
        raise KeyboardInterrupt

    for _sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(_sig, _on_signal)

    try:
        asyncio.run(run_robot(bridge, ws_url))
    except KeyboardInterrupt:
        pass
    finally:
        try:
            bridge.stop_for_exit()
        except Exception:
            pass
        # Shut the context down first so `rclpy.spin` returns, then join it.
        # Tearing the node down under a still-spinning executor aborts in C++
        # ("terminate called without an active exception", exit 133), which
        # turns every ordinary restart into a crash and makes it impossible to
        # tell from the outside whether the stop above was flushed.
        try:
            rclpy.shutdown()
        except Exception:
            pass
        spin.join(timeout=2.0)


if __name__ == "__main__":
    main()
