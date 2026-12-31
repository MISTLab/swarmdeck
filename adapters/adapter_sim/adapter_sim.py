#!/usr/bin/env python3
"""Simulation adapter: ROS 2 fleet -> SwarmDeck adapter protocol.

One process bridges every simulated robot. This is the ONLY place in the
simulation path that knows about both ROS and the SwarmDeck protocol — the
backend stays ROS-free.

    ros2 run swarmdeck_sim adapter_sim --robots 4
"""

from __future__ import annotations

import argparse
from collections import OrderedDict
import asyncio
import importlib
import json
import math
import os
import sys
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path

import rclpy
import websockets
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

# Keep perception reusable by real adapters without packaging it into ROS.
REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from adapters.perception.depth_projection import point_for_depth_image
from adapters.perception.object_detector import ObjectDetector, track_ids
from adapters.runtime import (
    AdapterDetectionMixin,
    AdapterGoalOwnershipMixin,
    AdapterHelloMixin,
    AdapterLinkMixin,
    AdapterPixelProjectionMixin,
    AdapterSensorMixin,
    AdapterTelemetryMixin,
    TRANSPORT_DEFAULTS,
    deep_merge,
    goal_lock_if_free,
    stamp_seconds,
    yaw_of,
)
from adapters.session import run_adapter_session
from adapters.exploration_telemetry import emit_event
from adapters.comms_recovery import (
    CommsRecoveryMachine,
    HoldForLink,
    HoldForTransfer,
    NavigateToPose,
    ResumeExplore,
    ReturnHome,
)
from adapters.mesh_transport import (
    COMMS_MODE_TOPIC,
    CONNECTIVITY_TOPIC,
    PeerTransport,
    REPLICATION_STATUS_TOPIC_TEMPLATE,
    reject_json_constant,
    validate_new_snapshot,
)
from adapters.network_quality import mesh_network_quality
from adapters.exploration import is_physical_no_progress_failure
from adapters.navigation_result import (
    is_recoverable_controller_failure,
    navigation_failure_reason,
)
from adapters.cbf_avoidance import (
    GroundCbfConfig,
    GroundCbfFilter,
    StaticGridBarrier,
    apply_ground_cbf,
    body_twist_to_world_velocity,
)
from adapters.peer_separation import (
    DEFAULT_BRAKE_DECEL_MPS2,
    DEFAULT_CLOSE_SETTLE_S,
    DEFAULT_GAP_MARGIN_M,
    PeerSeparationMonitor,
    is_priority_wait,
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
from adapters.route_progress import bridge_route_watchdog, route_progress_tick
from adapters.tilt_guard import AttitudeSample, bridge_tilt_guard, roll_pitch_of
from adapters.tilt_retreat import (
    PoseSample,
    RetreatCommand,
    RetreatEnd,
    TiltRetreat,
    is_ground_platform,
    is_recoverable_tilt_limit,
    is_recoverable_tilt_rising,
)

from sim_cslam import (
    SLAM_GRAPHS,
    on_slam_graph as _on_slam_graph,
    slam_graph_payload,
)

# The platform table, imported from the spawner rather than restated here.
#
# This adapter has to know its own footprint (it reports it at `hello`, and the
# GUI draws robots at that size). That is a fact about the model the simulator
# was handed, and a second copy of it would be wrong the first time a chassis
# changed — the same argument session.launch.py already makes by importing
# lidar_spec from here instead of re-reading the YAML.
sys.path.insert(0, str(REPO / "swarmdeck_ros" / "src" / "swarmdeck_sim" / "scenario"))
from spawn_fleet import (  # noqa: E402
    DEFAULT_ROBOT_PROFILE,
    MAX_FLEET_ROBOTS,
    ROBOT_PROFILES,
    is_aerial,
    robot_spec,
    robot_types,
)

# Depth acceptance band for placing a detection on the map, metres. The same
# figures the hardware adapters default to (`perception.depth_min_m` /
# `depth_max_m`): below the near limit the depth camera sees the robot's own
# body, and beyond the far one a box a few pixels wide covers metres of room.
DEPTH_MIN_M = 0.15
DEPTH_MAX_M = 8.0
# How far apart the colour frame and the depth frame may be stamped before the
# pair is refused, seconds. Both come from one `rgbd_camera` at one rate, so
# this is not a synchronisation tolerance — it is what stops a frozen depth
# stream projecting a live detection onto stale geometry.
DEPTH_MAX_AGE_S = 0.35


def detection_period_s(config_rates: dict, environ: dict | None = None) -> float:
    """Choose the detector interval, honoring an explicit simulation override.

    Camera delivery keeps its configured rate. On CPU-only simulation hosts,
    inference can be slower than the camera, so Compose's detection interval
    must be able to cap detector calls independently.
    """
    env = os.environ if environ is None else environ
    override = env.get("SWARMDECK_DETECTION_PERIOD_S")
    configured = config_rates.get("camera_period_s")
    if override is not None:
        period = float(override)
    elif configured is not None:
        period = float(configured)
    else:
        period = 1.0
    return max(0.05, period)


def detection_schedule_epoch(
    now_s: float, period_s: float, slot: int, fleet_size: int
) -> float:
    """Stagger each robot's first inference across one fleet-wide period."""
    size = max(1, fleet_size)
    phase = min(max(0, slot), size - 1) / size
    return now_s - period_s * (1.0 - phase)


class FairInferenceGate:
    """Nonblocking FIFO gate for one simulator process's detector.

    Camera workers must not wait behind inference. A contending bridge records
    one waiter and retries on its next camera tick; a successful caller keeps
    the gate until its inference completes. Waiters that stop retrying are
    dropped after ``stale_after_s`` so a disconnected camera cannot stall the
    rest of the fleet.
    """

    def __init__(self, stale_after_s: float = 10.0):
        self.stale_after_s = max(0.1, float(stale_after_s))
        self._mutex = threading.Lock()
        self._owner: str | None = None
        self._waiters: OrderedDict[str, float] = OrderedDict()

    def _drop_stale(self, now: float) -> None:
        stale = [
            robot_id
            for robot_id, last_seen in self._waiters.items()
            if now - last_seen > self.stale_after_s
        ]
        for robot_id in stale:
            self._waiters.pop(robot_id, None)

    def try_acquire(self, robot_id: str, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else float(now)
        robot_id = str(robot_id)
        with self._mutex:
            self._drop_stale(now)
            if self._owner is not None:
                if self._owner != robot_id:
                    self._waiters[robot_id] = now
                return False
            if self._waiters:
                if next(iter(self._waiters)) != robot_id:
                    self._waiters[robot_id] = now
                    return False
                self._waiters.pop(robot_id, None)
            self._owner = robot_id
            return True

    def release(self, robot_id: str) -> None:
        with self._mutex:
            if self._owner != str(robot_id):
                raise RuntimeError("simulator inference gate released by non-owner")
            self._owner = None

    def cancel(self, robot_id: str) -> None:
        """Remove an inactive camera from the wait queue."""
        with self._mutex:
            self._waiters.pop(str(robot_id), None)


# Camera goals without a detector. The simulator renders depth only for a
# subscriber, so the depth subscriptions exist only while an operator has
# camera goal mode armed on this robot (or a click is being projected), and at
# most this long after the last arm, so a lost disarm cannot leave them open.
# Seconds of wall time.
PIXEL_PROJECTION_IDLE_S = 60.0
# How long a click waits for the first fresh depth frame, seconds. A first
# subscription in the process took 2.5 s to deliver on tuf (DDS discovery).
PIXEL_PROJECTION_WAIT_S = 3.0


def resolve_sim_robot_count(
    cli_robots: int | None,
    env_robots: str = "",
    config_count: int | None = None,
    default: int = 4,
) -> int:
    """How many simulated robots this process should bridge.

    Dashboard ``robot_count`` is a hardware-session setting (tars/botman/aslan)
    and must not inflate a 2-robot Gazebo fleet. Prefer the CLI, then
    ``SWARMDECK_ROBOT_COUNT``, then the YAML that spawned the world.
    """
    if cli_robots is not None:
        count = int(cli_robots)
    else:
        env = (env_robots or "").strip()
        if env:
            count = int(env)
        elif config_count is not None:
            count = int(config_count)
        else:
            count = int(default)
    return max(1, min(count, MAX_FLEET_ROBOTS))


def camera_point_to_map(
    point, pose: dict[str, float], camera_x: float, camera_z: float
) -> dict[str, float] | None:
    """Place one camera-frame XYZ sample in the robot's map frame.

    Two rigid steps, composed here rather than looked up through tf2, for the
    same reason `map_pose()` composes its own chain: this adapter is reading a
    tree we built. The camera mount comes from the ROBOT_PROFILES entry that
    generated the model's SDF, so the geometry used here and the geometry
    Gazebo rendered from cannot drift apart the way a hand-copied extrinsic
    would. On a real robot both steps are a tf2 lookup instead — see
    adapter_ros2._depth_map_position, and the warning in its map_pose().

    1. Optical -> base_link. `point_for_depth_image` returns the ROS camera
       optical convention (x right, y down, z forward along the boresight); the
       robot's own frame is x forward, y left, z up, and the camera is bolted to
       it looking straight ahead from `(camera_x, 0, camera_z)`.
    2. base_link -> map, by the robot's SE(2) pose.

    Height is then dropped, because the protocol's `map_position` is a point on
    a 2D map. It is deliberately not used to filter: a duck on a table is still
    a duck at that (x, y), and this is not the place to decide what a detection
    is allowed to be sitting on.
    """
    try:
        right, down, forward = (float(value) for value in point)
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(value) for value in (right, down, forward)):
        return None

    base_x = camera_x + forward
    base_y = -right
    cos_yaw, sin_yaw = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    return {
        "x": round(pose["x"] + base_x * cos_yaw - base_y * sin_yaw, 3),
        "y": round(pose["y"] + base_x * sin_yaw + base_y * cos_yaw, 3),
    }


# How near a published no-go centre must be to the zone recorded for this
# trip to be that zone: the same centre through the same transform, metres.
OWN_ZONE_MATCH_M = 0.01

# Cancelled FollowPath handles of one goal generation whose results are
# awaited (RobotBridge._retire_route_handle). Each needs a watchdog failure
# and a replacement route, so a handful covers any realistic backlog.
MAX_RETIRED_ROUTE_HANDLES = 8

# ------------------------------------------------------- Nav2 bringup recovery
#
# Simulation launches the bounded, state-aware navigation_startup owner, not
# Nav2's lifecycle manager. Recovery must reach that same owner: a manager
# service request here would never answer. It confirms actual lifecycle state
# before every transition, preserving nodes already active after a lost reply.

# Long enough that a healthy stack finishes its own bringup untouched — measured
# at 8-12 s from process start on this machine — with margin for a loaded one.
NAV_READY_GRACE_S = 30.0
# A re-bringup that did not take is nearly always a node still starting, so
# leave real time between attempts rather than hammering the service.
NAV_RECOVER_INTERVAL_S = 30.0
# The owner has a 60 s shared bringup deadline; allow its initial startup to
# finish before a queued recovery, plus the recovery's own bounded attempt.
NAV_RECOVER_TIMEOUT_S = 125.0
# Per-service discovery wait inside a bounded recovery: short, so one absent
# service cannot consume the whole shared deadline.
LIFECYCLE_SERVICE_TIMEOUT_S = 2.0


def _srv_type(module: str, name: str):
    try:
        return getattr(importlib.import_module(module), name)
    except (ImportError, AttributeError):
        return None


class RobotBridge(
    AdapterHelloMixin,
    AdapterDetectionMixin,
    AdapterGoalOwnershipMixin,
    AdapterLinkMixin,
    AdapterPixelProjectionMixin,
    AdapterSensorMixin,
    AdapterTelemetryMixin,
):
    """Per-robot ROS subscriptions and command publisher."""

    adapter_name = "adapter_sim/0.1.0"
    coordinate_frame = "local"
    # The simulated ground platforms: Nav2's speed limit
    # (swarmdeck_nav/config/nav2_params_v2.yaml desired_linear_vel) and a deceleration
    # under its velocity smoother's 2.5 m/s². Declared as qualified: without
    # that the fence halves both, which held every robot to 0.3 m/s.
    LOCAL_FENCE_LIMITS = {
        "max_speed_mps": 1.5,
        "deceleration_mps2": 1.5,
        "latency_s": 0.2,
        "qualified": True,
    }
    # Every failed goal's terrain trip is recorded here, from the pose
    # captured at the failure; exploration does not record it again.
    records_tilt_trips = True
    _TRACK_IDS = staticmethod(track_ids)

    def __init__(
        self,
        node: Node,
        robot_id: str,
        http_url: str,
        platform: str | None = None,
        *,
        exploration_config: dict | None = None,
        planning_config: dict | None = None,
        tilt_limit_deg: float | None = None,
        tilt_terminal_deg: float | None = None,
        fleet_half_lengths_m: dict | None = None,
        fleet_aerial_ids: frozenset | None = None,
        fleet_robot_ids: tuple[str, ...] = (),
    ) -> None:
        self.node = node
        self.id = robot_id
        # This robot's peer channels travel the mesh relay's directional
        # topics (adapters/mesh_transport.py).
        self.peer_transport = PeerTransport(
            node, robot_id, fleet_robot_ids or (robot_id,), mesh=True
        )
        # (snapshot, wall time received) of the newest mesh connectivity
        # snapshot: the robot's network state is its mesh route to the base
        # station (_network_quality), not a ping.
        self._mesh_connectivity: tuple[dict, float] | None = None
        self._comms_perfect_debug: bool = False
        self._comms_mode_published: bool | None = None
        self._comms_recovery = CommsRecoveryMachine()
        self._comms_recovery_generation: int | None = None
        self._comms_recovery_dispatching: bool = False
        self._telemetry_sent_since_reconnect: bool = False
        self._replication_status: dict | None = None
        node.create_subscription(
            String, CONNECTIVITY_TOPIC, self._on_mesh_connectivity, 1
        )
        latched_qos = self._latched_qos()
        self._comms_mode_pub = node.create_publisher(
            String, COMMS_MODE_TOPIC, latched_qos
        )
        node.create_subscription(
            String,
            REPLICATION_STATUS_TOPIC_TEMPLATE.format(robot_id=robot_id),
            self._on_replication_status,
            latched_qos,
        )
        self.navigation_frame = f"{robot_id}/odom"
        self.http_url = http_url
        self.t0 = time.monotonic()
        # What this robot IS. `footprint_radius` is not decoration: the GUI draws
        # the robot at that size and the operator judges clearances by it, so a
        # 1.02 m Bunker reporting the old hardcoded 0.3 m would be drawn at less
        # than half its width.
        self.platform = platform or DEFAULT_ROBOT_PROFILE
        spec = robot_spec(self.platform)
        self.cfg = deep_merge(
            TRANSPORT_DEFAULTS,
            {
                "robot_type": spec.robot_type,
                "ros_distro": "jazzy",
                "footprint_radius": round(spec.footprint_radius, 3),
                "footprint": json.loads(spec.footprint),
                "network_iface": "mesh",
                "exploration": exploration_config or {},
                "planning": planning_config or {},
            },
        )
        if tilt_limit_deg is not None:
            # This platform's tilt guard limit; see sim_tilt_limit_deg().
            self.cfg["tilt_limit_deg"] = tilt_limit_deg
        if tilt_terminal_deg is not None:
            self.cfg["tilt_terminal_deg"] = tilt_terminal_deg
        self.robot_type = self.cfg["robot_type"]
        self.footprint_radius = self.cfg["footprint_radius"]
        # Where this platform's RGBD camera is bolted, from the same table the
        # SDF was rendered from. Turning a duck detection into a map marker is
        # the only thing that reads it. See camera_point_to_map().
        self.camera_x = spec.camera_x
        self.camera_z = spec.camera_z
        # base_link above the floor, so a camera click can tell a floor hit
        # from a wall (see `_depth_hit`).
        self.base_height = spec.base_height
        self.battery = None

        self._odom_to_base: dict[str, float] | None = None
        # Roll and pitch of the same TF, for the tilt guard.
        self._odom_roll_pitch: tuple[float, float] | None = None
        self._odom_topic_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self._warned_no_tf_base = False
        self.goal: dict | None = None
        self.planned_path: list[dict[str, float]] = []
        self.nav_status = "idle"
        self._nav_failure_reason: str | None = None
        self.mode = "idle"
        self._camera_frame: Image | None = None
        self._camera_dirty = False
        self._camera_encoding_warned = False
        # The depth half of the same sensor, plus its intrinsics. Kept as the
        # newest message rather than queued: detection runs off the colour frame
        # and only ever wants the depth taken with it.
        self._camera_depth: Image | None = None
        self._camera_info: CameraInfo | None = None
        self._last_depth_warning_at = 0.0
        # The simulation runs without a detector unless `sim-up --detector`
        # started one and set its URL; nothing then posts frames anywhere.
        self._detector = (
            ObjectDetector() if os.environ.get("SWARMDECK_DETECTOR_URL") else None
        )
        self._detection_enabled = True
        self._detection_period_s = detection_period_s(self.cfg.get("rates") or {})
        self._last_detection_at = 0.0
        self._detections: list[dict] | None = None
        self._goal_handle = None
        self._goal_generation = 0
        # Never hold _goal_lock while waiting on anything the ROS spin thread
        # must process (service replies, action futures): that thread's
        # callbacks take this lock too. See adapters/protocol/README.md.
        self._goal_lock = threading.RLock()
        self._nav_execution_enabled = False
        self._last_link_at = 0.0
        self._pending_drive = None
        # Lost action monitoring latches off automatic reverse recovery.
        # Its goal generation also fences controller-class exploration retries,
        # but does not change physical no-progress recovery.
        self._nav_quiet_unknown = False
        self._nav_quiet_unknown_generation = None
        # (generation, handle) of every FollowPath goal a watchdog cancelled
        # (route progress, tilt guard, peer yield) whose result has not come
        # back. A late CANCELED result must not overwrite the failure recorded
        # for it, nor that of a later route of the same generation.
        self._retired_route_handles: list[tuple[int, object]] = []
        self._last_drive_at = 0.0
        # Tilt retreat: breadcrumbs of the driven track, and backing out along
        # them after a recoverable tilt failure. Ground robots only; see
        # adapters/tilt_retreat.py. The guard is built here, before the TF
        # callback that records crumbs can race the watchdog to build it.
        self._tilt_retreat = TiltRetreat() if is_ground_platform(spec) else None
        bridge_tilt_guard(self)
        # Stops a route predicted to meet a peer; see peer_separation_watchdog.
        self._peer_separation = peer_separation_monitor(
            spec,
            fleet_half_lengths_m,
            exploration_config,
            robot_id,
            aerial_peer_ids=fleet_aerial_ids,
        )
        # Phase 3: reciprocal shifted-point CBF-QP multi-robot collision avoidance.
        self.cbf_radius_m = max(
            0.35, float(getattr(spec, "footprint_radius", 0.48) or 0.48)
        )
        self._world_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_cbf_result = None
        if is_ground_platform(spec):
            self._ground_cbf: GroundCbfFilter | None = GroundCbfFilter(
                GroundCbfConfig(
                    ego_radius_m=self.cbf_radius_m,
                    max_linear_mps=float(self.LOCAL_FENCE_LIMITS["max_speed_mps"]),
                )
            )
            self._cbf_static_grid: StaticGridBarrier | None = StaticGridBarrier()
            node.create_subscription(
                OccupancyGrid,
                f"/{robot_id}/mgg/local_planner/traversability",
                self._on_traversability_grid,
                self._latched_qos(),
            )
        else:
            self._ground_cbf = None
            self._cbf_static_grid = None
        # Nav2 bringup recovery — see NAV_READY_GRACE_S.
        self._nav_down_since = 0.0
        self._nav_recovered_at = 0.0
        self._service_clients: dict = {}

        node.create_subscription(Odometry, f"/{robot_id}/odom", self._on_odom, 10)
        # Depth chosen for the executor, not the publisher. TF arrives at 10 Hz,
        # but this node does the cloud work in the same executor, so under load
        # the callback is starved and a shallow queue silently drops the samples
        # a pose lookup then cannot find. Measured with a depth of 20: lookups
        # reaching 100 to 500 ms past the stamp they asked for, and the rotated
        # copy in the merged map tracked how far they reached.
        node.create_subscription(TFMessage, f"/{robot_id}/tf", self._on_tf, 200)

        node.create_subscription(NavPath, f"/{robot_id}/plan", self._on_plan, 10)
        # The independent media process subscribes to RGB for dashboard video.
        # Only perception needs these three streams in the adapter itself.
        # Camera goals need the depth pair too: permanently with a detector,
        # otherwise only while armed (see PIXEL_PROJECTION_IDLE_S).
        self._depth_subscriptions: list = []
        self._pixel_projection_until = 0.0
        # Clicks being projected. The UI disarms as the click ends goal mode,
        # so the disarm can overtake the click it followed.
        self._pixel_projections_in_flight = 0
        self._pixel_projection_lock = threading.Lock()
        if self._detector is not None:
            node.create_subscription(
                Image,
                f"/{robot_id}/camera/image",
                self._on_camera,
                qos_profile_sensor_data,
            )
            self._subscribe_depth()
        else:
            self._depth_timer = node.create_timer(
                0.1, self._reconcile_depth_subscriptions
            )

        self.path_client = ActionClient(node, FollowPath, f"/{robot_id}/follow_path")
        from adapters.controller_goal_evidence import make_controller_goal_evidence

        self._controller_goal_evidence = make_controller_goal_evidence(node, robot_id)
        self.pub_cmd = node.create_publisher(Twist, f"/{robot_id}/cmd_vel", 10)
        node.create_subscription(
            Twist, f"/{robot_id}/cmd_vel_adapter", self._on_nav_cmd_vel, 10
        )
        from adapters.exploration import configure_exploration
        from adapters.objective_planning import configure_objective_planning

        configure_exploration(self)
        configure_objective_planning(self)
        # Keep the teleop deadman and link watchdog independent of the
        # websocket state loop, using the same 20 Hz ROS watchdog as hardware.
        self._watchdog_timer = node.create_timer(0.05, self._watchdogs)

    @staticmethod
    def _latched_qos():
        try:
            from rclpy.qos import (
                QoSDurabilityPolicy,
                QoSHistoryPolicy,
                QoSProfile,
                QoSReliabilityPolicy,
            )

            return QoSProfile(
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            )
        except Exception:
            return 1

    def _on_mesh_connectivity(self, msg) -> None:
        """Adopt a newer version 1 snapshot. A malformed one, an older epoch
        or a tick that does not advance is ignored, so the snapshot in force
        ages out instead of being refreshed."""
        current = self._mesh_connectivity
        try:
            snapshot = json.loads(msg.data, parse_constant=reject_json_constant)
            if not validate_new_snapshot(snapshot, current[0] if current else None):
                return
        except (TypeError, ValueError):
            return
        self._mesh_connectivity = (snapshot, time.monotonic())

    def _on_replication_status(self, msg) -> None:
        try:
            payload = json.loads(msg.data, parse_constant=reject_json_constant)
        except (TypeError, ValueError):
            return
        if isinstance(payload, dict):
            self._replication_status = payload

    def _publish_comms_mode(self, perfect: bool) -> None:
        if getattr(self, "_comms_mode_published", None) is perfect:
            return
        self._comms_mode_published = perfect
        pub = getattr(self, "_comms_mode_pub", None)
        if pub is None:
            return
        try:
            pub.publish(String(data=json.dumps({"perfect_comms": perfect})))
        except Exception:
            pass

    def apply_comms_settings(self, settings: dict) -> None:
        if not isinstance(settings, dict):
            return
        current_perfect = getattr(self, "_comms_perfect_debug", False)
        perfect = (
            bool(settings["comms_perfect_debug"])
            if "comms_perfect_debug" in settings
            else current_perfect
        )
        self._comms_perfect_debug = perfect
        self._publish_comms_mode(perfect)
        explore_s = settings.get("comms_disconnect_explore_s")
        wait_s = settings.get("comms_reconnect_wait_s")
        try:
            explore_val = float(explore_s) if explore_s is not None else None
        except (TypeError, ValueError):
            explore_val = None
        try:
            wait_val = float(wait_s) if wait_s is not None else None
        except (TypeError, ValueError):
            wait_val = None
        recovery = getattr(self, "_comms_recovery", None)
        if recovery is None:
            return
        actions = recovery.configure(
            disconnect_explore_s=explore_val,
            reconnect_wait_s=wait_val,
            perfect_comms=perfect,
        )
        if actions:
            self._execute_comms_recovery_actions(actions)

    def ground_station_connected(self) -> bool:
        cfg = getattr(self, "cfg", None) or {}
        if cfg.get("network_iface") != "mesh" or getattr(
            self, "_comms_perfect_debug", False
        ):
            return True
        if getattr(self, "_mesh_connectivity", None) is None:
            return True
        return bool(self._network_quality("mesh").get("connected_to_base"))

    def note_ground_telemetry_sent(self) -> None:
        self._telemetry_sent_since_reconnect = True

    def _data_synced(self) -> bool:
        if not getattr(self, "_telemetry_sent_since_reconnect", False):
            return False
        if getattr(self, "_pending_detection_batches", 0) > 0:
            return False
        rep = getattr(self, "_replication_status", None)
        if isinstance(rep, dict):
            try:
                if int(rep.get("replicated_revision", 0)) < int(rep.get("revision", 0)):
                    return False
            except (TypeError, ValueError):
                pass
        return True

    def _comms_clock(self) -> float:
        sim_s = ros_clock_seconds(self.node)
        if sim_s is not None and sim_s > 0.0:
            return sim_s
        return time.monotonic()

    def comms_recovery_status(self) -> dict | None:
        recovery = getattr(self, "_comms_recovery", None)
        if recovery is None:
            return None
        return recovery.status(self._comms_clock())

    def _comms_recovery_can_act(self) -> bool:
        return True

    def note_operator_command(self, kind=None, starts_exploring=False) -> None:
        recovery = getattr(self, "_comms_recovery", None)
        if recovery is not None:
            recovery.cancel_for_operator()
        self._comms_recovery_generation = None

    def _comms_recovery_nav_status(self) -> str:
        if getattr(self, "_comms_recovery_dispatching", False):
            return "active"
        gen = getattr(self, "_comms_recovery_generation", None)
        if gen is None:
            return "idle"
        if gen != self._goal_generation:
            recovery = getattr(self, "_comms_recovery", None)
            if recovery is not None:
                recovery.cancel_for_operator()
            self._comms_recovery_generation = None
            return "idle"
        planner = getattr(self, "objective_planner", None)
        if getattr(planner, "_planning_generation", None) == gen:
            return "active"
        return self.nav_status

    def comms_recovery_tick(self) -> None:
        recovery = getattr(self, "_comms_recovery", None)
        cfg = getattr(self, "cfg", None) or {}
        if recovery is None or cfg.get("network_iface") != "mesh":
            return
        can_act = self._comms_recovery_can_act()
        exploration = getattr(self, "exploration", None)
        exploring = bool(exploration is not None and exploration.active)
        pose = self.map_pose()
        if isinstance(pose, dict):
            pose = {**pose, "frame_id": self.navigation_frame.lstrip("/")}
        is_idle = (
            (not exploring)
            and (self.nav_status != "active")
            and (self.mode not in ("teleop", "recover", "estop"))
        )
        actions = recovery.tick(
            self._comms_clock(),
            connected=self.ground_station_connected(),
            exploring=exploring,
            pose=pose,
            nav_status=self._comms_recovery_nav_status(),
            data_synced=self._data_synced(),
            can_record_pose=can_act,
            can_act=can_act,
            is_idle=is_idle,
        )
        if actions:
            self._execute_comms_recovery_actions(actions)

    def _dispatch_comms_objective(self, objective: str, goal: dict | None) -> None:
        planner = getattr(self, "objective_planner", None)
        exploration = getattr(self, "exploration", None)
        if planner is None:
            return
        with self._goal_lock:
            if exploration is not None and exploration.active:
                exploration.stop(cancel_navigation=False)
            claim = planner.claim_objective(objective, goal)
            self._comms_recovery_generation = claim.generation
            self._comms_recovery_dispatching = True

        def run():
            try:
                planner.execute_claimed(claim)
            except Exception as exc:
                self.node.get_logger().warn(
                    f"[{self.id}] comms recovery {objective} failed: {exc}"
                )
            finally:
                self._comms_recovery_dispatching = False

        threading.Thread(target=run, daemon=True).start()

    def _execute_comms_recovery_actions(self, actions) -> None:
        exploration = getattr(self, "exploration", None)
        for action in actions:
            if isinstance(action, NavigateToPose):
                self.node.get_logger().info(
                    f"[{self.id}] comms recovery: returning to last connected point "
                    f"({action.pose['x']:.1f}, {action.pose['y']:.1f})"
                )
                self._dispatch_comms_objective("navigate", action.pose)
            elif isinstance(action, ReturnHome):
                self.node.get_logger().info(
                    f"[{self.id}] comms recovery: returning home until reconnected"
                )
                self._dispatch_comms_objective("return_home", None)
            elif isinstance(action, HoldForLink):
                self.node.get_logger().info(
                    f"[{self.id}] comms recovery: waiting at last connected point for link"
                )
                with self._goal_lock:
                    if exploration is not None and exploration.active:
                        exploration.stop(cancel_navigation=False)
                    self._comms_recovery_generation = None
                self.cancel_goal()
            elif isinstance(action, HoldForTransfer):
                self.node.get_logger().info(
                    f"[{self.id}] comms recovery: reconnected, transferring buffered data"
                )
                with self._goal_lock:
                    if exploration is not None and exploration.active:
                        exploration.stop(cancel_navigation=False)
                    self._comms_recovery_generation = None
                    self._telemetry_sent_since_reconnect = False
                self.cancel_goal()
            elif isinstance(action, ResumeExplore):
                self.node.get_logger().info(
                    f"[{self.id}] comms recovery: data synced, resuming exploration"
                )
                self._comms_recovery_generation = None
                if exploration is not None and not exploration.active:
                    with self._goal_lock:
                        refusal = getattr(self, "exploration_refusal", None)
                        reason = refusal() if callable(refusal) else None
                        if reason is not None:
                            self.node.get_logger().warn(
                                f"[{self.id}] comms recovery resume refused: {reason}"
                            )
                        else:
                            err = exploration.start()
                            if isinstance(err, str):
                                self.node.get_logger().warn(
                                    f"[{self.id}] comms recovery explore start failed: {err}"
                                )

    def _network_quality(self, iface: str):
        if iface != "mesh":
            return super()._network_quality(iface)
        snapshot, received_wall_s = self._mesh_connectivity or (None, None)
        return mesh_network_quality(
            snapshot,
            self.id,
            self.node.get_clock().now().nanoseconds / 1e9,
            time.monotonic(),
            received_wall_s,
            perfect_override=getattr(self, "_comms_perfect_debug", False),
        )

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
        """Current world/odom-frame linear velocity (vx, vy, vz) in m/s."""
        return getattr(self, "_world_velocity", (0.0, 0.0, 0.0))

    def is_cooperative_autonomy(self) -> bool:
        """True while autonomously executing a route (shares 50/50 CBF responsibility)."""
        return bool(
            getattr(self, "_nav_execution_enabled", False)
            and getattr(self, "nav_status", None) == "active"
        )

    def _on_odom(self, msg: Odometry) -> None:
        """Wheel odometry — a FALLBACK only. See map_pose() for why."""
        p = msg.pose.pose
        yaw = yaw_of(p.orientation)
        self._odom_topic_pose = {
            "x": p.position.x,
            "y": p.position.y,
            "z": p.position.z,
            "yaw": yaw,
        }
        try:
            lin = msg.twist.twist.linear
            self._world_velocity = body_twist_to_world_velocity(
                yaw, float(lin.x), float(lin.y), float(lin.z)
            )
        except Exception:
            pass
        # The measured speed, for the local motion fence.
        speed = odometry_speed(msg)
        if speed is not None:
            self._local_speed = newer_sample(
                getattr(self, "_local_speed", None),
                (speed,),
                stamp_seconds(getattr(msg, "header", None)),
                ros_clock_seconds(self.node),
                time.monotonic(),
            )

    def _on_tf(self, msg: TFMessage) -> None:
        """Track only the continuous odometry-to-base transform."""
        odom_frame = f"{self.id}/odom"
        base_frame = f"{self.id}/base_link"
        for stamped in msg.transforms:
            if (
                stamped.header.frame_id != odom_frame
                or stamped.child_frame_id != base_frame
            ):
                continue
            t = stamped.transform
            self._odom_to_base = {
                "x": t.translation.x,
                "y": t.translation.y,
                "z": t.translation.z,
                "yaw": yaw_of(t.rotation),
            }
            # Timed from its stamp, for the local motion fence.
            self._local_pose = newer_sample(
                getattr(self, "_local_pose", None),
                (t.translation.x, t.translation.y),
                stamp_seconds(stamped.header),
                ros_clock_seconds(self.node),
                time.monotonic(),
            )
            # Kept apart from the pose, which robot_state reports as it is.
            self._odom_roll_pitch = roll_pitch_of(t.rotation)
            sample = PoseSample(
                t.translation.x,
                t.translation.y,
                self._odom_to_base["yaw"],
                AttitudeSample(0.0, 0.0, *self._odom_roll_pitch).tilt,
                time.monotonic(),
            )
            # The same TF as one immutable, timestamped sample, for the tilt
            # retreat: never a pose from one message and an attitude from
            # another, never stale unnoticed. The retreat publishes it
            # (latest_sample) in one step with its continuity check.
            retreat = getattr(self, "_tilt_retreat", None)
            if retreat is not None:
                retreat.record(sample, bridge_tilt_guard(self).limit)

    def map_pose(self) -> dict[str, float]:
        pose = self._odom_to_base or self._odom_topic_pose
        if self._odom_to_base is None and not self._warned_no_tf_base:
            self._warned_no_tf_base = True
            self.node.get_logger().warn(
                f"[{self.id}] no {self.id}/odom -> {self.id}/base_link TF; using odometry topic"
            )
        return dict(pose)

    def _on_camera(self, msg: Image) -> None:
        self._camera_frame = msg
        self._camera_received_monotonic = time.monotonic()
        self._camera_dirty = True

    def _on_camera_depth(self, msg: Image) -> None:
        self._camera_depth = msg

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._camera_info = msg

    def _subscribe_depth(self) -> None:
        self._depth_subscriptions = [
            self.node.create_subscription(
                Image,
                f"/{self.id}/camera/depth_image",
                self._on_camera_depth,
                qos_profile_sensor_data,
            ),
            self.node.create_subscription(
                CameraInfo,
                f"/{self.id}/camera/camera_info",
                self._on_camera_info,
                qos_profile_sensor_data,
            ),
        ]

    def _reconcile_depth_subscriptions(self) -> None:
        """Open or close the armed depth pair. Runs on the ROS thread."""
        wanted = (
            self._pixel_projections_in_flight > 0
            or time.monotonic() < self._pixel_projection_until
        )
        if wanted and not self._depth_subscriptions:
            self._subscribe_depth()
        elif not wanted and self._depth_subscriptions:
            for subscription in self._depth_subscriptions:
                self.node.destroy_subscription(subscription)
            self._depth_subscriptions = []
            self._camera_depth = None
            self._camera_info = None

    def arm_pixel_projection(self, armed: bool) -> None:
        """Keep depth ready for camera goals, or release it (`project_pixel_arm`)."""
        self._pixel_projection_until = (
            time.monotonic() + PIXEL_PROJECTION_IDLE_S if armed else 0.0
        )

    def _depth_is_fresh(self) -> bool:
        depth, info = self._camera_depth, self._camera_info
        if depth is None or info is None:
            return False
        now = stamp_seconds(self._clock_header())
        taken = stamp_seconds(getattr(depth, "header", None))
        return now is not None and taken is not None and now - taken <= DEPTH_MAX_AGE_S

    def project_pixel(
        self, u: float, v: float
    ) -> tuple[dict[str, float] | None, str | None]:
        """Project a camera click, first waiting briefly for fresh depth.

        While it is in flight the depth pair stays open (see
        `_reconcile_depth_subscriptions`), so a click that arrives unarmed
        still gets depth, and one that overtakes the UI's disarm does not
        leave depth open for the idle timeout. Runs on a worker thread and
        holds no lock.
        """
        with self._pixel_projection_lock:
            self._pixel_projections_in_flight += 1
        try:
            deadline = time.monotonic() + PIXEL_PROJECTION_WAIT_S
            while not self._depth_is_fresh() and time.monotonic() < deadline:
                time.sleep(0.05)
            if self._camera_depth is None or self._camera_info is None:
                # Nothing arrived yet: the stream is still being brought up.
                return None, "depth_starting"
            return super().project_pixel(u, v)
        finally:
            with self._pixel_projection_lock:
                self._pixel_projections_in_flight -= 1

    def _depth_map_position(
        self, bbox, image_header=None, polygon=None
    ) -> dict[str, float] | None:
        """Where a detection box is in this robot's map frame — or nothing.

        Fail-closed at every step. An absent `map_position` costs a marker on
        the map; an invented one puts a duck where there is none, and the
        operator has no way to tell those two apart. The hardware adapters make
        the same choice — see adapters/adapter_ros2/adapter_ros2.py.
        """
        return self._depth_hit(bbox, image_header, polygon)[0]

    def _depth_hit(
        self, bbox, image_header=None, polygon=None, *, with_height=False
    ) -> tuple[dict[str, float] | None, str | None]:
        """`_depth_map_position`, with the reason when there is no position.

        `with_height` adds the hit's `height` above the robot's floor: the
        camera mount plus base_link's own height, less optical y (down), for a
        robot standing level.
        """
        depth, info = self._camera_depth, self._camera_info
        if depth is None or info is None:
            self._warn_depth("no depth image or intrinsics yet")
            return None, "no_depth"

        # Both streams come off one sensor, so a gap here means one of them has
        # stopped rather than that the two need aligning.
        image_time = stamp_seconds(image_header)
        depth_time = stamp_seconds(getattr(depth, "header", None))
        if (
            image_time is not None
            and depth_time is not None
            and abs(image_time - depth_time) > DEPTH_MAX_AGE_S
        ):
            self._warn_depth(
                f"depth is {abs(image_time - depth_time):.2f}s from the colour frame"
            )
            return None, "stale_depth"

        camera_point = point_for_depth_image(
            depth,
            info,
            bbox,
            polygon=polygon,
            min_range_m=DEPTH_MIN_M,
            max_range_m=DEPTH_MAX_M,
        )
        if camera_point is None:
            return None, "no_depth"
        pose = self.map_pose()
        position = camera_point_to_map(camera_point, pose, self.camera_x, self.camera_z)
        if position is None:
            return None, "no_depth"
        if with_height:
            position["height"] = round(
                self.base_height + self.camera_z - float(camera_point[1]), 3
            )
            self._add_camera_goal(position, pose)
        return position, None

    def _add_camera_goal(self, position: dict, pose: dict[str, float]) -> None:
        """Complete a camera-goal hit from the pose it was projected with.

        Ground robots' camera goals are made on the server from `height`; a
        drone adds its 3D goal here, from this same pose snapshot.
        """

    def _warn_depth(self, reason: str) -> None:
        """Say why detections are not reaching the map, at most every 10 s."""
        now = time.monotonic()
        if now - self._last_depth_warning_at < 10.0:
            return
        self._last_depth_warning_at = now
        self.node.get_logger().warn(
            f"[{self.id}] detections cannot be placed on the map: {reason}"
        )

    def _on_plan(self, msg: NavPath) -> None:
        """Keep a bounded representation of Nav2's latest global plan."""
        poses = msg.poses
        if not poses:
            self.planned_path = []
            return
        stride = max(1, math.ceil(len(poses) / 120))
        sampled = poses[::stride]
        if sampled[-1] is not poses[-1]:
            sampled = [*sampled, poses[-1]]
        self.planned_path = [
            {"x": float(item.pose.position.x), "y": float(item.pose.position.y)}
            for item in sampled
        ]

    # -- protocol side -------------------------------------------------

    def capabilities(self) -> list[str]:
        """Advertise only what this process honours.

        `reset` marks a robot the simulation reset supervisor can restart; the
        dashboard offers Reset only when a robot advertises it. The adapter
        itself never receives a reset command.
        """
        caps = ["navigate", "map", "camera", "estop", "reset"]
        # The reset supervisor quiesces Nav2's FollowPath, which the drone
        # does not have: its reset timed out and left the planner stopped.
        from adapters.wedge_sites import AERIAL_ROBOT_TYPES

        if getattr(self, "robot_type", None) in AERIAL_ROBOT_TYPES:
            caps.remove("reset")
        # Every simulated platform carries the RGBD camera camera goals use.
        if self._pixel_goals_in_planning_frame():
            caps.append("project_pixel")
        if getattr(self, "exploration", None) is not None:
            caps.append("explore")
        if getattr(self, "objective_planner", None) is not None:
            caps.append("plan_objective")
        return caps

    def _cfg_timeout(self, key: str) -> float:
        cfg = getattr(self, "cfg", None) or TRANSPORT_DEFAULTS
        return float(cfg[key])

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
        """Execute every MGG waypoint through Nav2's controller server."""
        if not plan.poses:
            return False
        if expected_generation is not None:
            with self._goal_lock:
                if expected_generation != self._goal_generation:
                    return None
                if not_after is not None and time.monotonic() >= not_after:
                    return None
        if not self.path_client.server_is_ready():
            self.node.get_logger().error(
                f"[{self.id}] Nav2 FollowPath action server is not ready"
            )
            if expected_generation is None:
                self.goal = None
                self.nav_status, self.mode = "failed", "idle"
            return False

        from adapters.exploration import follow_path_goal

        request = follow_path_goal(plan)
        final = plan.poses[-1]
        yaw = math.atan2(
            2.0 * (final.qw * final.qz + final.qx * final.qy),
            1.0 - 2.0 * (final.qy * final.qy + final.qz * final.qz),
        )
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
                self._cancel_nav()
            else:
                # A recovery route is planned from where a retreat ended;
                # one arriving earlier must never share cmd_vel with it.
                self._stop_tilt_retreat("superseded by a new route")
            generation = self._goal_generation
            # A whole route is not a spliced local path: no prefix fence.
            self._local_fence = None
            self._hold_goal_motion()
            from adapters.controller_goal_evidence import record_controller_goal

            try:
                future = self.path_client.send_goal_async(request)
                record_controller_goal(self, request, future, generation)
            except Exception as exc:
                record_controller_goal(self, request, None, generation, error=exc)
                self.node.get_logger().error(
                    f"[{self.id}] path submission failed: {exc}"
                )
                if expected_generation is None:
                    self.nav_status, self.mode = "failed", "idle"
                else:
                    self.goal = None
                    self.planned_path = []
                    self.nav_status, self.mode = "idle", "idle"
                return False
            self.goal = {
                "x": final.x,
                "y": final.y,
                "z": final.z,
                "yaw": yaw,
                "frame_id": plan.frame_id,
            }
            self.planned_path = [{"x": pose.x, "y": pose.y} for pose in plan.poses]
            self._follow_path_display = (generation, plan)
            self._reset_route_watchdog()
            self.nav_status, self.mode = "active", "nav"
            future.add_done_callback(lambda done: self._goal_response(done, generation))
            return generation

    # -- spliced local paths (exploration v2) ------------------------------
    #
    # The local planner extends the executing path every cycle. Each extension
    # is a new FollowPath goal that preempts the running one inside Nav2's
    # controller, so the robot never stops between plans; the relay stays
    # open and the replaced handle retires silently. The local motion fence
    # (adapters/local_motion_fence.py) caps every relayed command so the robot
    # can stop within the committed prefix of the accepted path.

    def _local_path_goal(self, plan):
        """The FollowPath goal for a local path: all of it, for Nav2, which
        may reverse only if MGG marks some of it reverse."""
        from adapters.exploration import follow_path_goal

        return follow_path_goal(plan.plan, reverse=any(plan.reverse))

    def splice_path(self, plan, expected_generation: int) -> int | bool | None:
        """Hand a validated ``LocalPath`` to the controller without stopping.

        Returns the goal generation once the goal is sent (the dispatch the
        splicer may accept on), None when ``expected_generation`` lost
        ownership, and False when nothing was sent. While a path of the same
        session executes behind an open relay, the relay stays open;
        otherwise it opens only when Nav2 accepts. The fence is armed with
        ``plan`` only on acceptance, and never after a Stop, cancel, teleop
        or ``fence_local_motion`` that came first.
        """
        route = plan.plan
        if not route.poses:
            return False
        with self._goal_lock:
            if expected_generation != self._goal_generation:
                return None
        if not self.path_client.server_is_ready():
            self.node.get_logger().error(
                f"[{self.id}] Nav2 FollowPath action server is not ready"
            )
            return False

        request = self._local_path_goal(plan)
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
                self._stop_tilt_retreat("superseded by a new route")
                fence.invalidate()
                self._hold_goal_motion()
            generation = self._goal_generation
            token = getattr(self, "_local_fence_token", 0)
            serial = getattr(self, "_splice_serial", 0) + 1
            self._splice_serial = serial
            from adapters.controller_goal_evidence import record_controller_goal

            try:
                future = self.path_client.send_goal_async(request)
                record_controller_goal(self, request, future, generation, plan)
            except Exception as exc:
                record_controller_goal(self, request, None, generation, plan, error=exc)
                self.node.get_logger().error(
                    f"[{self.id}] local path submission failed: {exc}"
                )
                if not continuous:
                    self.goal = None
                    self.planned_path = []
                    self.nav_status, self.mode = "idle", "idle"
                return False
            if not continuous:
                self._show_route(generation, route)
                self.nav_status, self.mode = "active", "nav"
            self._note_pending_splice(serial)
            future.add_done_callback(
                lambda done: self._splice_response(
                    done, generation, token, serial, plan
                )
            )
            return generation

    def _show_route(self, generation: int, route) -> None:
        final = route.poses[-1]
        self.goal = {
            "x": final.x,
            "y": final.y,
            "z": final.z,
            "yaw": math.atan2(
                2.0 * (final.qw * final.qz + final.qx * final.qy),
                1.0 - 2.0 * (final.qy * final.qy + final.qz * final.qz),
            ),
            "frame_id": route.frame_id,
        }
        self.planned_path = [{"x": pose.x, "y": pose.y} for pose in route.poses]
        self._follow_path_display = (generation, route)

    def _splice_current(self, generation: int, token: int, serial: int) -> bool:
        """Whether a splice sent as ``serial`` may still execute. Caller locks."""
        return (
            generation == self._goal_generation
            and token == getattr(self, "_local_fence_token", 0)
            and serial > getattr(self, "_splice_accepted", 0)
            and self.nav_status == "active"
        )

    def _fail_splice(self, generation: int) -> None:
        """Stop the executing path as well as the failed splice. Caller locks."""
        handle = self._goal_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                self._mark_nav_quiet_unknown(generation)
        self._finish_goal("failed", generation)

    def _note_pending_splice(self, serial: int) -> None:
        """Remember that splice ``serial`` is in flight. Caller locks."""
        pending = set(getattr(self, "_pending_splices", ()))
        pending.add(serial)
        self._pending_splices = pending

    def _splice_result(self, future, generation, handle, serial) -> None:
        """The terminal of a goal ``splice_path`` sent as ``serial``.

        Continuous splices keep the goal generation, so only the current goal
        may end it: a replaced, fenced, failed or late goal settles silently,
        however many replacements followed. Nav2 may also deliver the current
        goal's preempted result before a newer splice's acceptance; that
        result waits until no splice sent after it is pending.
        """
        with self._goal_lock:
            if handle is not self._goal_handle or generation != self._goal_generation:
                # A watchdog may have retired it; its outcome is recorded.
                self._settle_retired_route_handle(handle)
                try:
                    status = future.result().status
                except Exception:
                    self._mark_nav_quiet_unknown(generation)
                    return
                if status not in {
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED,
                }:
                    self._mark_nav_quiet_unknown(generation)
                return
            if any(later > serial for later in getattr(self, "_pending_splices", ())):
                deferred = list(getattr(self, "_deferred_results", []))
                deferred.append((future, generation, handle, serial))
                self._deferred_results = deferred
                return
            from adapters.local_execution import local_controller_result

            if local_controller_result(self, future):
                return
            self._goal_result(future, generation, handle)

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
                self._splice_result(*entry)

    def _splice_response(self, future, generation, token, serial, plan) -> None:
        try:
            self._settle_splice(future, generation, token, serial, plan)
        finally:
            self._resolve_pending_splice(serial)

    def _settle_splice(self, future, generation, token, serial, plan) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            with self._goal_lock:
                self._mark_nav_quiet_unknown(generation)
                if not self._splice_current(generation, token, serial):
                    return
                self.node.get_logger().error(
                    f"[{self.id}] local path request failed: {exc}"
                )
                self._fail_splice(generation)
            return
        with self._goal_lock:
            if not self._splice_current(generation, token, serial):
                # Stop, teleop, a fence or a newer splice won the race. The
                # late goal is cancelled once and never reopens the relay.
                if handle.accepted:
                    try:
                        handle.cancel_goal_async()
                    except Exception:
                        self._mark_nav_quiet_unknown(generation)
                    try:
                        handle.get_result_async().add_done_callback(
                            lambda done: self._splice_result(
                                done, generation, handle, serial
                            )
                        )
                    except Exception:
                        self._mark_nav_quiet_unknown(generation)
                return
            if not handle.accepted:
                self.node.get_logger().warn(f"[{self.id}] local path rejected")
                self._fail_splice(generation)
                return
            previous = self._goal_handle
            if previous is not None and previous is not getattr(
                self, "_splice_handle", None
            ):
                # A whole route preempted by a local path: its late result
                # goes through _goal_result, which must not relabel this goal.
                self._retire_route_handle(generation, previous)
            self._goal_handle = handle
            self._splice_handle = handle
            self._splice_accepted = serial
            bridge_local_fence(self).arm(plan.session_id, plan)
            # A path break or restart within the route holds its stall clock
            # (adapters/route_progress.py route_progress_tick).
            bridge_route_watchdog(self).splice(plan.plan)
            self._show_route(generation, plan.plan)
            exploration = getattr(self, "exploration", None)
            if exploration is not None:
                exploration.controller_accepted(generation)
            try:
                result = handle.get_result_async()
                result.add_done_callback(
                    lambda done: self._splice_result(done, generation, handle, serial)
                )
            except Exception:
                self._mark_nav_quiet_unknown(generation)
                self._fail_splice(generation)
                return
            if self._goal_handle is handle:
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
            self._hold_goal_motion()
            self.pub_cmd.publish(Twist())
            handle = self._goal_handle
            self._goal_handle = None
            if handle is not None:
                # Its late result is no longer current: _splice_result
                # settles it silently.
                try:
                    handle.cancel_goal_async()
                except Exception:
                    self._mark_nav_quiet_unknown(self._goal_generation)
            self.node.get_logger().warn(f"[{self.id}] local motion fenced: {reason}")

    def _on_nav_cmd_vel(self, msg) -> None:
        """Relay Nav2's smoothed command through reciprocal CBF-QP and the local motion fence."""
        if not self._nav_execution_enabled:
            return
        with goal_lock_if_free(self) as held:
            if not held or not self._nav_execution_enabled:
                return
            filtered = apply_ground_cbf(self, msg, time.monotonic())
            super()._on_nav_cmd_vel(local_fence_command(self, filtered))

    def _local_motion_clock(self):
        # Motion advances on /clock. A paused/unstarted simulator has no
        # physical elapsed time, regardless of host load or wall-clock delay.
        return ros_clock_seconds(self.node) or 0.0

    def _local_motion_sample(self, frame, *, after=None):
        """The odom -> base_link position, its speed and age; None if stale.

        Ages count from each sample's stamp, so a late delivery is stale.
        """
        name = str(frame or "").lstrip("/")
        if name not in {f"{self.id}/odom", str(self.navigation_frame).lstrip("/")}:
            return None
        pose = getattr(self, "_local_pose", None)
        if pose is None:
            return None
        now = ros_clock_seconds(self.node)
        if now is None:
            return None
        age = now - pose.stamp_s
        if not 0.0 <= age <= POSE_STALE_S:
            return None
        if after is not None and pose.stamp_s <= after:
            return None
        speed = getattr(self, "_local_speed", None)
        if after is not None and (speed is None or speed.stamp_s <= after):
            return None
        if speed is not None and 0.0 <= now - speed.stamp_s <= POSE_STALE_S:
            speed = speed.value[0]
        else:
            speed = None
        return pose.value, speed, age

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

    def _mark_nav_quiet_unknown(self, generation: int) -> None:
        self._nav_quiet_unknown = True
        previous = getattr(self, "_nav_quiet_unknown_generation", None)
        # A late callback from an older goal must not erase a current latch.
        if type(previous) is not int or generation > previous:
            self._nav_quiet_unknown_generation = generation

    def _goal_response(self, future, generation: int) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            with self._goal_lock:
                self._mark_nav_quiet_unknown(generation)
                if generation != self._goal_generation:
                    return
                self.node.get_logger().error(f"[{self.id}] goal request failed: {exc}")
                self._finish_goal("failed", generation)
            return
        with self._goal_lock:
            if generation != self._goal_generation:
                # A cancel can arrive before Nav2 accepts the request. Cancel
                # the resulting handle instead of ignoring its callbacks.
                if handle.accepted:
                    try:
                        handle.cancel_goal_async()
                    except Exception:
                        pass
                    try:
                        result = handle.get_result_async()
                        result.add_done_callback(
                            lambda done: self._goal_result(done, generation, handle)
                        )
                    except Exception:
                        self._mark_nav_quiet_unknown(generation)
                return
            if not handle.accepted:
                self.node.get_logger().warn(f"[{self.id}] navigation goal rejected")
                self._finish_goal("failed", generation)
                return

            self._goal_handle = handle
            exploration = getattr(self, "exploration", None)
            if exploration is not None:
                exploration.controller_accepted(generation)
            try:
                result = handle.get_result_async()
                result.add_done_callback(
                    lambda done: self._goal_result(done, generation, handle)
                )
            except Exception:
                self._mark_nav_quiet_unknown(generation)
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass
                self._finish_goal("failed", generation)
                return
            # An inline terminal callback may already have retired this handle.
            if self._goal_handle is handle:
                self._nav_execution_enabled = True

    def _retire_route_handle(self, generation: int, handle) -> None:
        """Remember a cancelled handle until its result settles. Caller locks.

        Only the current generation's handles are kept: an older generation's
        result is already ignored by ``_goal_result``. At most
        ``MAX_RETIRED_ROUTE_HANDLES``; the oldest is forgotten first.
        """
        retired = [
            entry
            for entry in getattr(self, "_retired_route_handles", [])
            if entry[0] == generation
        ]
        retired.append((generation, handle))
        self._retired_route_handles = retired[-MAX_RETIRED_ROUTE_HANDLES:]

    def _settle_retired_route_handle(self, handle) -> bool:
        """Forget ``handle`` if a watchdog retired it. Caller holds the lock."""
        retired = getattr(self, "_retired_route_handles", [])
        for index, (_generation, candidate) in enumerate(retired):
            if candidate is handle:
                del retired[index]
                return True
        return False

    def _goal_result(self, future, generation: int, handle=None) -> None:
        with self._goal_lock:
            if handle is not None and self._settle_retired_route_handle(handle):
                # A watchdog already recorded this goal's failure and
                # cancelled it. Its generation is still current, possibly
                # with a replacement route in flight, so only settle the
                # cancellation rather than relabel the outcome.
                try:
                    status = future.result().status
                except Exception:
                    self._mark_nav_quiet_unknown(generation)
                    return
                if status not in {
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED,
                }:
                    self._mark_nav_quiet_unknown(generation)
                return
            if generation != self._goal_generation:
                try:
                    status = future.result().status
                except Exception:
                    self._mark_nav_quiet_unknown(generation)
                    return
                if status not in {
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED,
                }:
                    self._mark_nav_quiet_unknown(generation)
                return
            try:
                outcome = future.result()
                status = outcome.status
            except Exception as exc:
                self._mark_nav_quiet_unknown(generation)
                self.node.get_logger().error(
                    f"[{self.id}] navigation result failed: {exc}"
                )
                self._finish_goal("failed", generation)
                return

            terminal = {
                GoalStatus.STATUS_SUCCEEDED: "succeeded",
                GoalStatus.STATUS_CANCELED: "cancelled",
                GoalStatus.STATUS_ABORTED: "failed",
            }.get(status, "failed")
            result = getattr(outcome, "result", None)
            if status not in {
                GoalStatus.STATUS_SUCCEEDED,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            }:
                self._mark_nav_quiet_unknown(generation)
            self._finish_goal(
                terminal,
                generation,
                reason=navigation_failure_reason(
                    result, aborted=status == GoalStatus.STATUS_ABORTED
                ),
            )

    def _finish_goal(
        self, status: str, generation: int, *, reason: str | None = None
    ) -> None:
        if generation != self._goal_generation:
            return
        self._finish_goal_motion()
        self._goal_handle = None
        self.goal = None
        self.planned_path = []
        self.nav_status, self.mode = status, "idle"
        self._nav_failure_reason = reason if status == "failed" else None
        self._reset_route_watchdog()
        exploration = getattr(self, "exploration", None)
        # The trip pose, captured before a tilt retreat can move the robot.
        zones = self._terrain_trip_recorder() if status == "failed" else None
        trip_pose = None
        if zones is not None:
            captured = self._route_progress_pose(getattr(zones, "frame", None))
            trip_pose = None if captured is None else dict(captured)
        trip = {"zones": zones, "pose": trip_pose, "recorded": False}
        if status == "failed" and (
            not self._nav_quiet_unknown
            or (
                is_recoverable_controller_failure(reason)
                and not is_physical_no_progress_failure(reason)
            )
        ):
            # A monitoring latch must not hide terminal tilt on a controller
            # rejection. Physical recovery retains its existing latch behavior.
            attitude = self._attitude_sample()
            tilt_failure = isinstance(reason, str) and reason.lower().startswith(
                "tilt "
            )
            guard = bridge_tilt_guard(self)
            if (
                not tilt_failure
                and attitude is not None
                and guard.enabled
                and guard.terminal > 0
                and attitude.tilt >= guard.terminal
            ):
                self.node.get_logger().warn(
                    f"[{self.id}] controller failed at terminal tilt: {reason}"
                )
                self._nav_failure_reason = (
                    f"tilt {math.degrees(attitude.tilt):.0f}° at or beyond the "
                    f"{math.degrees(guard.terminal):.0f}° terminal limit"
                )
                tilt_failure = True
            if not self._nav_quiet_unknown and tilt_failure:
                # A recoverable tilt-limit or rising failure backs out along
                # the track (tilt_retreat_tick); anything else stays put. A
                # stall that is merely tilted is an ordinary stall: on a 16
                # degree ramp it tripped a no-go zone over the ramp (SubT,
                # 2026-10-23). A level stall is the planner's: the local
                # executor reports it BLOCKED and MGG backs the robot out
                # along its track (adapters/local_execution.py).
                rising = is_recoverable_tilt_rising(reason)
                if not (
                    (is_recoverable_tilt_limit(reason) or rising)
                    and self._begin_tilt_retreat(
                        generation, trip, clear_own_zone=rising
                    )
                ):
                    self.node.get_logger().warn(
                        f"[{self.id}] tilt failure; " "leaving recovery to the planner"
                    )
        failure = self._nav_failure_reason if status == "failed" else None
        if isinstance(failure, str) and "tilt" in failure.lower():
            # Every tilted failure of every goal (exploration, navigate,
            # return home), once: exploration skips its own record_trip.
            self._record_tilt_trip(trip)
        if exploration is not None:
            exploration.controller_finished()

    # -- route progress watchdog ------------------------------------------
    #
    # Nav2's SimpleProgressChecker measures displacement, and a robot rocking
    # 0.3 m back and forth on a 7 cm ridge satisfies it forever (measured in
    # the Bistro world, 2026-09-17: three minutes with nav_status active and
    # no failure raised, so no recovery ever ran). The shared watchdog in
    # adapters/route_progress.py measures progress along the route instead.

    def _reset_route_watchdog(self) -> None:
        watchdog = getattr(self, "_route_watchdog", None)
        if watchdog is not None:
            watchdog.reset()

    def _route_progress_pose(self, frame) -> dict[str, float] | None:
        """The robot's pose in the route's frame.

        Routes are planned in the odometry frame (the MGG planning frame) or
        in the map frame. This bridge composes its pose from named TF links
        rather than a tf2 buffer: the odometry frame is the ``odom ->
        base_link`` link itself, with the wheel topic as the same fallback
        ``map_pose`` uses, and the map frame is that link under the map
        correction. A route in any other frame is left unsupervised.
        """
        name = str(frame or "").lstrip("/")
        if name == f"{self.id}/odom":
            base = self._odom_to_base
            return base if base is not None else self._odom_topic_pose
        if name == self.navigation_frame.lstrip("/"):
            return self.map_pose()
        return None

    def _attitude_sample(self) -> AttitudeSample | None:
        """Position and attitude from the latest odom -> base_link TF."""
        base = getattr(self, "_odom_to_base", None)
        roll_pitch = getattr(self, "_odom_roll_pitch", None)
        if base is None or roll_pitch is None:
            return None
        return AttitudeSample(base["x"], base["y"], *roll_pitch)

    def _fail_route_progress(self, generation: int, reason: str) -> bool:
        """Retire the route as the controller no-progress failure it is.

        The goal generation stays current, exactly as after Nav2's own
        ``Failed to make progress`` abort, so the exploration and objective
        recovery paths keep their ownership of it and can submit a replacement
        route. The cancelled handle is remembered so its late result cannot
        relabel this failure.
        """
        return self._cancel_route(
            generation, reason, "a controller no-progress failure"
        )

    def _cancel_route(self, generation: int, reason: str, kind: str) -> bool:
        """Cancel the current FollowPath goal, stop, and fail it with ``reason``."""
        with self._goal_lock:
            if generation != self._goal_generation or self.nav_status != "active":
                return False
            handle = self._goal_handle
            if handle is None:
                return False
            try:
                handle.cancel_goal_async()
            except Exception:
                self._mark_nav_quiet_unknown(generation)
            self._retire_route_handle(generation, handle)
            self.node.get_logger().warn(
                f"[{self.id}] {reason}; cancelling the route as {kind}"
            )
            self.pub_cmd.publish(Twist())
            self._finish_goal("failed", generation, reason=reason)
            return True

    # -- Nav2 bringup recovery ------------------------------------------

    def navigation_ready(self) -> bool:
        """Whether the action servers and configured objective planner are live."""
        actions_ready = bool(self.path_client.server_is_ready())
        planner = getattr(self, "objective_planner", None)
        planner_client = getattr(planner, "client", None)
        return actions_ready and (
            planner_client is None or planner_client.service_is_ready()
        )

    def recover_nav_if_down(self) -> bool:
        """Ask the launched lifecycle owner to recover missing action servers.

        Runs on a worker thread while the ROS thread completes service futures.
        A successful response means every managed node was observed active;
        action discovery is checked again on the next health cycle.
        """
        now = time.monotonic()
        if self.path_client.server_is_ready():
            self._nav_down_since = 0.0
            return False
        if self._nav_down_since == 0.0:
            # First cycle that noticed. Start the clock rather than acting: at
            # this point a perfectly healthy stack is simply still starting.
            self._nav_down_since = now
            return False
        if now - self._nav_down_since < NAV_READY_GRACE_S:
            return False
        if (
            self._nav_recovered_at
            and now - self._nav_recovered_at < NAV_RECOVER_INTERVAL_S
        ):
            return False

        self._nav_recovered_at = now
        self.node.get_logger().warn(
            f"[{self.id}] Nav2 action server absent for "
            f"{now - self._nav_down_since:.0f} s; re-running lifecycle bringup"
        )
        trigger = _srv_type("std_srvs.srv", "Trigger")
        try:
            if trigger is None:
                raise RuntimeError("std_srvs.srv.Trigger is not installed")
            response = self._lifecycle_service_response(
                f"/{self.id}/navigation_startup/recover",
                trigger,
                trigger.Request(),
                now + NAV_RECOVER_TIMEOUT_S,
            )
            if not response.success:
                raise RuntimeError(response.message)
        except (TimeoutError, RuntimeError) as exc:
            self.node.get_logger().error(
                f"[{self.id}] navigation recovery failed: {exc}"
            )
            return False
        return True

    # -- tilt retreat --------------------------------------------------
    #
    # Operator decision (2026-09-27): a ground robot tipped past its tilt
    # limit backs out by itself, slowly, along its own recent track, rather
    # than wait inside its tilt-trip no-go zone; since diag-run13 §2 so does
    # one whose controller stalled (104, 105, 106) with roll or pitch past 8°.
    # Rising-tilt cancellations also retreat (run 14 off-1), with the same
    # admission/stops and controller-style own-zone clearance or 2 m bound.
    # A recent track driven in reverse is still refused.
    # The logic is ROS-free in adapters/tilt_retreat.py; this bridge feeds it
    # TF poses, drives its commands straight to cmd_vel
    # (Nav2's costmap and critics refuse a tilted start), and reports how it
    # ended.

    def tilt_retreat_status(self, generation) -> str | None:
        """``active``, or how the retreat begun for ``generation`` ended."""
        retreat = getattr(self, "_tilt_retreat", None)
        return None if retreat is None else retreat.status(generation)

    def _record_tilt_trip(self, trip) -> None:
        """Record ``trip`` (from _finish_goal) as a no-go zone, at most once."""
        zones = trip["zones"]
        if zones is None or trip["recorded"]:
            return
        trip["recorded"] = True
        try:
            zones.record_trip(pose=trip["pose"])
        except Exception as exc:
            self.node.get_logger().warn(f"[{self.id}] terrain trip not recorded: {exc}")

    def _begin_tilt_retreat(
        self, generation: int, trip=None, *, clear_own_zone=False
    ) -> bool:
        """Back out after a recoverable tilt-limit failure, or a rising tilt /
        stalled controller while tilted (``clear_own_zone``).

        Called from _finish_goal under the goal lock, with the trip it
        captured. The trip is recorded first, so the zone standing for it
        (the one added, or the one that absorbed it) is known: that zone
        alone is exempt. With ``clear_own_zone`` (review decision, sd-run13
        risk 1), success also needs the robot beyond that zone's planning
        reach, or the 2 m bound: at a mild tilt the tilt-limit rule (15°
        after 0.3 m) left it where MGG finds no admissible end. False leaves
        the existing behaviour: stopped, recovery left to the planner.
        """
        emit_event("safety", self.id, {"type": "tilt", "cause": "unknown"}, None)
        retreat = getattr(self, "_tilt_retreat", None)
        if retreat is None:
            return False
        self._tilt_trip_zone = None
        # A trip's retreat exempts its own zone; a zone escape does not.
        self._tilt_retreat_exempts_own = True
        if trip is not None:
            self._record_tilt_trip(trip)
            self._tilt_trip_zone = getattr(trip["zones"], "last_trip_zone", None)
        remaining = self._tilt_retreat_recovery(generation)
        if not remaining:
            # Without a planner to replan from where it stops, or with its
            # movement attempts spent, backing out only moves a robot that
            # will then stand; keep the existing behaviour.
            self.node.get_logger().warn(
                f"[{self.id}] no tilt retreat: "
                + (
                    "no planner recovery owns this goal"
                    if remaining is None
                    else "its recovery budget is spent"
                )
            )
            return False
        sample = retreat.latest_sample()
        if sample is None:
            return False
        guard = bridge_tilt_guard(self)
        if guard.terminal > 0 and sample.tilt >= guard.terminal:
            return False
        refusal = retreat.begin(
            time.monotonic(),
            sample,
            generation,
            limit=guard.limit,
            terminal=guard.terminal,
            zones=self._tilt_retreat_zones(),
            zone_reach=self._tilt_retreat_zone_reach(),
            clear_of=self._tilt_retreat_own_zone() if clear_own_zone else None,
        )
        if refusal is not None:
            self.node.get_logger().warn(f"[{self.id}] no tilt retreat: {refusal}")
            return False
        self.node.get_logger().warn(
            f"[{self.id}] tilt retreat: backing out along its track from tilt "
            f"{math.degrees(sample.tilt):.0f}° "
            f"({retreat.path_length():.2f} m of track)"
        )
        self.mode = "recover"
        return True

    def _tilt_retreat_zones(self) -> list[tuple[float, float]] | None:
        """The (x, y) centres of the active no-go zones a retreat must not enter.

        Operator ruling (2026-09-27): every zone published to this robot's
        MGG except this trip's own. That is exactly one zone, named when the
        trip was recorded (TerrainExclusions.last_trip_zone): the zone it
        added, or the single nearest zone that absorbed it. Every other zone
        is enforced, however near. None, which stops the retreat, when they
        cannot be read in the odometry frame the retreat steers in.

        A zone escape (begin_zone_escape) exempts none: its own zone is
        enforced too, so it may only leave it, and so are this robot's own
        wedge exclusions, as (x, y, reach) discs.
        """
        zones = self._terrain_trip_recorder()
        exempts_own = getattr(self, "_tilt_retreat_exempts_own", True)
        own = getattr(self, "_tilt_trip_zone", None) if exempts_own else None
        try:
            if str(zones.frame).lstrip("/") != f"{self.id}/odom":
                return None
            projection = zones.last_projection
            if projection is None:
                # Nothing projected yet: unknown, not empty. Fail closed.
                return None
            centres = [tuple(float(v) for v in c[:3]) for c in projection]
        except (AttributeError, TypeError, ValueError):
            return None
        exempt = None
        if own is not None and centres:
            nearest = min(centres, key=lambda c: math.dist(c, own))
            if math.dist(nearest, own) <= OWN_ZONE_MATCH_M:
                exempt = nearest
        enforced = list(centres)
        if exempt is not None:
            enforced.remove(exempt)
        pads = getattr(getattr(zones, "pads", None), "projection", ())
        discs = () if exempts_own else self._own_wedge_discs()
        if discs is None:
            return None
        # Unlike this trip's own terrain zone, a pad is not wholly exempt:
        # retreat may move outward from it, never inward or back into it.
        return [(c[0], c[1]) for c in enforced] + [
            (x, y, reach) for x, y, _z, reach in (*pads, *discs)
        ]

    def _own_wedge_discs(self):
        """This robot's own scouting exclusions (wedged sites), as
        (x, y, z, reach) in odometry; None when not readable there."""
        exclusions = getattr(self, "_scouting_exclusions", None)
        live = getattr(exclusions, "live_sites", None)
        if not callable(live):
            return ()
        try:
            if str(exclusions.frame).lstrip("/") != f"{self.id}/odom":
                return None
            return tuple(tuple(float(v) for v in disc[:4]) for disc in live())
        except (AttributeError, TypeError, ValueError):
            return None

    def begin_zone_escape(self, generation: int) -> bool:
        """Back out of this robot's own no-go zone along its own track,
        outward only; False, and no motion, when it cannot.

        drone-r3 robot_0 (S:427-575): its retreat ended at once, MGG found
        "no straight departure" from inside its own tilt-trip zone (M:200
        on), and it waited eight 15 s windows for nothing. Exploration calls
        this when a window ends with MGG still finding no path. The robot
        must stand within reach of its own last trip zone, or of one of its
        own wedge exclusions. It backs out as a tilt retreat does (operator
        rulings "back out automatically" and "trust its own track"), but no
        zone is exempt: it may only move away from its own zone's centre.
        It succeeds once clear of that zone's reach, else ends at the 2 m
        bound or the track's end. The per-spot cap of retreats applies.
        """
        retreat = getattr(self, "_tilt_retreat", None)
        if retreat is None:
            return False
        with self._goal_lock:
            if generation != self._goal_generation or retreat.active:
                return False
            sample = retreat.latest_sample()
            if sample is None:
                return False
            own = self._zone_escape_own(sample)
            if own is None:
                return False
            guard = bridge_tilt_guard(self)
            if guard.terminal > 0 and sample.tilt >= guard.terminal:
                return False
            self._tilt_retreat_exempts_own = False
            refusal = retreat.begin(
                time.monotonic(),
                sample,
                generation,
                limit=guard.limit,
                terminal=guard.terminal,
                zones=self._tilt_retreat_zones(),
                zone_reach=self._tilt_retreat_zone_reach(),
                clear_of=own,
            )
            if refusal is not None:
                self.node.get_logger().warn(f"[{self.id}] no zone escape: {refusal}")
                return False
            self.node.get_logger().warn(
                f"[{self.id}] zone escape: backing out of its own no-go zone at "
                f"({own[0]:.2f}, {own[1]:.2f}) along its track "
                f"({retreat.path_length():.2f} m of track)"
            )
            self.mode = "recover"
            return True

    def _zone_escape_own(self, sample):
        """(x, y, reach) of the own zone ``sample`` stands within reach of:
        its last trip zone, else its nearest own wedge exclusion; or None."""
        here = (float(sample.x), float(sample.y))
        zones = self._terrain_trip_recorder()
        try:
            # The last trip this robot recorded, while its zone is in force.
            recorded = zones.last_trip_zone
            recorded = (float(recorded[0]), float(recorded[1]))
            centres = [(float(c[0]), float(c[1])) for c in zones.last_projection or ()]
            own = min(centres, key=lambda c: math.dist(c, recorded), default=None)
            if own is not None and math.dist(own, recorded) > OWN_ZONE_MATCH_M:
                own = None
        except (AttributeError, IndexError, TypeError, ValueError):
            own = None
        reach = self._tilt_retreat_zone_reach()
        if own is not None and math.dist(here, own) <= reach:
            return (own[0], own[1], reach)
        discs = [
            (x, y, r)
            for x, y, _z, r in self._own_wedge_discs() or ()
            if math.dist(here, (x, y)) <= r
        ]
        return min(discs, key=lambda d: math.dist(here, d[:2]), default=None)

    def _tilt_retreat_own_zone(self) -> tuple[float, float] | None:
        """The (x, y) centre of this trip's own zone in the odometry frame.

        The projected centre the retreat exempts, else the zone as recorded;
        None when no zone stands for the trip (nothing to back out of).
        """
        own = getattr(self, "_tilt_trip_zone", None)
        try:
            own = (float(own[0]), float(own[1]))
        except (IndexError, TypeError, ValueError):
            return None
        if not all(math.isfinite(v) for v in own):
            return None
        try:
            projection = self._terrain_trip_recorder().last_projection or ()
            centres = [(float(c[0]), float(c[1])) for c in projection]
        except (AttributeError, IndexError, TypeError, ValueError):
            return own
        nearest = min(centres, key=lambda c: math.dist(c, own), default=None)
        if nearest is not None and math.dist(nearest, own) <= OWN_ZONE_MATCH_M:
            return nearest
        return own

    def _tilt_retreat_zone_reach(self) -> float:
        """How near a no-go centre counts as inside it (``no_go_reach_m``)."""
        from adapters.terrain_exclusions import DEFAULT_NO_GO_REACH_M

        try:
            reach = float(self._terrain_trip_recorder().no_go_reach_m)
        except (AttributeError, TypeError, ValueError):
            return DEFAULT_NO_GO_REACH_M
        return reach if math.isfinite(reach) and reach > 0 else DEFAULT_NO_GO_REACH_M

    def _terrain_trip_recorder(self):
        """The shared TerrainExclusions of exploration or the objective planner."""
        for owner in (
            getattr(self, "exploration", None),
            getattr(self, "objective_planner", None),
        ):
            zones = getattr(owner, "terrain_exclusions", None)
            if zones is not None:
                return zones
        return None

    def _tilt_retreat_recovery(self, generation: int) -> bool | None:
        """Whether a planner owns ``generation``'s recovery and can replan.

        None when neither exploration nor the objective planner owns it;
        otherwise whether it has a movement attempt left.
        """
        for owner in (
            getattr(self, "local_executor", None),
            getattr(self, "exploration", None),
            getattr(self, "objective_planner", None),
        ):
            read = getattr(owner, "recovery_remaining", None)
            remaining = read(generation) if callable(read) else None
            if remaining is not None:
                return bool(remaining)
        return None

    def stop_tilt_retreat(self, generations, reason: str) -> bool:
        """Stop the retreat of one of ``generations`` with a zero Twist.

        For a planner whose recovery ended (blocked, failed): the retreat it
        owned must stop before that outcome is reported.
        """
        retreat = getattr(self, "_tilt_retreat", None)
        if retreat is None:
            return False
        with self._goal_lock:
            if not any(retreat.status(g) == "active" for g in generations):
                return False
            self._stop_tilt_retreat(reason)
            return True

    def _stop_tilt_retreat(self, reason: str) -> None:
        """End a retreat for a new command or route. Caller holds the lock."""
        retreat = getattr(self, "_tilt_retreat", None)
        end = retreat.stop(reason) if retreat is not None else None
        if end is None:
            return
        self.pub_cmd.publish(Twist())
        if self.mode == "recover":
            self.mode = "idle"
        # Stopped from outside (an operator command, a new route, a planner
        # that gave up): logged, but not a retreat fault, so no alert.
        self.node.get_logger().warn(
            f"[{self.id}] tilt retreat stopped: {end.summary()}"
        )

    def _tilt_retreat_peers(self) -> list[tuple[float, float]]:
        coordinator = getattr(getattr(self, "exploration", None), "coordinator", None)
        read = getattr(coordinator, "peer_positions_in_map", None)
        return read() if callable(read) else []

    def tilt_retreat_tick(self) -> None:
        """Drive one cycle of the retreat. Called from the adapter's main loop."""
        retreat = getattr(self, "_tilt_retreat", None)
        if retreat is None or not retreat.active:
            return
        with self._goal_lock:
            if retreat.status(self._goal_generation) != "active":
                self._stop_tilt_retreat("goal ownership changed")
                return
            # An end is handled by _tilt_retreat_ended, called inside the
            # retreat so its outcome is never visible before its reason.
            step = retreat.tick(
                time.monotonic(),
                retreat.latest_sample(),
                peers=self._tilt_retreat_peers(),
                zones=self._tilt_retreat_zones(),
                on_end=self._tilt_retreat_ended,
            )
            if isinstance(step, RetreatCommand):
                command = Twist()
                command.linear.x = step.linear
                command.angular.z = step.angular
                self.pub_cmd.publish(command)

    def _watchdogs(self) -> None:
        super()._watchdogs()
        self.peer_separation_watchdog()
        self.tilt_retreat_watchdog()

    def peer_separation_watchdog(self) -> None:
        """Stop a FollowPath route predicted to meet a peer, at 20 Hz.

        See adapters/peer_separation.py. Peer poses are the ones peer
        coordination receives, in the ``map_pose`` frame, which is this
        bridge's odometry frame; the robot's speed comes from the same
        odometry poses. A route in another frame is predicted along the
        robot's heading. The stop is a zero Twist and the goal's failure
        ``yielding to peer <id> (predicted gap ...)``, logged with the
        horizon and pose age; the planners hold on it and then replan.
        Never waits for the goal lock: this is the ROS thread.
        """
        monitor = getattr(self, "_peer_separation", None)
        if monitor is None:
            return
        try:
            with goal_lock_if_free(self) as held:
                if not held:
                    return
                coordinator = getattr(
                    getattr(self, "exploration", None), "coordinator", None
                )
                read = getattr(coordinator, "peer_poses_in_map", None)
                peers = read() if callable(read) else {}
                retained = getattr(self, "_follow_path_display", None)
                generation = self._goal_generation
                active = (
                    isinstance(retained, tuple)
                    and len(retained) == 2
                    and retained[0] == generation
                    and self.nav_status == "active"
                    and self._goal_handle is not None
                )
                plan = retained[1] if active else None
                frame = str(getattr(plan, "frame_id", "")).lstrip("/")
                odometry = (f"{self.id}/odom", self.navigation_frame.lstrip("/"))
                # A v2 local path, which MGG certified around observed peers.
                local_fence = getattr(self, "_local_fence", None)
                cbf_active = bool(
                    getattr(self, "_ground_cbf", None) is not None
                    and callable(getattr(coordinator, "peer_kinematics_in_map", None))
                )
                verdict = monitor.observe(
                    time.monotonic(),
                    self.map_pose(),
                    peers,
                    path=plan if frame in odometry else None,
                    active=active,
                    certified_route=bool(local_fence is not None and local_fence.armed),
                    cbf_active=cbf_active,
                )
                if verdict is not None:
                    reason = verdict.reason()
                    self._cancel_route(
                        generation,
                        reason,
                        (
                            "a departure-priority wait"
                            if is_priority_wait(reason)
                            else "a peer yield"
                        ),
                    )
        except Exception as exc:
            self.node.get_logger().warn(
                f"[{self.id}] peer separation watchdog failed: {exc}"
            )

    def tilt_retreat_watchdog(self) -> None:
        """Stop a retreat whose odometry went stale, at the 20 Hz watchdog rate.

        Motion runs on the 5 Hz state tick; this only applies the safety
        stops (TiltRetreat.check) between those ticks. It never waits for the
        goal lock: this is the ROS thread.
        """
        retreat = getattr(self, "_tilt_retreat", None)
        if retreat is None or not retreat.active:
            return
        try:
            with goal_lock_if_free(self) as held:
                if not held:
                    return
                retreat.check(
                    time.monotonic(),
                    retreat.latest_sample(),
                    on_end=self._tilt_retreat_ended,
                )
        except Exception as exc:
            self.node.get_logger().warn(
                f"[{self.id}] tilt retreat watchdog failed: {exc}"
            )

    def _tilt_retreat_ended(self, end: RetreatEnd) -> None:
        """Stop, log, and on an abort alert through the failure reason.

        Runs inside TiltRetreat.tick/check under the goal lock, before the
        outcome is visible to a planner: never call back into the retreat.
        """
        self.pub_cmd.publish(Twist())
        if self.mode == "recover":
            self.mode = "idle"
        text = f"[{self.id}] tilt retreat {end.outcome}: {end.summary()}"
        if end.outcome in ("succeeded", "bounded"):
            # Bounded: stopped at the 2 m bound below the limit; the planner
            # replans from there as after a success.
            self.node.get_logger().info(text)
            return
        self.node.get_logger().warn(text)
        if self.nav_status != "failed":
            return
        if end.outcome == "terminal":
            # The guard's terminal form, so recovery stops as it always has.
            terminal = math.degrees(bridge_tilt_guard(self).terminal)
            self._nav_failure_reason = (
                f"tilt {end.end_tilt_deg:.0f}° exceeds the {terminal:.0f}° "
                "terminal limit during the tilt retreat"
            )
        else:
            # Still the recoverable form: the robot waits, stopped, for the
            # planner as before; the changed reason re-raises the alert.
            self._nav_failure_reason = (
                f"{self._nav_failure_reason}; tilt retreat aborted: {end.reason}"
            )[:512]

    def _cancel_nav(self) -> int:
        with self._goal_lock:
            from adapters.local_execution import LocalPathExecutor

            executor = getattr(self, "local_executor", None)
            if isinstance(executor, LocalPathExecutor):
                executor.end("cancelled")
            fence = getattr(self, "_local_fence", None)
            if fence is not None:
                fence.invalidate()
            self._hold_goal_motion()
            cancelled_generation = self._goal_generation
            self._goal_generation += 1  # Ignore callbacks from superseded goals.
            if self._goal_handle is not None:
                try:
                    self._goal_handle.cancel_goal_async()
                except Exception:
                    self._mark_nav_quiet_unknown(cancelled_generation)
            self._goal_handle = None
            self._nav_failure_reason = None
            self._reset_route_watchdog()
            # Every operator command that supersedes what the robot is doing
            # comes through here, so a retreat can never outlive operator input.
            self._stop_tilt_retreat("superseded by a new command")
            return self._goal_generation

    def stop(self) -> None:
        exploration = getattr(self, "exploration", None)
        with self._goal_lock:
            # Ended in the goal-lock section a zone-expiry restart starts in.
            if exploration is not None:
                exploration.stop()
            # A latched drive must not re-apply after this stop.
            self._pending_drive = None
            self._cancel_nav()
            self.pub_cmd.publish(Twist())
            self.goal = None
            self.planned_path = []
            self.nav_status, self.mode = "idle", "estop"

    def drive(self, linear: float, angular: float) -> None:
        """Publish a bounded teleop command; the watchdog stops stale input."""
        with self._goal_lock:
            self._cancel_nav()
            command = Twist()
            command.linear.x = max(-0.45, min(0.45, float(linear)))
            command.angular.z = max(-1.2, min(1.2, float(angular)))
            self.pub_cmd.publish(command)
            moving = abs(command.linear.x) > 1e-3 or abs(command.angular.z) > 1e-3
            self._last_drive_at = time.monotonic() if moving else 0.0
            self.goal = None
            self.planned_path = []
            self.nav_status, self.mode = "idle", "teleop" if moving else "idle"

    def drive_watchdog(self) -> None:
        timeout = self._cfg_timeout("drive_timeout_s")
        if self.mode == "teleop" and time.monotonic() - self._last_drive_at > timeout:
            self.pub_cmd.publish(Twist())
            self._last_drive_at = 0.0
            self.mode = "idle"

    def cancel(self) -> int:
        with self._goal_lock:
            # A latched drive must not re-apply after a cancel.
            self._pending_drive = None
            self._cancel_nav()
            self.pub_cmd.publish(Twist())
            self.goal = None
            self.planned_path = []
            self.nav_status, self.mode = "cancelled", "idle"
            return self._goal_generation

    def cancel_goal(self) -> int:
        return self.cancel()

    def _lifecycle_service_response(
        self, name: str, srv_type, request, not_after: float
    ):
        """Call one lifecycle service within a shared startup deadline.

        This intentionally does not log per-attempt failures. The bounded
        recovery reports one final readiness diagnostic with its last reason.
        """
        remaining = not_after - time.monotonic()
        if remaining <= 0.0:
            raise TimeoutError("startup deadline expired")

        client = self._service_clients.get(name)
        if client is None:
            client = self.node.create_client(srv_type, name)
            self._service_clients[name] = client
        wait_s = min(LIFECYCLE_SERVICE_TIMEOUT_S, remaining)
        if not client.wait_for_service(timeout_sec=wait_s):
            raise TimeoutError(f"service unavailable: {name}")

        if time.monotonic() >= not_after:
            raise TimeoutError("startup deadline expired")
        try:
            future = client.call_async(request)
        except Exception as exc:
            raise RuntimeError(f"service submission failed: {name}: {exc}") from exc
        while not future.done():
            remaining = not_after - time.monotonic()
            if remaining <= 0.0:
                future.cancel()
                raise TimeoutError(f"service timed out: {name}")
            time.sleep(min(0.02, remaining))
        if time.monotonic() >= not_after:
            raise TimeoutError(f"service response exceeded deadline: {name}")
        error = future.exception()
        if error is not None:
            raise RuntimeError(f"service failed: {name}: {error}")
        response = future.result()
        if response is None:
            raise RuntimeError(f"service returned no response: {name}")
        return response

    def session_state_tick(self) -> None:
        self.tilt_retreat_tick()
        self.comms_recovery_tick()

    def route_progress_watchdog(self) -> bool:
        """Cancel a FollowPath goal whose progress along the route stalled."""
        try:
            with goal_lock_if_free(self) as held:
                return held and route_progress_tick(self, self._local_motion_clock())
        except Exception as exc:
            # A supervisor must never take the state loop, and with it the
            # operator link, down with it.
            self.node.get_logger().warn(
                f"[{self.id}] route progress watchdog failed: {exc}"
            )
            return False

    async def session_maps_tick(self, now: float, send, loop) -> None:
        graph = SLAM_GRAPHS.get(self.id)
        last_graph = getattr(self, "_session_last_graph", 0.0)
        if graph is not None and now - last_graph > 3.0:
            self._session_last_graph = now
            await send(slam_graph_payload(self.id, self.t0, graph, None, now))
        last_nav = getattr(self, "_session_last_nav_health", 0.0)
        if now - last_nav > 5.0:
            self._session_last_nav_health = now
            await loop.run_in_executor(None, self.recover_nav_if_down)

    def process_camera(self) -> None:
        """Run perception on the newest local camera image.

        Simulation has no media publisher in the Gazebo container. Keep the
        image local for detection instead of sending a JPEG preview over the
        adapter connection; hardware robots use their dedicated H.264 RTSP
        publisher for operator video.
        """
        if not self._camera_dirty or self._camera_frame is None:
            return
        gate = getattr(self, "_fleet_inference_gate", None)
        if gate is None:
            self._process_camera_frame()
            return
        # Phase offsets alone drift when camera callbacks or inference run late.
        # Never queue a stale frame or park a session executor thread. Leave
        # dirty and the due time untouched for the next camera tick on contention.
        if not self._detection_enabled:
            gate.cancel(self.id)
            return
        if time.monotonic() - self._last_detection_at < self._detection_period_s:
            return
        if not gate.try_acquire(self.id):
            self._fleet_inference_deferrals += 1
            self._fleet_inference_window_deferrals = (
                getattr(self, "_fleet_inference_window_deferrals", 0) + 1
            )
            self._report_fleet_inference_window(time.monotonic())
            return
        try:
            granted_at = time.monotonic()
            self._fleet_inference_window_grants = (
                getattr(self, "_fleet_inference_window_grants", 0) + 1
            )
            frame_age = max(
                0.0,
                granted_at - getattr(self, "_camera_received_monotonic", granted_at),
            )
            self._fleet_inference_window_max_frame_age_s = max(
                frame_age,
                getattr(self, "_fleet_inference_window_max_frame_age_s", 0.0),
            )
            self._report_fleet_inference_window(granted_at)
            self._process_camera_frame()
        finally:
            gate.release(self.id)

    def _report_fleet_inference_window(self, now: float) -> None:
        last = getattr(self, "_fleet_inference_last_report_at", now)
        if now - last < 30.0:
            return
        self.node.get_logger().info(
            f"[{self.id}] simulator inference gate: "
            f"grants={getattr(self, '_fleet_inference_window_grants', 0)} "
            f"deferrals={getattr(self, '_fleet_inference_window_deferrals', 0)} "
            f"max_frame_age_ms="
            f"{1000 * getattr(self, '_fleet_inference_window_max_frame_age_s', 0.0):.1f}"
        )
        self._fleet_inference_last_report_at = now
        self._fleet_inference_window_grants = 0
        self._fleet_inference_window_deferrals = 0
        self._fleet_inference_window_max_frame_age_s = 0.0

    def _process_camera_frame(self) -> None:
        self._camera_dirty = False
        msg = self._camera_frame

        try:
            image = self._image_to_bgr(msg)
            if image is None:
                if not self._camera_encoding_warned:
                    self.node.get_logger().warn(
                        f"[{self.id}] cannot decode camera encoding "
                        f"{msg.encoding!r}; detection has no frames"
                    )
                    self._camera_encoding_warned = True
                return

            self._detect_bgr(image, image_header=msg.header)
        except Exception as exc:
            self.node.get_logger().warn(f"[{self.id}] camera processing failed: {exc}")


async def run_robot(bridge: RobotBridge, ws_url: str) -> None:
    """Connect, announce, pump state. Same session shape as hardware."""
    await run_adapter_session(bridge, ws_url, connect=websockets.connect)


async def main_async(bridges: list[RobotBridge], ws_url: str) -> None:
    await asyncio.gather(*(run_robot(b, ws_url) for b in bridges))


def create_adapter_node():
    """The adapter's ROS node, on sim time like every other node in this stack.

    `use_sim_time` is not a formality here. This node stamps exactly two
    outgoing messages, and both are read by nodes living in simulation time: the
    `set_pose` that re-zeroes each EKF during a reset, and the goal handed to
    Nav2.

    On the default wall clock a reset stamped its `set_pose` about 1.78e9
    seconds after every measurement that filter would ever see again.
    `robot_localization` keeps the reset stamp as the filter's last measurement
    time and discards anything older, so each EKF stopped integrating at the
    instant of the first reset and published `odom -> base_link` as identity
    from then on. That transform is half of the pose the GUI draws, so all four
    robots sat frozen on their spawn points while driving around the building —
    and peer_slam, which uses the same TF as its motion prior, lost its
    odometry at the same moment.

    Its periodic callbacks run as that clock moves (adapters/clock_timers.py),
    not on the executor's timers.
    """
    from adapters.clock_timers import ClockTimers

    node = rclpy.create_node(
        "swarmdeck_adapter_sim",
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
    )
    node.create_timer = ClockTimers(node).create_timer
    return node


# Every simulated robot's intentions travel through this one process, so a
# peer's claim arrives within milliseconds; the 0.5 s default covers radio links
# between real robots. A grant that a later claim revokes still stops the path.
SIM_RESERVATION_SETTLE_S = 0.15


def sim_tilt_limit_deg(fleet_cfg: dict | None, platform: str):
    """Optional fleet override for the recoverable limit."""
    return _sim_tilt_override(fleet_cfg, platform, "tilt_limit_deg")


def _sim_tilt_override(fleet_cfg, platform, key):
    """Validate every entry, including platforms absent from this fleet."""
    value = (fleet_cfg or {}).get(key)
    if value is None:
        return None
    if not isinstance(value, dict):
        limit = _checked_tilt_limit(value, f"fleet.{key}")
        # A fleet-wide number is meant for the ground robots. A drone tilts
        # to accelerate; only an entry naming it turns its guard on.
        return None if is_aerial(platform) else limit
    unknown = sorted(str(key) for key in value if key not in ROBOT_PROFILES)
    if unknown:
        raise ValueError(
            f"fleet.{key}: unknown platform {unknown[0]!r}; "
            f"valid platforms: {', '.join(sorted(ROBOT_PROFILES))}"
        )
    limits = {
        name: _checked_tilt_limit(limit, f"fleet.{key}.{name}")
        for name, limit in value.items()
    }
    return limits.get(platform)


def _checked_tilt_limit(value, where: str) -> float:
    try:
        limit = float(value)
    except (TypeError, ValueError, OverflowError):
        limit = math.nan
    if isinstance(value, bool) or not (math.isfinite(limit) and 0.0 <= limit <= 90.0):
        raise ValueError(
            f"{where}: {value!r} is not a tilt limit; use degrees in [0, 90] "
            "(0 disables this threshold; tilt_limit_deg=0 disables the whole guard)"
        )
    return limit


def planning_limits(platform: str) -> dict[str, float]:
    """How steep a planner path segment may be for this platform.

    Ground robots accept their own step height or a 30 degree grade. A drone
    flies MGG's 3D paths, which may rise or drop vertically.
    """
    if is_aerial(platform):
        return {"planar_tolerance_m": 0.0, "max_inclination_rad": math.pi / 2.0}
    return {
        "planar_tolerance_m": robot_spec(platform).max_step_height,
        "max_inclination_rad": math.radians(30.0),
    }


def sim_tilt_thresholds(fleet_cfg: dict) -> dict[str, dict[str, float]]:
    """Platform defaults, with explicit terminal overrides checked as a pair."""
    thresholds = {}
    for platform in ROBOT_PROFILES:
        limit = sim_tilt_limit_deg(fleet_cfg, platform)
        if limit is None:
            # A drone tilts to accelerate: 0 turns its tilt guard off.
            limit = 0.0 if is_aerial(platform) else 35.0 if platform == "spot" else 25.0
        terminal = _sim_tilt_override(fleet_cfg, platform, "tilt_terminal_deg")
        if terminal is None:
            terminal = (
                0.0
                if is_aerial(platform)
                else max(40.0 if platform == "spot" else 30.0, limit)
            )
        if 0 < terminal < limit:
            raise ValueError(
                f"fleet.tilt_terminal_deg.{platform}: {terminal} is below "
                f"tilt_limit_deg {limit}"
            )
        thresholds[platform] = {"tilt_limit_deg": limit, "tilt_terminal_deg": terminal}
    return thresholds


def fleet_half_lengths(prefix: str, platforms: list[str]) -> dict[str, float]:
    """Each simulated robot's half chassis length, for peer separation."""
    return {
        f"{prefix}{i}": robot_spec(platform).length / 2.0
        for i, platform in enumerate(platforms)
    }


def fleet_aerial_ids(prefix: str, platforms: list[str]) -> frozenset[str]:
    """The simulated robots that fly, which peer separation does not watch."""
    return frozenset(
        f"{prefix}{i}" for i, platform in enumerate(platforms) if is_aerial(platform)
    )


def peer_separation_monitor(
    spec,
    fleet_half_lengths_m,
    exploration_config,
    robot_id=None,
    *,
    aerial_peer_ids=None,
):
    """The platform's peer separation monitor, or None for an aerial one.

    ``exploration_config`` may set ``peer_stop_distance_m`` (the required
    centre gap), ``peer_gap_margin_m``, ``peer_brake_decel_mps2`` and
    ``peer_close_settle_s``; ``robot_id`` decides departure priority. The
    fastest a robot drives is the platforms' own limit
    (``RobotBridge.LOCAL_FENCE_LIMITS``). The peers in ``aerial_peer_ids``
    (``fleet_aerial_ids``) are not watched.
    """
    if not is_ground_platform(spec):
        return None
    config = exploration_config or {}
    return PeerSeparationMonitor(
        spec.length / 2.0,
        fleet_half_lengths_m,
        max_speed_mps=RobotBridge.LOCAL_FENCE_LIMITS["max_speed_mps"],
        stop_distance_m=config.get("peer_stop_distance_m"),
        margin_m=config.get("peer_gap_margin_m", DEFAULT_GAP_MARGIN_M),
        brake_decel_mps2=config.get(
            "peer_brake_decel_mps2", RobotBridge.LOCAL_FENCE_LIMITS["deceleration_mps2"]
        ),
        robot_id=robot_id,
        settle_s=config.get("peer_close_settle_s", DEFAULT_CLOSE_SETTLE_S),
        aerial_peer_ids=aerial_peer_ids,
    )


def build_bridges(
    node,
    http_url: str,
    prefix: str,
    platforms: list[str],
    fleet_cfg: dict,
    start_poses: dict,
) -> list[RobotBridge]:
    """One RobotBridge per simulated robot, configured from the session config."""
    thresholds = sim_tilt_thresholds(fleet_cfg)
    fleet_ids = tuple(f"{prefix}{i}" for i in range(len(platforms)))
    from drone_bridge import DroneBridge

    half_lengths = fleet_half_lengths(prefix, platforms)
    aerial_ids = fleet_aerial_ids(prefix, platforms)
    bridges = []
    for i, platform in enumerate(platforms):
        drone = is_aerial(platform)
        bridges.append(
            (DroneBridge if drone else RobotBridge)(
                node,
                f"{prefix}{i}",
                http_url,
                platform,
                **({"fleet_cfg": fleet_cfg} if drone else {}),
                exploration_config={
                    "enabled": os.environ.get("SWARMDECK_MGG_ENABLED", "0").lower()
                    in ("1", "true", "yes"),
                    "peer_coordination": os.environ.get(
                        "SWARMDECK_PEER_COORDINATION", "0"
                    ).lower()
                    in ("1", "true", "yes"),
                    **planning_limits(platform),
                    "reservation_settle_s": SIM_RESERVATION_SETTLE_S,
                    # The simulation knows where it spawned every robot, so
                    # frontier reservations can be arbitrated in that frame
                    # while the robots' maps stay separate components.
                    "deployment_start_pose": (
                        start_poses.get(f"{prefix}{i}")
                        if os.environ.get("SWARMDECK_COORDINATION_FRAME", "").lower()
                        == "deployment"
                        else None
                    ),
                },
                planning_config={
                    "backend": os.environ.get("SWARMDECK_PLANNING_BACKEND", ""),
                    **planning_limits(platform),
                },
                fleet_half_lengths_m=half_lengths,
                fleet_aerial_ids=aerial_ids,
                fleet_robot_ids=fleet_ids,
                **thresholds[platform],
            )
        )
    # Every adapter receives its first camera frame at about the same time.
    # Without a phase offset the fleet sends a synchronized inference burst,
    # which the single CPU detector rejects as `inference busy` even when the
    # average request rate is within its measured throughput.
    inference_gate = FairInferenceGate()
    schedule_epoch = time.monotonic()
    for slot, bridge in enumerate(bridges):
        period = getattr(bridge, "_detection_period_s", None)
        if getattr(bridge, "_detector", None) is not None and isinstance(
            period, (int, float)
        ):
            bridge._fleet_inference_gate = inference_gate
            bridge._fleet_inference_deferrals = 0
            bridge._fleet_inference_window_grants = 0
            bridge._fleet_inference_window_deferrals = 0
            bridge._fleet_inference_window_max_frame_age_s = 0.0
            bridge._fleet_inference_last_report_at = time.monotonic()
            bridge._last_detection_at = detection_schedule_epoch(
                schedule_epoch,
                period,
                slot,
                len(bridges),
            )
    return bridges


def spin_events(node) -> None:
    from rclpy.experimental import EventsExecutor

    executor = EventsExecutor()
    executor.add_node(node)
    executor.spin()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--robots",
        type=int,
        default=None,
        help="override YAML/SWARMDECK_ROBOT_COUNT fleet size",
    )
    ap.add_argument("--prefix", default="robot_")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()

    rclpy.init()
    node = create_adapter_node()
    http_url = f"http://{args.host}:{args.port}"
    fleet_cfg: dict = {}
    deployment_cfg: dict = {}
    start_poses: dict = {}
    deployment_cfg = None
    try:
        with urllib.request.urlopen(f"{http_url}/api/config", timeout=5) as response:
            deployment_cfg = json.loads(response.read()).get("config") or {}
        fleet_cfg = deployment_cfg.get("fleet", {}) or {}
        start_poses = (deployment_cfg.get("map") or {}).get("start_poses") or {}
    except Exception as exc:
        print(f"[adapter_sim] fleet config unavailable ({exc})")
    config_count = fleet_cfg.get("robot_count")
    try:
        config_count_int = int(config_count) if config_count is not None else None
    except (TypeError, ValueError):
        config_count_int = None
    robot_count = resolve_sim_robot_count(
        args.robots,
        os.environ.get("SWARMDECK_ROBOT_COUNT", ""),
        config_count_int,
    )
    node.create_subscription(String, "/swarmdeck/slam_graph", _on_slam_graph, 10)
    # Platforms from the SAME config the fleet was spawned from, so the
    # adapter cannot describe a different fleet than the one Gazebo built.
    if fleet_cfg:
        platforms = robot_types(fleet_cfg, robot_count, args.prefix)
    else:
        print(f"[adapter_sim] assuming every robot is a {DEFAULT_ROBOT_PROFILE}")
        platforms = [DEFAULT_ROBOT_PROFILE] * robot_count

    bridges = build_bridges(
        node,
        http_url,
        args.prefix,
        platforms[:robot_count],
        fleet_cfg,
        start_poses,
    )
    for bridge in bridges:
        print(
            f"[adapter_sim] {bridge.id}: {bridge.platform} "
            f"({bridge.robot_type}, r={bridge.footprint_radius} m)"
        )

    # ROS spins in its own thread; asyncio owns the protocol side. The events
    # executor dispatches each message as it arrives; the default executor
    # rebuilds a wait set over every subscription, timer and client of all
    # four robots per message, which was the adapter's whole parked CPU.
    threading.Thread(target=lambda: spin_events(node), daemon=True).start()
    try:
        asyncio.run(main_async(bridges, f"ws://{args.host}:{args.port}/adapter"))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
