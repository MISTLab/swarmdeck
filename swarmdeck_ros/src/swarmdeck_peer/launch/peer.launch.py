"""One onboard peer. No dashboard service participates in discovery or solving.

Required environment: SWARMDECK_MISSION_ID (fleet UUID), ROS_DOMAIN_ID (shared
peer domain), SWARMDECK_PEER_NAMES (JSON array), SWARMDECK_PEER_INDEX.
SWARMDECK_SENSOR_DOMAIN_ID may select a separate robot-local sensor domain.
Robot-specific sensor topics and frames are explicit overrides for hardware.

SWARMDECK_MESH ("1" in the simulator, default off) selects the simulated
mesh's directional C-SLAM peer topics (swarmdeck.mesh_topics,
deploy/cslam/mesh_endpoints.json). The mesh relay names robots
robot_<index>, so a mesh fleet's peer names must match.

SWARMDECK_PEER_BODY_MASK ("true" to enable, default off) drops lidar returns
that fall inside another robot at the capture stamp. It requires
SWARMDECK_PEER_PLATFORMS, a JSON object naming each robot's platform, and a
pose stream for every robot in one shared frame
(SWARMDECK_PEER_POSE_TOPIC_TEMPLATE, SWARMDECK_PEER_POSE_FRAME).
"""

import os
import math
import json
from pathlib import Path
from uuid import UUID

from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

from autonomy.map_epochs import claim_map_epoch, robot_run_id
from autonomy.mission_gc import (
    DEFAULT_KEEP_RECENT,
    checkpoint_wal,
    garbage_collect_missions,
)


def reset_minimum(mission, robot):
    root = os.environ.get("SWARMDECK_SIM_RESET_DIR")
    if not root:
        return 0
    try:
        request = json.loads(
            (Path(root) / "robots" / robot / "request.json").read_text()
        )
    except FileNotFoundError:
        return 0
    if request.get("mission_id") != mission or request.get("robot_id") != robot:
        return 0
    minimum = request.get("map_epoch")
    robot_run_id(mission, robot, minimum)
    return minimum


def simulation_keyframe_overrides(capture_provider):
    if capture_provider != "simulation":
        return {}
    spacing = float(os.environ.get("SWARMDECK_CSLAM_KEYFRAME_SPACING_M", "1.5"))
    if not math.isfinite(spacing) or spacing <= 0:
        raise ValueError(
            "SWARMDECK_CSLAM_KEYFRAME_SPACING_M must be finite and positive"
        )
    return {
        "frontend.keyframe_generation_ratio_distance": spacing,
        # Whole frames: round upward so the nominal exclusion remains >=5 m.
        "frontend.intra_loop_min_inbetween_keyframes": max(1, math.ceil(5.0 / spacing)),
    }


def mesh_topics_enabled(names):
    """Directional mesh topics for C-SLAM peer traffic iff SWARMDECK_MESH is
    1 (the simulator; hardware has no relay). The relay addresses C-SLAM
    robot index N as ``robot_N``."""
    if os.environ.get("SWARMDECK_MESH") != "1":
        return False
    for index, name in enumerate(names):
        if name != f"robot_{index}":
            raise ValueError(
                f"mesh peer {index} is named {name!r}, not 'robot_{index}'; "
                "the mesh relay addresses C-SLAM peers by index"
            )
    return True


def generate_launch_description():
    mission = str(UUID(os.environ["SWARMDECK_MISSION_ID"]))
    names = json.loads(os.environ["SWARMDECK_PEER_NAMES"])
    index = int(os.environ["SWARMDECK_PEER_INDEX"])
    robot = names[index]
    mesh_topics = mesh_topics_enabled(names)
    peer_domain = int(os.environ["ROS_DOMAIN_ID"])
    sensor_domain = int(os.environ.get("SWARMDECK_SENSOR_DOMAIN_ID", peer_domain))
    if not 1 <= peer_domain <= 232:
        raise ValueError("Use a dedicated nonzero ROS_DOMAIN_ID for each mission")
    if not 0 <= sensor_domain <= 232:
        raise ValueError("SWARMDECK_SENSOR_DOMAIN_ID must be between 0 and 232")
    ns = (os.environ.get("SWARMDECK_SENSOR_NAMESPACE") or robot).strip("/")
    sim_time = os.environ.get("SWARMDECK_USE_SIM_TIME", "false").lower() == "true"
    capture_provider = (
        os.environ.get("SWARMDECK_CAPTURE_PROVIDER", "unknown").strip().lower()
    )
    capture_provenance_topic = os.environ.get(
        "SWARMDECK_CAPTURE_PROVENANCE_TOPIC",
        f"/{ns}/scan/capture_provenance" if capture_provider == "simulation" else "",
    )
    # Peer-body masking is opt in. Hardware profiles leave SWARMDECK_PEER_BODY_MASK
    # unset because no hardware deployment guarantees a peer pose in a frame
    # shared with the capture; the simulation overlay sets it, along with the
    # platform each robot is, which the simulation launcher resolves from the
    # scenario config.
    peer_body_mask = (
        os.environ.get("SWARMDECK_PEER_BODY_MASK", "false").strip().lower() == "true"
    )
    from swarmdeck_peer.depth_capture import depth_enabled

    depth_platform = json.loads(os.environ.get("SWARMDECK_PEER_PLATFORMS") or "{}").get(
        robot, os.environ.get("SWARMDECK_DEPTH_PLATFORM", "unknown")
    )
    depth_active = depth_enabled(
        os.environ.get("SWARMDECK_DEPTH_ENABLED", "false").lower() == "true",
        depth_platform,
    )
    depth_env = os.environ if depth_active else {}
    config = "/cslam_ws/install/swarmdeck_cslam/share/swarmdeck_cslam/config/cslam_lidar.yaml"
    # Inter-robot closures merge the fleet into one component. They were
    # switched off on 2026-09-16 over a suspected 0.3 m vertical bias between
    # platforms; re-measured on 2026-09-19 the floors of a Spot, two Bunkers
    # and a Scout coincide within 3 to 6 cm in the merged frame (the 0.3 m was
    # the base-frame height difference), and what broke navigation under
    # merges was solver adoption churn and a planner grid point budget, both
    # fixed on their own. The default stays off for deployments that have not
    # measured their own fleet; SWARMDECK_INTER_ROBOT_CLOSURES=true enables
    # them (benchbot runs with them on).
    inter_robot_closures = (
        os.environ.get("SWARMDECK_INTER_ROBOT_CLOSURES", "false").strip().lower()
        == "true"
    )
    inter_robot_overrides = (
        {} if inter_robot_closures else {"frontend.inter_robot_loop_closure_budget": 0}
    )
    hardware_closure_overrides = (
        {
            "frontend.registration_min_inliers": 28,
            "frontend.registration_min_overlap": 0.52,
            "frontend.similarity_threshold": 0.75,
            "frontend.inter_robot_closure_quota": 10,
            "frontend.inter_robot_closure_window_s": 60.0,
            "frontend.inter_robot_closure_separation_m": 3.0,
            "backend.inter_robot_gate.pcm_min_separation_m": 2.5,
            "backend.inter_robot_gate.max_translation_error_m": 5.0,
        }
        if (capture_provider != "simulation" and inter_robot_closures)
        else {}
    )
    # A simulated closure may disagree with the odometry between its two
    # keyframes by 1 m, by 0.5 % of the path between them beyond 200 m, and
    # never by more than 3 m (the gate takes 5 sigma). Derived from the
    # scenarios' stated drift (simulation.odometry_drift_percent 0.2): its
    # 99th percentile is 0.28 m under 200 m of path, 1.56 m at 300-400 m,
    # 2.9 m at 800-1000 m; the slides seen are 1.1-2.6 m at 4-250 m of path,
    # the tunnel-tile aliases 5 m and more. Hardware keeps the YAML's 0.10
    # until qualified. ROS simulated time alone may mean a hardware bag replay.
    # See docs/operations/known-issues.md#folded-c-slam-maps-in-repetitive-tunnels.
    odometry_overrides = (
        {
            "frontend.registration_odom_translation_floor_m": 0.2,
            "frontend.registration_odom_translation_sigma_per_m": 0.001,
            "frontend.registration_odom_max_translation_error_m": 3.0,
        }
        if capture_provider == "simulation"
        else {}
    )
    keyframe_overrides = simulation_keyframe_overrides(capture_provider)
    store_root = Path(os.environ.get("SWARMDECK_MAP_STORE", "/maps"))
    # Startup is the one point guaranteed to run before any node opens this
    # peer's stores: reclaim old missions under store_root and fold back the
    # geometry store's WAL from the previous run. The checkpoint must run
    # before claim_map_epoch, which points the `geometry` link at a new,
    # empty run directory; until then the link still names the previous
    # run's store. A first launch has no link, and checkpoint_wal skips a
    # missing or dangling path.
    garbage_collect_missions(
        store_root,
        mission,
        keep_recent=int(
            os.environ.get("SWARMDECK_MISSION_GC_KEEP_RECENT", DEFAULT_KEEP_RECENT)
        ),
        dry_run=os.environ.get("SWARMDECK_MISSION_GC_DRY_RUN", "false").strip().lower()
        == "true",
    )
    checkpoint_wal(store_root / mission / robot / "geometry" / "mapping.sqlite3")
    map_epoch = claim_map_epoch(
        store_root, mission, robot, minimum=reset_minimum(mission, robot)
    )
    run_id = robot_run_id(mission, robot, map_epoch)
    common = [
        config,
        {
            "robot_id": index,
            "max_nb_robots": len(names),
            "use_sim_time": sim_time,
            "swarmdeck.mission_id": mission,
            "swarmdeck.map_epoch": map_epoch,
            "swarmdeck.mesh_topics": mesh_topics,
            "swarmdeck.epoch_state_path": str(
                store_root / mission / robot / "peer-epochs"
            ),
            "frontend.odom_topic": f"/r{index}/normalized_odom",
            "frontend.pointcloud_topic": f"/r{index}/normalized_cloud",
            "frontend.keyframe_odom_min_subscribers": 3,
            "frontend.keyframe_pointcloud_min_subscribers": 2,
            **hardware_closure_overrides,
            **inter_robot_overrides,
            **odometry_overrides,
            **keyframe_overrides,
            "backend.use_simulation_model": capture_provider == "simulation",
            "backend.max_waiting_time_sec": 30,
            # Correction TF is owned by the downstream solution adapter. The
            # experimental upstream reference-frame TF is never a second authority.
            "backend.enable_broadcast_tf_frames": False,
            "visualization.enable": False,
        },
    ]
    bridge = Node(
        package="swarmdeck_peer",
        executable="cslam_bridge.py",
        name="onboard_mapper",
        namespace=f"r{index}",
        parameters=[
            {
                "robot_id": robot,
                "robot_index": index,
                "robot_names": json.dumps(names),
                "mission_id": mission,
                "map_epoch": map_epoch,
                "run_id": run_id,
                "swarmdeck.mesh_topics": mesh_topics,
                "sensor_namespace": ns,
                "sensor_domain_id": sensor_domain,
                "use_sim_time": sim_time,
                "base_frame": os.environ.get("SWARMDECK_BASE_FRAME", f"{ns}/base_link"),
                "odom_frame": os.environ.get("SWARMDECK_ODOM_FRAME", f"{ns}/odom"),
                "cloud_topic": os.environ.get(
                    "SWARMDECK_CLOUD_TOPIC", f"/{ns}/scan/points"
                ),
                "capture_provider": capture_provider,
                "capture_provenance_topic": capture_provenance_topic,
                "color_topic": os.environ.get("SWARMDECK_COLOR_TOPIC")
                or f"/{ns}/camera/image",
                "depth_topic": os.environ.get("SWARMDECK_DEPTH_TOPIC")
                or f"/{ns}/camera/depth_image",
                "color_info_topic": os.environ.get("SWARMDECK_COLOR_INFO_TOPIC")
                or f"/{ns}/camera/camera_info",
                "depth_info_topic": os.environ.get("SWARMDECK_DEPTH_INFO_TOPIC", ""),
                "color_frame": os.environ.get("SWARMDECK_COLOR_FRAME", ""),
                "color_frame_convention": os.environ.get(
                    "SWARMDECK_COLOR_FRAME_CONVENTION"
                )
                or ("body" if capture_provider == "simulation" else "optical"),
                "depth_enabled": os.environ.get(
                    "SWARMDECK_DEPTH_ENABLED",
                    "false",
                ).lower()
                == "true",
                "depth_platform": os.environ.get("SWARMDECK_DEPTH_PLATFORM", "unknown"),
                "depth_stride": int(depth_env.get("SWARMDECK_DEPTH_STRIDE", "8")),
                "depth_min_m": float(depth_env.get("SWARMDECK_DEPTH_MIN_M", "0.15")),
                "depth_range_m": float(depth_env.get("SWARMDECK_DEPTH_RANGE_M", "3.5")),
                "depth_hz": float(depth_env.get("SWARMDECK_DEPTH_HZ", "2.0")),
                "depth_max_pose_age_s": float(
                    depth_env.get("SWARMDECK_DEPTH_MAX_POSE_AGE_S", "0.1")
                ),
                "max_stored_raw_capture_points": int(
                    os.environ.get("SWARMDECK_MAX_STORED_RAW_CAPTURE_POINTS", "4096")
                ),
                "peer_body_mask": peer_body_mask,
                "peer_platforms": os.environ.get("SWARMDECK_PEER_PLATFORMS") or "{}",
                "peer_pose_topic_template": os.environ.get(
                    "SWARMDECK_PEER_POSE_TOPIC_TEMPLATE"
                )
                or "/{robot}/ground_truth",
                "peer_pose_frame": os.environ.get("SWARMDECK_PEER_POSE_FRAME")
                or "world",
                "peer_mask_pose_tolerance_s": float(
                    os.environ.get("SWARMDECK_PEER_MASK_POSE_TOLERANCE_S") or "0.05"
                ),
                "peer_mask_margin_m": float(
                    os.environ.get("SWARMDECK_PEER_MASK_MARGIN_M") or "0.15"
                ),
                "tf_topic": os.environ.get("SWARMDECK_TF_TOPIC", f"/{ns}/tf"),
                "tf_static_topic": os.environ.get(
                    "SWARMDECK_TF_STATIC_TOPIC", f"/{ns}/tf_static"
                ),
                "server_url": os.environ.get("SWARMDECK_SERVER_URL", ""),
                "store_root": str(store_root),
            }
        ],
        remappings=[
            ("/tf", os.environ.get("SWARMDECK_TF_TOPIC", f"/{ns}/tf")),
            (
                "/tf_static",
                os.environ.get("SWARMDECK_TF_STATIC_TOPIC", f"/{ns}/tf_static"),
            ),
        ],
        output="screen",
    )
    frontends = [
        Node(
            package="cslam",
            executable=executable,
            namespace=f"r{index}",
            parameters=common,
            output="screen",
        )
        for executable in (
            "lidar_handler_node.py",
            "loop_closure_detection_node.py",
            "pose_graph_manager",
        )
    ]
    nodes = [bridge, *frontends]
    # Exit the entire peer if any authority dies. Auto-respawning only a
    # frontend would reuse keyframe IDs in the live distributed graph.
    exits = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=node,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(
                            reason="peer authority exited; fresh map epoch required"
                        )
                    )
                ],
            )
        )
        for node in nodes
    ]
    return LaunchDescription(
        [*exits, bridge, TimerAction(period=3.0, actions=frontends)]
    )
