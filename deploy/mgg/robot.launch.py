"""Run one MGG planner/PCI against a continuous robot navigation frame."""

from pathlib import Path
import json
import os
import re
import sys
import uuid

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The repository (or image) root holding the shared `adapters` namespace
# package: /app in the MGG image, the mounted checkout on a robot.
_ROOT = str(Path(__file__).resolve().parents[2])
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

# Every planner publishes its global roadmap to one shared topic and reads the
# others' from it, dropping its own (upstream's mgg_argos swarm launch).
ROADMAP_TOPIC = "/mgg/graphs"
ROADMAP_REMAPS = [
    ("neighbour_graph_out", ROADMAP_TOPIC),
    ("neighbour_graph_in", ROADMAP_TOPIC),
]
# MGG's fleet auction: every planner publishes its bids and awards to one
# shared topic each and reads its peers' from it, as it does roadmaps. MGG
# creates these publishers and subscriptions only with fleet.enabled.
TOUR_BID_TOPIC = "/mgg/tour_bids"
TOUR_AWARD_TOPIC = "/mgg/tour_awards"
TOUR_REMAPS = [
    ("tour_bid_out", TOUR_BID_TOPIC),
    ("tour_bid_in", TOUR_BID_TOPIC),
    ("tour_award_out", TOUR_AWARD_TOPIC),
    ("tour_award_in", TOUR_AWARD_TOPIC),
]
# Radius of each terrain no-go zone SwarmDeck publishes on no_go_zones
# (MGG's own default, pinned here). The adapter's
# terrain_exclusions.DEFAULT_NO_GO_REACH_M must cover it plus the largest
# planning footprint's half-diagonal (tests/deployment/test_mgg_launch.py).
NO_GO_RADIUS_M = 1.5
# Where the v2 local planner (mgg_local_planner_node) runs, under <robot>/mgg:
# the planner reads its status at local_planner/status. Its guidance and
# no-go inputs are remapped up to the planner's <robot>/mgg topics.
LOCAL_PLANNER_NAMESPACE = "local_planner"


# Stable P2 eligibility bits, distinct from the local planner's ground/air
# motion model. Hardware product names share their physical platform's bit.
COVERAGE_TYPES = {
    "bunker": 0,
    "agilex_bunker": 0,
    "botman": 0,
    "aslan": 0,
    "scout_mini": 1,
    "scout-mini": 1,
    "spot": 2,
    "boston_dynamics_spot": 2,
    "drone": 3,
}


def coverage_type_for_platform(platform):
    try:
        return COVERAGE_TYPES[platform]
    except (KeyError, TypeError):
        raise ValueError(f"Unsupported coverage robot platform: {platform!r}") from None


def map_backend_parameters(robot):
    backend = os.environ.get("SWARMDECK_MGG_MAP_BACKEND", "mola_snapshot")
    if backend != "mola_snapshot":
        raise ValueError("SWARMDECK_MGG_MAP_BACKEND must be mola_snapshot")
    mission = os.environ.get("SWARMDECK_MISSION_ID", "")
    if str(uuid.UUID(mission)) != mission:
        raise ValueError("MOLA graph planning requires a canonical mission UUID")
    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]*", robot):
        raise ValueError("MOLA graph planning requires a simple robot ID")
    root = Path(os.environ.get("SWARMDECK_MAPS_ROOT", "/maps"))
    if not root.is_absolute():
        raise ValueError("SWARMDECK_MAPS_ROOT must be absolute")
    peer = root / mission / robot
    return {
        "map.backend": backend,
        "map.mola.peer_root": str(peer / "planning"),
        "map.resolution": 0.20,
        # The robot's keyframes, where the bridge writes them
        # (autonomy.map_epochs.GRAPH_SOLUTION_FILE): MGG would otherwise look
        # in the planning product directory, for a robot named "planning",
        # and have neither a standing start nor a roadmap rebuild.
        "roadmap_rebuild.graph_solution": str(peer / "graph_solution.json"),
        "roadmap_rebuild.robot_id": robot,
    }


def _env_flag(name, default):
    value = os.environ.get(name)
    if value is None or value == "":
        return default
    if value.lower() in ("1", "true", "yes", "on"):
        return True
    if value.lower() in ("0", "false", "no", "off"):
        return False
    raise ValueError(f"Invalid {name}: {value!r}")


def omniplanner_node(ns, frame, odom, tf_remaps, common, overrides):
    """OmniPlanner on this robot's MOLA map, with the robot's own geometry."""
    from ament_index_python.packages import get_package_share_directory

    config = (
        Path(get_package_share_directory("gbplanner"))
        / "config/swarmdeck/omniplanner.yaml"
    )
    size = overrides.get("RobotParams.size", [1.0, 1.0, 0.4])
    mine = {
        "PlanningParams.global_frame_id": frame,
        "RobotParams.size": size,
        # Samples sit this high over the floor: the robot box (2 x base
        # height) clears the floor voxels by 0.2 m, as upstream's 0.3 m does.
        "PlanningParams.max_ground_height": size[2] / 2.0 + 0.2,
        "PlanningParams.robot_height": size[2] / 2.0,
        "map.mola.peer_root": overrides["map.mola.peer_root"],
        "map.resolution": overrides["map.resolution"],
    }
    for key in (
        "RobotParams.size_extension",
        "BoundedSpaceParams.Global.min_val",
        "BoundedSpaceParams.Global.max_val",
        "PlanningParams.max_inclination",
        "PlanningParams.v_max",
    ):
        if key in overrides:
            mine[key] = overrides[key]
    for key in ("fov", "center_offset"):
        if f"SensorParams.VLP16.{key}" in overrides:
            mine[f"SensorParams.OS064.{key}"] = overrides[f"SensorParams.VLP16.{key}"]
    return Node(
        package="gbplanner",
        executable="omniplanner_node",
        namespace=ns,
        parameters=[str(config), common, mine],
        remappings=tf_remaps + [("odometry", odom)],
        output="screen",
    )


def robot_nodes(
    robot,
    frame,
    odom,
    tf,
    tf_static,
    params,
    sim_time,
    robot_index=1,
    size=None,
    planner_overrides=None,
    peers=(),
    robot_poses="cslam",
    cloud_topic=None,
    aerial_local_planner=False,
    local_planner_overrides=None,
    depth_topic=None,
    camera_info_topic=None,
    depth_frame_convention=None,
):
    """One robot's MGG planner and PCI. With `peers`, the planner shares its
    roadmap with theirs on ROADMAP_TOPIC, placed by robot_poses.py from the
    `robot_poses` source (robot_poses.SOURCES).

    A ground robot also runs MGG's local planner on its raw scan,
    `cloud_topic` or /<robot>/scan/points; an aerial planner runs its own
    viewpoint selector on the drone's odometry-frame scan,
    /<robot>/scan/points_odom and /<robot>/scan/origin_odom, and the local
    planner too with `aerial_local_planner` (fleet.drone.planner: mgg)."""
    template = os.environ.get("SWARMDECK_PLANNING_FRAME_TEMPLATE")
    if template is not None:
        if template.count("{robot}") != 1:
            raise ValueError("Invalid SWARMDECK_PLANNING_FRAME_TEMPLATE")
        frame = template.replace("{robot}", robot).lstrip("/")
        if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_/-]*", frame):
            raise ValueError("Invalid SWARMDECK_PLANNING_FRAME_TEMPLATE")
    ns = f"{robot}/mgg"
    common = {"use_sim_time": sim_time}
    tf_remaps = [("/tf", tf), ("/tf_static", tf_static)]
    overrides = {
        "PlanningParams.global_frame_id": frame,
        "PlanningParams.robot_id": robot_index,
        # The keyframe map carves free space at keyframes only, so a parked
        # robot's body volume is mostly unobserved until it moves; admit
        # lattice cells over mapped ground whose body volume is partly
        # unknown (known occupied volume still rejects), as the qualified
        # simulation policy did before the ros2 port.
        "allow_unknown_lattice_body": sim_time,
        # Other robots' roadmaps are placed with live inter-robot transforms
        # from robot_poses.py, never the parameter file's static offsets
        # (all zero in bistro.yaml). The offsets name only robot id 0, which
        # no planner has, so an MGG without the topic source merges nothing.
        "neighbour_pose_source": "topic",
        "neighbour_offsets": [0.0, 0.0, 0.0, 0.0],
        # MGG's frontier tour (on) and its fleet auction (off until SwarmDeck
        # stops leasing MGG exploration targets). SWARMDECK_MGG_TOUR=0 runs a
        # tour-off baseline; SWARMDECK_MGG_FLEET=1 turns the auction on.
        "tour.enabled": _env_flag("SWARMDECK_MGG_TOUR", True),
        "fleet.enabled": _env_flag("SWARMDECK_MGG_FLEET", False),
        "PlanningParams.no_go_radius_m": NO_GO_RADIUS_M,
    }
    overrides.update(planner_overrides or {})
    overrides.update(map_backend_parameters(robot))
    if size:
        overrides["RobotParams.size"] = size
    aerial = overrides.get("RobotParams.type") == "kAerialRobot"
    selector_remaps = []
    if aerial:
        selector_remaps = [
            ("scan_points", f"/{robot}/scan/points_odom"),
            ("scan_origin", f"/{robot}/scan/origin_odom"),
        ]
    # SWARMDECK_GROUND_PLANNER=omniplanner: OmniPlanner (gbplanner3, ROS 2
    # fork) chooses exploration targets; MGG's global planner routes to them
    # and MGG's local planner drives, as for its own targets.
    omni = (
        not aerial
        and os.environ.get("SWARMDECK_GROUND_PLANNER", "mgg") == "omniplanner"
    )
    explore_source = {"explore.target_source": "omniplanner"} if omni else {}
    nodes = [
        Node(
            package="mgg_ros",
            executable="mggplanner_node",
            namespace=ns,
            respawn=True,
            respawn_delay=2.0,
            parameters=[params, common, {**overrides, **explore_source}],
            remappings=tf_remaps
            + [("odometry", odom)]
            + ROADMAP_REMAPS
            + TOUR_REMAPS
            + selector_remaps,
        ),
        Node(
            package="mgg_pci",
            executable="mgg_pci_node",
            namespace=ns,
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                common,
                {
                    "world_frame": frame,
                    "bootstrap_distance": 0.0,
                    "external_path_execution": True,
                },
            ],
            remappings=tf_remaps + [("odometry", odom)],
        ),
    ]
    if omni:
        nodes.append(omniplanner_node(ns, frame, odom, tf_remaps, common, overrides))
    if not aerial or aerial_local_planner:
        depth_enabled = (
            sim_time or bool(depth_topic and camera_info_topic)
        ) and not aerial
        depth_convention = depth_frame_convention or ("body" if sim_time else "optical")
        if (
            sim_time
            and not depth_topic
            and os.getenv("SWARMDECK_SIM_PLANNER_DEPTH") == "1"
        ):
            depth_topic = f"/{robot}/camera/planner_depth"
        if (
            sim_time
            and not cloud_topic
            and os.getenv("SWARMDECK_SIM_PLANNER_CLOUD") == "1"
        ):
            cloud_topic = f"/{robot}/scan/planner_points"
        nodes.append(
            Node(
                package="mgg_ros",
                executable="mgg_local_planner_node",
                # Its node name is the planner's, so it reads the same
                # /**/mggplanner_node parameter file; the namespace keeps
                # the two apart.
                namespace=f"{ns}/{LOCAL_PLANNER_NAMESPACE}",
                respawn=True,
                respawn_delay=2.0,
                parameters=[
                    params,
                    common,
                    overrides,
                    {
                        "depth.enabled": depth_enabled,
                        "depth.frame_convention": depth_convention,
                        "scan_min_period_s": 0.25,
                        **(local_planner_overrides or {}),
                    },
                ],
                remappings=tf_remaps
                + [
                    ("pointcloud", cloud_topic or f"/{robot}/scan/points"),
                    ("depth_image", depth_topic or f"/{robot}/camera/depth_image"),
                    (
                        "camera_info",
                        camera_info_topic or f"/{robot}/camera/camera_info",
                    ),
                    ("odometry", odom),
                    ("global_guidance", f"/{ns}/global_guidance"),
                    ("no_go_zones", f"/{ns}/no_go_zones"),
                ],
            )
        )
    if peers:
        robot_poses_kwargs = {
            "cmd": [
                "python3",
                str(Path(__file__).with_name("robot_poses.py")),
                "--robot",
                robot,
                "--peers",
                json.dumps(list(peers)),
                "--robot-poses",
                robot_poses,
            ],
            "name": f"{robot}_robot_poses",
            "output": "screen",
        }
        peer_dds_profile = os.environ.get("SWARMDECK_PEER_DDS_PROFILE", "").strip()
        if peer_dds_profile and os.environ.get("SWARMDECK_PEER_DOMAIN_ID", "").strip():
            robot_poses_kwargs["additional_env"] = {
                "FASTRTPS_DEFAULT_PROFILES_FILE": peer_dds_profile
            }
        nodes.append(ExecuteProcess(**robot_poses_kwargs))
    return nodes


def setup(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    platform = get("robot_type")
    coverage = (
        {}
        if not platform
        else {
            "RobotParams.coverage_type": coverage_type_for_platform(platform),
            "RobotParams.type": (
                "kAerialRobot"
                if coverage_type_for_platform(platform) == 3
                else "kGroundRobot"
            ),
        }
    )
    return robot_nodes(
        get("robot"),
        get("navigation_frame"),
        get("odom"),
        get("tf"),
        get("tf_static"),
        get("params"),
        get("use_sim_time") == "true",
        planner_overrides=coverage,
    )


def generate_launch_description():
    defaults = {
        "robot": "robot_0",
        "robot_type": "",  # Unspecified legacy direct launch is not P2 eligible.
        "navigation_frame": "odom",
        "odom": "/odom",
        "tf": "/tf",
        "tf_static": "/tf_static",
        "use_sim_time": "false",
    }
    return LaunchDescription(
        [DeclareLaunchArgument("params")]
        + [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
