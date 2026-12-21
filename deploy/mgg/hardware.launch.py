"""Run one onboard MGG instance using the robot adapter's configuration."""

import importlib.util
import json
import math
import os
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess


def _base_height_m(config) -> float | None:
    base_h = config.get("base_height_m")
    if base_h is not None and float(base_h) > 0.0:
        return float(base_h)
    lidar_h = config.get("lidar_height_m")
    if lidar_h is not None and float(lidar_h) > 0.0:
        return float(lidar_h)
    return None


def _self_mask_box_arg(config):
    footprint = config.get("footprint")
    if not footprint:
        return ""
    xs, ys = zip(*footprint)
    margin = 0.06
    xmin, xmax = min(xs) - margin, max(xs) + margin
    ymin, ymax = min(ys) - margin, max(ys) + margin
    base_h = _base_height_m(config)
    if base_h is not None:
        zmin = -(base_h - 0.10)
        zmax = 0.35
    else:
        height = float(config["exploration"]["planner"]["body_height_m"])
        zmin, zmax = -height / 2.0, height / 2.0
    return f"{xmin:.3f},{xmax:.3f},{ymin:.3f},{ymax:.3f},{zmin:.3f},{zmax:.3f}"


def _planning_body_height(config) -> float:
    height = float(config["exploration"]["planner"]["body_height_m"])
    lidar_h = config.get("lidar_height_m")
    if lidar_h is not None and float(lidar_h) > 0.45:
        return min(height, 0.25)
    return height


def _initial_ground_reach(config) -> float:
    lidar_h = float(config["lidar_height_m"])
    height = float(config["exploration"]["planner"]["body_height_m"])
    xs, ys = zip(*config["footprint"])
    vfov_deg = (config.get("lidar") or {}).get("vertical_fov_deg")
    if vfov_deg is not None and 0.0 < float(vfov_deg) < 180.0:
        vfov_blind = lidar_h / math.tan(math.radians(float(vfov_deg) / 2.0))
    else:
        vfov_blind = 1.6
    if lidar_h > height:
        max_reach = max(abs(min(xs)), abs(max(xs)), abs(min(ys)), abs(max(ys)))
        deck_shadow = max_reach * lidar_h / (lidar_h - height)
    else:
        deck_shadow = 0.0
    center_x = abs((max(xs) + min(xs)) / 2.0)
    turn_r = 0.5 * math.hypot(max(xs) - min(xs), max(ys) - min(ys))
    turn_reach = center_x + turn_r + 0.20
    required = max(vfov_blind, deck_shadow, turn_reach) + 0.20
    reach = math.ceil(required / 0.40) * 0.40
    return max(0.8, min(1.6, reach))


def _max_ground_height(config) -> float:
    robot_height = _planning_body_height(config)
    lidar_h = config.get("lidar_height_m")
    if lidar_h is not None and float(lidar_h) > 0.0:
        # Keep center_offset.z at 0.0 so endpointBodyStatus, turnCenter, and
        # getProjectedEdgeStatus agree, and lift max_ground_height to lidar_h
        # so the collision box stays centered on the lidar plane—above the
        # chassis deck shadow and below the upper blind cone.
        return max(robot_height / 2.0 + 0.15 + 0.175, float(lidar_h))
    return robot_height / 2.0 + 0.175


def _odom_z_offset(config) -> float:
    base_h = _base_height_m(config)
    height = _planning_body_height(config)
    if base_h is not None:
        # MGG's LocalPlanningCore::anchorOf() and localRouteRoot() add
        # (max_ground_height - robot.size.z / 2) to incoming odometry, so
        # MGG expects odometry at (floor_z + robot.size.z / 2).
        return -(base_h - height / 2.0)
    return 0.0


def hardware_settings(config):
    exploration = config["exploration"]
    planner = exploration["planner"]
    footprint = config["footprint"]
    xs, ys = zip(*footprint)
    robot_height = _planning_body_height(config)
    lidar_h = config.get("lidar_height_m")
    center_z = 0.0
    if lidar_h is not None and float(lidar_h) > 0.0:
        lidar_h = float(lidar_h)
    else:
        lidar_h = None
    max_ground_height = _max_ground_height(config)
    settings = {
        "RobotParams.size": [max(xs) - min(xs), max(ys) - min(ys), robot_height],
        "RobotParams.center_offset": [
            (max(xs) + min(xs)) / 2,
            (max(ys) + min(ys)) / 2,
            center_z,
        ],
        "PlanningParams.robot_height": robot_height,
        "PlanningParams.max_ground_height": max_ground_height,
        "BoundedSpaceParams.Global.min_val": planner["bounds_min"],
        "BoundedSpaceParams.Global.max_val": planner["bounds_max"],
    }
    if lidar_h is not None:
        reach = _initial_ground_reach(config)
        local_res = float(planner.get("local_map_resolution_m", 0.20))
        settings["SensorParams.VLP16.mount_height"] = lidar_h
        settings["PlanningParams.max_step_height"] = float(
            planner.get("max_step_height_m", max(0.22, local_res + 0.02))
        )
        settings["hanging_root_edge_length_max"] = reach
        settings["PlanningParams.edge_length_max"] = max(1.2, reach)
        settings["local_map.resolution"] = local_res
        if planner.get("local_map_window_size_m") is not None:
            settings["local_map.window_size_m"] = [
                float(v) for v in planner["local_map_window_size_m"]
            ]
        if local_res < 0.18:
            settings["local_map.max_step_height"] = float(
                planner.get("local_max_step_height_m", round(local_res + 0.02, 4))
            )
        settings["ground_recheck_s"] = float(planner.get("ground_recheck_s", 0.05))
        if planner.get("min_observed_ground_fraction") is not None:
            settings["PlanningParams.min_observed_ground_fraction"] = float(
                planner["min_observed_ground_fraction"]
            )
        if lidar_h > 0.25:
            settings["BoundedSpaceParams.Local.min_val"] = [
                -8.0,
                -8.0,
                -(lidar_h + 0.6),
            ]
            settings["BoundedSpaceParams.GridGraphLocal.min_val"] = [
                -7.5,
                -7.5,
                -(lidar_h + 0.4),
            ]
    planning = config.get("planning") or {}
    if planning.get("max_inclination_rad") is not None:
        settings["PlanningParams.max_inclination"] = float(
            planning["max_inclination_rad"]
        )
    if planner.get("allow_unknown_lattice_body") is not None:
        settings["allow_unknown_lattice_body"] = bool(
            planner["allow_unknown_lattice_body"]
        )
    if planner.get("size_extension_m") is not None:
        ext = max(0.0, float(planner["size_extension_m"]))
        settings["RobotParams.size_extension"] = [ext, ext, 0.05]
    # Optional: the steepest sideways ground slope a route may cross. Absent,
    # MGG keeps its 18 degree default.
    if planner.get("max_cross_slope_deg") is not None:
        settings["PlanningParams.max_cross_slope"] = math.radians(
            float(planner["max_cross_slope_deg"])
        )
    # Optional: the steepest plane the ground under the footprint may form and
    # the largest step off it. Absent, MGG keeps both checks off (0).
    if planner.get("max_footprint_tilt_deg") is not None:
        settings["PlanningParams.max_footprint_tilt"] = math.radians(
            float(planner["max_footprint_tilt_deg"])
        )
    if planner.get("max_footprint_step_m") is not None:
        settings["PlanningParams.max_footprint_step"] = float(
            planner["max_footprint_step_m"]
        )
    if planner.get("max_footprint_cell_rise_m") is not None:
        settings["PlanningParams.max_footprint_cell_rise"] = float(
            planner["max_footprint_cell_rise_m"]
        )
    if planner.get("path_clearance_margin_m") is not None:
        settings["PlanningParams.path_clearance_margin"] = float(
            planner["path_clearance_margin_m"]
        )
    fence = config.get("local_motion_fence") or {}
    if fence.get("max_speed_mps") is not None:
        settings["PlanningParams.v_max"] = float(fence["max_speed_mps"])
    # Optional: whether a boxed-in robot may back straight out. Absent, MGG
    # allows it.
    if planner.get("departure_reverse_allowed") is not None:
        settings["PlanningParams.departure_reverse_allowed"] = bool(
            planner["departure_reverse_allowed"]
        )
    lidar = config.get("lidar") or {}
    if lidar.get("vertical_fov_deg") is not None:
        settings["SensorParams.VLP16.fov"] = [
            2 * math.pi,
            math.radians(float(lidar["vertical_fov_deg"])),
        ]
    return settings


def hardware_fleet(robot):
    """(MGG robot id, other robots) from SWARMDECK_PEER_NAMES (a JSON list).

    The merge keys roadmaps by the 1-based robot id, which is the robot's
    position in that list, and drops one carrying its own id. The others'
    roadmaps are placed with C-SLAM's estimates: a robot has no ground truth,
    so `cslam` is the only source here."""
    if (os.environ.get("SWARMDECK_ROBOT_POSES") or "cslam") != "cslam":
        raise ValueError("hardware roadmap sharing supports only cslam robot poses")
    names = json.loads(os.environ.get("SWARMDECK_PEER_NAMES") or "[]")
    if not isinstance(names, list) or not all(isinstance(n, str) for n in names):
        raise ValueError("SWARMDECK_PEER_NAMES must be a JSON list of robot names")
    index = names.index(robot) + 1 if robot in names else 1
    return index, [name for name in names if name != robot]


def generate_launch_description():
    here = Path(__file__).parent
    spec = importlib.util.spec_from_file_location("mgg_robot", here / "robot.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with open(os.environ["SWARMDECK_ROBOT_CONFIG"]) as stream:
        config = yaml.safe_load(stream)
    planner = config["exploration"]["planner"]
    topics = config["topics"]
    robot = os.environ["SWARMDECK_ROBOT_ID"]
    robot_index, peers = hardware_fleet(robot)
    cloud_topic = planner["cloud_topic"]
    odom_topic = topics["odom"]
    odom_z_offset = _odom_z_offset(config)
    extra_actions = []
    if config.get("base_frame") and config.get("footprint") and cloud_topic:
        filtered_topic = f"/{robot}/mgg/filtered_points"
        clean_topic = f"/{robot}/mgg/clean_points"
        provenance_topic = f"/{robot}/mgg/clean_points/capture_provenance"
        cmd = [
            "python3",
            str(here / "cloud_filter_sync.py"),
            "--input",
            cloud_topic,
            "--output",
            filtered_topic,
            "--clean-output",
            clean_topic,
            "--provenance-output",
            provenance_topic,
            "--nav-frame",
            config["navigation_frame"],
            "--base-frame",
            config["base_frame"],
            f"--self-box={_self_mask_box_arg(config)}",
            f"--stride={int(planner.get('cloud_stride', 4))}",
            f"--min-period-s={float(planner.get('cloud_min_period_s', 0.20)):.2f}",
            "--veil-jump-m=0.15",
        ]
        if abs(odom_z_offset) > 1e-6:
            mgg_odom_topic = f"/{robot}/mgg/odom"
            cmd.extend(
                [
                    "--odom-input",
                    odom_topic,
                    "--odom-output",
                    mgg_odom_topic,
                    f"--odom-z-offset={odom_z_offset:.4f}",
                    "--level-cloud",
                ]
            )
            odom_topic = mgg_odom_topic
        extra_actions.append(
            ExecuteProcess(
                cmd=cmd,
                name=f"{robot}_cloud_filter_sync",
                output="screen",
            )
        )
        cloud_topic = filtered_topic
    local_z_min = (
        -(float(config["lidar_height_m"]) + 0.4)
        if config.get("lidar_height_m")
        else -0.6
    )
    planner_cfg = (config.get("exploration") or {}).get("planner") or {}
    lattice_res = float(planner_cfg.get("local_lattice_resolution_m", 0.5))
    local_lattice_overrides = {
        "BoundedSpaceParams.GridGraphLocal.min_val": [-4.0, -4.0, local_z_min],
        "BoundedSpaceParams.GridGraphLocal.max_val": [4.0, 4.0, 0.3],
        "BoundedSpaceParams.GridGraphLocal.resolution": [lattice_res, lattice_res, 0.1],
        "PlanningParams.num_vertices_max": 350,
    }
    use_depth = bool(planner_cfg.get("use_depth_in_local_planner", True))
    depth_topic = (topics.get("camera_depth") or None) if use_depth else None
    camera_info_topic = (topics.get("camera_info") or None) if use_depth else None
    nodes = module.robot_nodes(
        robot,
        config["navigation_frame"],
        odom_topic,
        "/tf",
        "/tf_static",
        os.environ.get("MGG_PARAMS_FILE", str(here / "config/hardware.yaml")),
        False,
        robot_index=robot_index,
        planner_overrides={
            **hardware_settings(config),
            "RobotParams.coverage_type": module.coverage_type_for_platform(
                config["robot_type"]
            ),
        },
        peers=peers,
        robot_poses="cslam",
        cloud_topic=cloud_topic,
        depth_topic=depth_topic,
        camera_info_topic=camera_info_topic,
        depth_frame_convention="optical",
        local_planner_overrides=local_lattice_overrides,
    )
    return LaunchDescription(extra_actions + nodes)
