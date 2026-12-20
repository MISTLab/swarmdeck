"""MGG sidecar for the existing ARGoS fleet; never starts a simulator."""

import importlib.util
import math
import os
import re
import sys
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

MOLA_MAP_RESOLUTION_M = 0.2
# GridGraphLocal resolution in mgg_ros/config/bistro.yaml.
LATTICE_RESOLUTION_M = 0.5
MAX_INITIAL_GROUND_REACH_M = 5.0
# MGG's global space, in each robot's odom frame. It keeps exploration from
# wandering off into open space; it does not cost planning time. The
# procedural building is 26 m across; a mesh world is bounded by its arena.
DEFAULT_GLOBAL_BOUNDS = ([-60.0, -60.0, -3.0], [60.0, 60.0, 3.0])
# Steepest sideways ground slope a route edge may cross, per simulated
# platform. Spot is tall and narrow; wheeled and tracked robots take MGG's 18
# degree default. A ramp driven along its axis reads 0 and stays open.
MAX_CROSS_SLOPE_DEG = {"spot": 12.0}
DEFAULT_MAX_CROSS_SLOPE_DEG = 18.0
# Terrain limits per simulated platform: the steepest climb along an edge
# (max_inclination, degrees), the steepest plane the ground under the
# footprint may form (degrees) and the largest step off that plane (metres).
# Bunker 20/0.10 keeps all of the SubT ramp and refuses both run-5 rocks.
# Scout 25/0.08 keeps 99% of the ramp; no Scout limits refuse the run-5 Scout
# rock without closing the ramp. Spot may cross rock faces.
TERRAIN_LIMITS = {
    "scout_mini": {"max_inclination_deg": 27.0, "tilt_deg": 25.0, "step_m": 0.08},
    "bunker": {"max_inclination_deg": 27.0, "tilt_deg": 20.0, "step_m": 0.10},
    "spot": {"max_inclination_deg": 30.0, "tilt_deg": 25.0, "step_m": 0.25},
}
# Maximum rise between neighbouring support cells, not plane residual
# (0 disables it). A robot never drives over a rise it cannot climb: two
# neighbouring 0.2 m map cells under a Bunker or a Scout Mini may differ by no
# more than its steepest grade (max_inclination) rises over a cell plus the
# step its body climbs (RobotSpec.max_step_height): 0.2 tan 27 + 0.05 =
# 0.152 m for both. The rock a Scout drove onto and tipped to 55 degrees in
# fleet6-integ4-r1 rose 0.13-0.21 m over the floor on MGG's map, its edge
# cells 0.15-0.16 m over their neighbours on the tip spot, and 0.18-0.21 m
# over 0.4 m, which the step-and-grade rule (0.4 tan 27 = 0.204 m) admits.
# On the recorded maps of the SubT ramp, rubble, uncertified and crosswise
# spots a Bunker is refused no more cycles than without it (lane
# fleettip-20261118); its standing tilt (20 degrees) would leave 0.123 m,
# which refused it 222 more cycles at the ramp foot. Spot
# keeps its own, below its 0.30 m leg step: it keeps a smooth 15 degree ramp
# (0.054 m per 0.2 m cell) and 99.4 % of the mapped SubT ramps' edges.
LEGGED_CELL_RISE_M = {"spot": 0.25}


def max_footprint_cell_rise_m(platform, spec):
    if platform in LEGGED_CELL_RISE_M:
        return LEGGED_CELL_RISE_M[platform]
    grade = math.radians(TERRAIN_LIMITS[platform]["max_inclination_deg"])
    return MOLA_MAP_RESOLUTION_M * math.tan(grade) + spec.max_step_height


# MGG reads ground from 0.2 m voxels, so a rise under this is the map's own
# quantisation: its step tolerance, and the lift of its collision sweep over
# the floor (bistro.yaml, max_ground_height), follow the map and not what a
# platform climbs. A Bunker's or a Scout's 0.05 m climb limit
# (RobotSpec.max_step_height) is held per map cell by the cell rise above
# (Nav2's RPP does not check collisions: MGG certifies the path).
# Spot's step is higher than the tolerance, and is what it plans with.
MAP_STEP_TOLERANCE_M = 0.15
# Extra room a path end keeps from any wall. MGG already keeps a ground
# robot's path end its turning radius 0.5*hypot(L, W) plus 0.05 m from walls,
# and adds this margin on top. Every platform takes MGG's default.
VIEWPOINT_CLEARANCE_MARGIN_M = {"scout_mini": 0.1, "bunker": 0.1, "spot": 0.1}
# MGG's local planner may back a boxed-in robot out to turning room. The
# operator approved Spot, Bunker and Scout; each backs out along a path MGG
# marks reverse through the sim Nav2 RPP FollowReversePath (swarmdeck_nav
# nav2_params_v2.yaml).
DEPARTURE_REVERSE_ALLOWED = {"scout_mini": True, "bunker": True, "spot": True}
# The speed MGG costs a robot's fleet bids at (PlanningParams.v_max; bids are
# time since drone scout Task 17, and MGG refuses a planner without one). Only
# bids read it. Every simulated ground platform follows MGG's paths through the
# sim Nav2 RPP, desired_linear_vel 1.5 m/s (swarmdeck_nav nav2_params_v2.yaml).
GROUND_CRUISE_MPS = {"scout_mini": 1.5, "bunker": 1.5, "spot": 1.5}
# bistro.yaml's vertical link window (0.15 m beyond 1 m of home) is a ground
# robot's "another floor" rule: it refuses a drone's every climb (drone scout
# Task 17 C). Past edge_length_max it is inert; collision checks remain.
AERIAL_NEAREST_RANGE_Z_M = 100.0
# The v2 drone's viewpoint selector (exploration v2 phase 1b): its rolling
# window, x/y/z in m, on 0.2 m voxels, recentred vertically on the drone.
SELECTOR_WINDOW_SIZE_M = [20.0, 20.0, 8.0]
SELECTOR_RESOLUTION_M = 0.2
# The selector retires a goal for a continuation only within this much
# beyond the adapter's lookahead, where the adapter asks for it.
SELECTOR_HANDOVER_MARGIN_M = 0.5


GROUND_GAIN_ANGULAR_RESOLUTION_DEG = 7.5
GROUND_GAIN_MAX_RANGE_M = 10.0


def simulation_sensor_overrides(lidar):
    if lidar.rings <= 1 or not math.isfinite(lidar.vfov) or lidar.vfov <= 0.0:
        raise ValueError("MGG 3D exploration requires a qualified multi-ring lidar")
    return {
        "SensorParams.VLP16.fov": [2.0 * math.pi, 2.0 * lidar.vfov],
        "SensorParams.VLP16.rotations": [0.0, 0.0, 0.0],
    }


def aerial_overrides(spec, drone, sensor_overrides, bounds_min, bounds_max):
    """MGG's aerial mode for a drone: 3D exploration paths, none of the
    ground-only checks (terrain, turn room, departures, unobserved ground).
    `drone` is the session's DroneConfig, as the adapter resolves it: MGG's
    home for a drone that starts landed is its take-off height over the
    pad, where the take-off climbs to and Return Home flies back to.
    """
    return {
        "RobotParams.type": "kAerialRobot",
        "PlanningParams.v_max": spec.flight.cruise_mps,
        "PlanningParams.v_homing_max": spec.flight.cruise_mps,
        "PlanningParams.yaw_rate_max": spec.flight.max_yaw_rate_rps,
        "PlanningParams.nearest_range_z": AERIAL_NEAREST_RANGE_Z_M,
        "aerial_home_height_m": drone.takeoff_height_m,
        "SensorParams.VLP16.center_offset": [spec.lidar_x, 0.0, spec.lidar_z],
        **sensor_overrides,
        "BoundedSpaceParams.Global.min_val": bounds_min,
        "BoundedSpaceParams.Global.max_val": bounds_max,
    }


def viewpoint_selector_overrides(drone, max_yaw_rate_rps):
    """The v2 drone planner's viewpoint_selector.* parameters for `drone`,
    the session's DroneConfig. Goals keep base_link inside the height band
    over the ground, less the scouting margins (the adapter's band clamp),
    and DWELL_CLEARANCE_M from walls. Flight time is scored at the cruise
    speed and `max_yaw_rate_rps`, the platform's yaw-rate limit."""
    from adapters.drone_config import DWELL_CLEARANCE_M, SCOUT_BAND_MARGIN_M
    from adapters.ego_route import lookahead_distance_m

    low, high = drone.height_band_m
    base = drone.base_height_m
    handover = lookahead_distance_m(drone.cruise_mps) + SELECTOR_HANDOVER_MARGIN_M
    return {
        "viewpoint_selector.window_size_m": list(SELECTOR_WINDOW_SIZE_M),
        "viewpoint_selector.resolution": SELECTOR_RESOLUTION_M,
        "viewpoint_selector.follow_vertical": True,
        "viewpoint_selector.band_low_m": low + base + SCOUT_BAND_MARGIN_M,
        "viewpoint_selector.band_high_m": high + base - SCOUT_BAND_MARGIN_M,
        "viewpoint_selector.dwell_clearance_m": DWELL_CLEARANCE_M,
        "viewpoint_selector.allow_transit_viewpoints": True,
        "viewpoint_selector.allow_vertical_viewpoints": True,
        "viewpoint_selector.handover_distance_m": handover,
        # Goals shorter than the braking distance keep the drone braking and
        # accelerating; prefer ones at least 7 m away to sustain cruise speed.
        "viewpoint_selector.min_goal_distance_m": max(handover, 7.0),
        "viewpoint_selector.v_max_mps": drone.cruise_mps,
        "viewpoint_selector.yaw_rate_max_rps": max_yaw_rate_rps,
    }


def mola_initial_ground_reach(robot, lidar):
    sensor_height = robot.base_height + robot.lidar_z
    if not all(math.isfinite(v) for v in (sensor_height, lidar.vfov)):
        raise ValueError("MOLA initial ground reach requires finite sensor geometry")
    if sensor_height <= 0.0 or not 0.0 < lidar.vfov < math.pi / 2.0:
        raise ValueError("MOLA initial ground reach requires a downward 3D lidar")
    required = (
        abs(sensor_height / math.tan(lidar.vfov) - abs(robot.lidar_x))
        + MOLA_MAP_RESOLUTION_M
    )
    if required > MAX_INITIAL_GROUND_REACH_M:
        raise ValueError("MOLA lidar ground blind radius exceeds bounded reach")
    return math.ceil(required / LATTICE_RESOLUTION_M) * LATTICE_RESOLUTION_M


def simulation_robot_poses():
    """The inter-robot transform source for roadmap sharing: `cslam` (the
    default) or `ground_truth`, which only the simulation has."""
    source = os.environ.get("SWARMDECK_ROBOT_POSES") or "cslam"
    if source not in ("cslam", "ground_truth"):
        raise ValueError("SWARMDECK_ROBOT_POSES must be cslam or ground_truth")
    return source


def simulation_communication_range_m(config):
    """MGG peer graph sharing range for a simulation config.
    Follows simulation.mesh.range_m when set (e.g. 400 m in SubT worlds),
    or 0.0 (unlimited, matching hardware.yaml) when no mesh range is set."""
    mesh = (config.get("simulation") or {}).get("mesh") or {}
    range_m = mesh.get("range_m")
    if range_m is None:
        return 0.0
    value = float(range_m)
    if not math.isfinite(value) or value < 0.0:
        raise ValueError("simulation.mesh.range_m must be finite and >= 0")
    return value


def simulation_robot_prefix(fleet):
    prefix = fleet.get("robot_prefix", "robot_")
    if (
        not isinstance(prefix, str)
        or re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", prefix) is None
    ):
        raise ValueError(
            "fleet.robot_prefix must contain only ROS namespace characters"
        )
    return prefix


def global_bounds(config, robot):
    """MGG's global space for `robot`: its world's whole arena, in the robot's
    odom frame (the planner's world frame), which starts at the robot's spawn
    pose. The arena box is moved into that frame and re-boxed around its
    rotated corners."""
    from swarmdeck_sim.scenario.worlds import mesh_world

    world = mesh_world(config)
    if world is None:
        return DEFAULT_GLOBAL_BOUNDS
    size = [float(v) for v in world.arena_size.split(",")]
    center = [float(v) for v in world.arena_center.split(",")]
    starts = (config.get("map") or {}).get("start_poses") or {}
    start = starts.get(robot) or world.default_start_poses.get(robot) or {}
    sx, sy, sz = (float(start.get(k, 0.0)) for k in ("x", "y", "z"))
    yaw = float(start.get("yaw", 0.0))
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    corners = []
    for dx in (-0.5, 0.5):
        for dy in (-0.5, 0.5):
            x = center[0] + dx * size[0] - sx
            y = center[1] + dy * size[1] - sy
            corners.append((cos_y * x + sin_y * y, -sin_y * x + cos_y * y))
    low_z = center[2] - size[2] / 2.0 - sz
    high_z = center[2] + size[2] / 2.0 - sz
    return (
        [min(c[0] for c in corners), min(c[1] for c in corners), low_z],
        [max(c[0] for c in corners), max(c[1] for c in corners), high_z],
    )


def generate_launch_description():
    here = Path(__file__).parent
    spec = importlib.util.spec_from_file_location(
        "mgg_robot_launch", here / "robot.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    sys.path.insert(0, "/app/swarmdeck_ros/src")
    sys.path.insert(0, "/app/adapters/protocol")
    sys.path.insert(0, str(here.resolve().parents[1]))
    from adapters.drone_config import DroneConfig, mgg_aerial_box_side_m
    from swarmdeck_sim.scenario.spawn_fleet import (
        MGG_SIZE_EXTENSION_M,
        robot_lidar_spec,
        robot_types,
        robot_spec,
    )

    with open(os.environ.get("SWARMDECK_CONFIG", "/app/configs/4robot.yaml")) as stream:
        config = yaml.safe_load(stream)
    fleet = config["fleet"]
    count = int(os.environ.get("SWARMDECK_ROBOT_COUNT") or fleet["robot_count"])
    prefix = simulation_robot_prefix(fleet)
    platforms = robot_types(fleet, count, prefix)
    nodes = []
    params = "/opt/mgg/ros2/src/mgg_ros/config/bistro.yaml"
    names = [f"{prefix}{i}" for i in range(len(platforms))]
    robot_poses = simulation_robot_poses()
    comm_range_m = simulation_communication_range_m(config)
    # Ground planners ignore frontiers owned by aerial peers (lane
    # mgg-frontier): MGG's wire robot_id is the fleet index + 1.
    aerial_ids = [
        i + 1
        for i, platform in enumerate(platforms)
        if robot_spec(platform).flight is not None
    ]
    for i, platform in enumerate(platforms):
        robot = names[i]
        selected = os.environ.get("SWARMDECK_MGG_ROBOT")
        if selected and robot != selected:
            continue
        spec = robot_spec(platform)
        lidar = robot_lidar_spec(fleet, spec)
        sensor_overrides = simulation_sensor_overrides(lidar)
        bounds_min, bounds_max = global_bounds(config, robot)
        size = [spec.length, spec.width, 2 * spec.base_height]
        size_extension = MGG_SIZE_EXTENSION_M
        aerial_local_planner = False
        if spec.flight is not None:
            drone = DroneConfig.from_session(
                fleet, spec.flight, spec.footprint_radius, spec.base_height
            )
            overrides = aerial_overrides(
                spec, drone, sensor_overrides, bounds_min, bounds_max
            )
            aerial_local_planner = drone.planner == "mgg"
            overrides.update(
                viewpoint_selector_overrides(drone, spec.flight.max_yaw_rate_rps)
            )
            other_aerial_ids = [aid for aid in aerial_ids if aid != i + 1]
            if other_aerial_ids:
                overrides["aerial_peer_robot_ids"] = other_aerial_ids
            # The one clearance budget (adapters/drone_config.py, lane
            # drone-door): the square the footprint circumscribes, with no
            # extension on top; MGG sweeps it exactly on its map's grid.
            side = mgg_aerial_box_side_m(
                drone.footprint_radius_m, MOLA_MAP_RESOLUTION_M
            )
            size = [side, side, 2 * spec.base_height]
            size_extension = 0.0
        else:
            initial_ground_reach = mola_initial_ground_reach(spec, lidar)
            terrain = TERRAIN_LIMITS[platform]
            overrides = {
                "SensorParams.VLP16.center_offset": [spec.lidar_x, 0.0, spec.lidar_z],
                # Gain rays start at the lidar, this high over the ground
                # under each viewpoint.
                "SensorParams.VLP16.mount_height": spec.base_height + spec.lidar_z,
                **sensor_overrides,
                "PlanningParams.max_ground_height": spec.base_height
                + max(spec.max_step_height, MAP_STEP_TOLERANCE_M)
                + 0.175,
                "PlanningParams.max_step_height": max(
                    spec.max_step_height, MAP_STEP_TOLERANCE_M
                ),
                "PlanningParams.edge_length_max": initial_ground_reach,
                # The lidar's ground blind radius: the root may hang that far
                # from the first supported vertex at a standing start.
                "hanging_root_edge_length_max": initial_ground_reach,
                "BoundedSpaceParams.Global.min_val": bounds_min,
                "BoundedSpaceParams.Global.max_val": bounds_max,
                "PlanningParams.max_inclination": math.radians(
                    terrain["max_inclination_deg"]
                ),
                "PlanningParams.max_cross_slope": math.radians(
                    MAX_CROSS_SLOPE_DEG.get(platform, DEFAULT_MAX_CROSS_SLOPE_DEG)
                ),
                "PlanningParams.max_footprint_tilt": math.radians(terrain["tilt_deg"]),
                "PlanningParams.max_footprint_step": terrain["step_m"],
                "PlanningParams.max_footprint_cell_rise": max_footprint_cell_rise_m(
                    platform, spec
                ),
                "PlanningParams.viewpoint_clearance_margin": (
                    VIEWPOINT_CLEARANCE_MARGIN_M[platform]
                ),
                "PlanningParams.departure_reverse_allowed": DEPARTURE_REVERSE_ALLOWED[
                    platform
                ],
                "PlanningParams.v_max": GROUND_CRUISE_MPS[platform],
                # The sparse ground gain model qualified in lane mgg-frontier
                # (7.5 degrees / 10 m); the real sensor geometry is unchanged.
                "PlanningParams.ground_gain_angular_resolution_deg": (
                    GROUND_GAIN_ANGULAR_RESOLUTION_DEG
                ),
                "PlanningParams.ground_gain_max_range": GROUND_GAIN_MAX_RANGE_M,
            }
            if aerial_ids:
                overrides["aerial_peer_robot_ids"] = aerial_ids
        # The peer clearance, on every planner: a drone's MGG keeps its routes
        # from the peer bodies it is handed as a ground robot's does. The
        # adapter's peer separation monitor derives a ground robot's stopping
        # gap from it (spawn_fleet.MGG_PEER_*).
        overrides["RobotParams.coverage_type"] = module.coverage_type_for_platform(
            platform
        )
        overrides["RobotParams.size_extension"] = [size_extension] * 3
        overrides["communication_range"] = comm_range_m
        nodes += module.robot_nodes(
            robot,
            f"{robot}/odom",
            f"/{robot}/odom",
            f"/{robot}/tf",
            f"/{robot}/tf_static",
            params,
            True,
            i + 1,
            size,
            overrides,
            peers=[name for name in names if name != robot],
            robot_poses=robot_poses,
            aerial_local_planner=aerial_local_planner,
        )
    if not nodes:
        raise ValueError("SWARMDECK_MGG_ROBOT is not in the simulation fleet")
    exits = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=node,
                on_exit=[
                    EmitEvent(event=Shutdown(reason="robot planner child exited"))
                ],
            )
        )
        for node in nodes
    ]
    return LaunchDescription([*exits, *nodes])
