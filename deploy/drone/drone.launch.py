"""EGO-Planner-Swarm for each simulated drone, in the `drone` container.

EGO plans in the drone's odometry frame (`<robot>/odom`, the frame MGG plans
in) from the drone's own odometry and an odom-frame copy of its lidar cloud.
`traj_server` turns each trajectory into PositionCommand setpoints for the
setpoint bridge. Drones share their trajectories on /ego/broadcast_bspline,
and each drone flies its first goal once the previous one has announced itself
on /ego/drone_<id>_planning/swarm_trajs, or after
fsm/sequential_start_timeout_s (docs/operations/drone-scout.md).

EGO and traj_server respawn EGO_RESPAWN_DELAY_S after they die (run drone-r5,
diag-drone7: EGO was OOM-killed and nothing started it again). The adapter
sees the new session, drops the dead planner's route and plans afresh
(adapters/ego_health.py). The drone service's memory limit
(deploy/compose/docker-compose.yml) makes a runaway EGO the one process
killed, by its container's OOM killer, and this the way it comes back.
"""

import json
import os
import sys
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

EGO_NAMESPACE_TEMPLATE = "/{robot}/ego"
# Long enough for the kernel to reclaim a killed planner's memory, short
# against the adapter's 20 s before it lands without one
# (fleet.drone.ego_down_land_s).
EGO_RESPAWN_DELAY_S = 2.0
BROADCAST_TOPIC = "/ego/broadcast_bspline"
SWARM_TRAJS_TEMPLATE = "drone_{drone_id}_planning/swarm_trajs"
ROS_SRC = Path(os.environ.get("SWARMDECK_ROS_SRC", "/app/swarmdeck_ros/src"))
sys.path.insert(0, str(ROS_SRC))
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, os.environ.get("SWARMDECK_PROTOCOL_SRC", "/app/adapters/protocol"))


def ego_parameters(
    robot,
    drone_id,
    max_vel,
    max_acc,
    *,
    height_band=None,
    base_height=0.12,
    ordered_commands=False,
    footprint_radius=None,
):
    """Upstream advanced_param.launch.py values, with SwarmDeck's frame,
    speed and goal source. `ordered_commands` (the session's
    `fleet.drone.ego_commands: ordered`, the default, adapters/ego_link.py)
    selects lane ego-exec's ordered command topic; EGO then ignores the
    legacy `goal` and `cancel` topics, which the probe path below and
    `legacy` sessions still use. `footprint_radius` (the session's
    DroneConfig.footprint_radius_m) is the one clearance budget; EGO plans
    a point, so its obstacle inflation stands for the body: the budget on
    EGO's grid, rounded down (adapters/drone_config.py, lane drone-door)."""
    from adapters.drone_config import (
        EGO_GRID_RESOLUTION_M,
        FOOTPRINT_RADIUS_M,
        ego_obstacles_inflation_m,
    )

    radius = FOOTPRINT_RADIUS_M if footprint_radius is None else footprint_radius
    return {
        **({"fsm/ordered_commands": True} if ordered_commands else {}),
        "fsm/flight_type": 1,
        "fsm/thresh_replan_time": 1.0,
        "fsm/thresh_no_replan_meter": 1.0,
        "fsm/planning_horizon": 7.5,
        "fsm/planning_horizen_time": 3.0,
        "fsm/emergency_time": 1.0,
        "fsm/realworld_experiment": False,
        "fsm/fail_safe": True,
        "fsm/report_occupied_start": height_band is not None,
        "grid_map/flight_band_enabled": height_band is not None,
        "grid_map/flight_band_min": float(height_band[0]) if height_band else 0.8,
        "grid_map/flight_band_max": float(height_band[1]) if height_band else 2.5,
        "grid_map/base_height": float(base_height),
        "fsm/waypoint_num": 1,
        "fsm/waypoint0_x": 0.0,
        "fsm/waypoint0_y": 0.0,
        "fsm/waypoint0_z": 1.0,
        # The rolling map (EGO fork, plan_env/rolling_window.h): a window
        # around the drone, 24 x 24 x 8 m at 0.1 m, whatever the mission size.
        "grid_map/resolution": EGO_GRID_RESOLUTION_M,
        "grid_map/window_size_x": 24.0,
        "grid_map/window_size_y": 24.0,
        "grid_map/window_size_z": 8.0,
        # The footprint budget on this 0.1 m grid (0.3 m: three cells; EGO
        # inflates ceil(inflation / resolution) cells, so 0.354 itself would
        # be four and close every 0.9 m door). optimization/dist0 is the
        # optimizer's soft push off a colliding control point, not a margin.
        "grid_map/obstacles_inflation": ego_obstacles_inflation_m(
            radius, EGO_GRID_RESOLUTION_M
        ),
        "grid_map/p_hit": 0.65,
        "grid_map/p_miss": 0.35,
        "grid_map/p_min": 0.12,
        "grid_map/p_max": 0.90,
        "grid_map/p_occ": 0.80,
        "grid_map/max_ray_length": 8.0,
        # SubT has ceilings of its own; no virtual one.
        "grid_map/virtual_ceil_height": -1.0,
        "grid_map/visualization_truncate_height": 100.0,
        "grid_map/frame_id": f"{robot}/odom",
        "grid_map/odom_depth_timeout": 3.0,
        "manager/max_vel": float(max_vel),
        "manager/max_acc": float(max_acc),
        "manager/max_jerk": 4.0,
        "manager/control_points_distance": 0.4,
        "manager/feasibility_tolerance": 0.05,
        "manager/planning_horizon": 7.5,
        "manager/use_distinctive_trajs": True,
        "manager/drone_id": int(drone_id),
        "optimization/lambda_smooth": 1.0,
        "optimization/lambda_collision": 0.5,
        "optimization/lambda_feasibility": 0.1,
        "optimization/lambda_fitness": 1.0,
        "optimization/dist0": 0.5,
        "optimization/swarm_clearance": 0.5,
        "optimization/max_vel": float(max_vel),
        "optimization/max_acc": float(max_acc),
        "bspline/limit_vel": float(max_vel),
        "bspline/limit_acc": float(max_acc),
        "bspline/limit_ratio": 1.1,
        "prediction/obj_num": 0,
        "prediction/lambda": 1.0,
        "prediction/predict_rate": 1.0,
    }


def swarm_trajs_remap(drone_id):
    """EGO's startup handshake: drone k announces itself on
    drone_k_planning/swarm_trajs and drone k+1 waits for it, so both names
    leave the drone's namespace for one shared under /ego."""
    topic = SWARM_TRAJS_TEMPLATE.format(drone_id=drone_id)
    return (topic, f"/ego/{topic}")


def ego_remappings(robot, drone_id):
    remaps = [
        ("odom_world", f"/{robot}/odom"),
        ("grid_map/odom", f"/{robot}/odom"),
        ("grid_map/cloud", f"/{robot}/scan/points_odom"),
        ("grid_map/cloud_origin", f"/{robot}/scan/origin_odom"),
        ("planning/broadcast_bspline_from_planner", BROADCAST_TOPIC),
        ("planning/broadcast_bspline_to_planner", BROADCAST_TOPIC),
        swarm_trajs_remap(drone_id),
    ]
    if drone_id >= 1:
        remaps.append(swarm_trajs_remap(drone_id - 1))
    return remaps


def ego_nodes(
    robot,
    drone_id,
    max_vel,
    max_acc,
    *,
    height_band=None,
    base_height=0.12,
    ordered_commands=False,
    footprint_radius=None,
):
    namespace = EGO_NAMESPACE_TEMPLATE.format(robot=robot)
    return [
        Node(
            package="ego_planner",
            executable="ego_planner_node",
            name="ego_planner",
            namespace=namespace,
            output="screen",
            respawn=True,
            respawn_delay=EGO_RESPAWN_DELAY_S,
            parameters=[
                ego_parameters(
                    robot,
                    drone_id,
                    max_vel,
                    max_acc,
                    height_band=height_band,
                    base_height=base_height,
                    ordered_commands=ordered_commands,
                    footprint_radius=footprint_radius,
                )
            ],
            remappings=ego_remappings(robot, drone_id),
        ),
        Node(
            package="ego_planner",
            executable="traj_server",
            name="traj_server",
            namespace=namespace,
            output="screen",
            respawn=True,
            respawn_delay=EGO_RESPAWN_DELAY_S,
            parameters=[{"traj_server/time_forward": 1.0}],
            remappings=[
                ("position_cmd", f"/{robot}/flight/position_cmd"),
                ("planning/bspline", "planning/bspline"),
            ],
        ),
    ]


def drone_robots(config, count=None):
    """(robot, EGO drone id, spec) for each drone of the session, in fleet
    order. EGO numbers its drones 0..n-1 and each waits for the previous
    one's trajectory at start, so ids follow the drones, not the fleet."""
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec, robot_types

    fleet = config["fleet"]
    count = int(count or fleet.get("robot_count", 4))
    prefix = fleet.get("robot_prefix", "robot_")
    drones = []
    for i, platform in enumerate(robot_types(fleet, count, prefix)):
        spec = robot_spec(platform)
        if spec.flight is not None:
            drones.append((f"{prefix}{i}", len(drones), spec))
    return drones


def ego_speed(flight, override):
    """EGO's speed limit: the platform's cruise speed unless the session asks
    for more, never above its maximum."""
    speed = float(override) if override else flight.cruise_mps
    return min(max(speed, 0.5), flight.max_mps)


def setpoint_bridge_process(robot):
    return ExecuteProcess(
        cmd=[
            "python3",
            str(ROS_SRC / "swarmdeck_sim/nodes/drone_setpoint_bridge.py"),
            "--robot",
            robot,
        ],
        name=f"{robot}_setpoint_bridge",
        output="screen",
    )


def generate_launch_description():
    probe_robots = os.environ.get("SWARMDECK_DRONE_ROBOTS")
    if probe_robots:
        # ego_dds_probe.py: EGO alone, no simulator, no setpoint bridge.
        max_vel = float(os.environ.get("SWARMDECK_DRONE_MAX_VEL", "3.0"))
        nodes = []
        for index, robot in enumerate(json.loads(probe_robots)):
            nodes += ego_nodes(robot, index, max_vel, 3.0)
        return LaunchDescription(nodes)
    from adapters.drone_config import DroneConfig

    with open(os.environ.get("SWARMDECK_CONFIG", "/app/configs/4robot.yaml")) as stream:
        config = yaml.safe_load(stream)
    count = os.environ.get("SWARMDECK_ROBOT_COUNT") or None
    override = os.environ.get("SWARMDECK_DRONE_SPEED_MPS") or None
    nodes = []
    for robot, drone_id, spec in drone_robots(config, count):
        speed = ego_speed(spec.flight, override)
        drone = DroneConfig.from_session(
            config["fleet"], spec.flight, spec.footprint_radius, spec.base_height
        )
        nodes += ego_nodes(
            robot,
            drone_id,
            speed,
            spec.flight.max_accel_mps2,
            height_band=drone.height_band_m,
            base_height=spec.base_height,
            ordered_commands=drone.ego_commands == "ordered",
            footprint_radius=drone.footprint_radius_m,
        )
        nodes.append(setpoint_bridge_process(robot))
    return LaunchDescription(nodes)
