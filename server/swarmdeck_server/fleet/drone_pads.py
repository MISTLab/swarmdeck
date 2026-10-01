"""Fleet-owned drone-pad exclusions, expressed in each robot's navigation frame.

A ground robot gets every drone's pad, for MGG to keep it off. A drone gets
every other drone's pad, out to that drone's take-off clearance plus its own
footprint (`landing_reach`): it never lands on another robot's pad, its owner
there or not (return-persist, review r0 #2); its adapter keeps them for its
landing sites only (adapters/pad_exclusions.py). Its own pad is never among
them.

Simulation placements are surveyed by construction. Hardware requires the same
component/solution as the drone's Home, or an explicit operator mark in
``map.drone_pads``. No inferred/nearest-frame links are used.
"""

from __future__ import annotations

from copy import deepcopy
import logging
import math

import numpy as np

from adapters.landing_ground import takeoff_clearance_radius
from adapters.drone_config import DroneConfig
from autonomy.live_mapping import compatible_solution_orders
from swarmdeck_ros.src.swarmdeck_sim.scenario.spawn_fleet import (
    MGG_SIZE_EXTENSION_M,
    ROBOT_PROFILES,
    robot_types,
)

_LOG = logging.getLogger(__name__)

AUTHORITY_FIELDS = (
    "mission_id",
    "component_id",
    "solution_order",
    "robot_map_epoch",
    "navigation_frame",
    "T_component_navigation",
)


def validate_drone_pads(config):
    """Reject hand-written mark mistakes before the state loop starts."""
    marks = (config.get("map") or {}).get("drone_pads", [])
    if not isinstance(marks, list):
        raise ValueError("map.drone_pads must be a list")
    for i, mark in enumerate(marks):
        name = f"map.drone_pads[{i}]"
        if not isinstance(mark, dict):
            raise ValueError(f"{name} must be a mapping")
        for field in ("drone_id", "robot_id", "frame"):
            if not isinstance(mark.get(field), str) or not mark[field].strip():
                raise ValueError(f"{name}.{field} must be a non-empty string")
        center = mark.get("center")
        if (
            not isinstance(center, (list, tuple))
            or len(center) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in center)
        ):
            raise ValueError(
                f"{name}.center must contain three finite numbers [x, y, z]"
            )


def platform_spec(name):
    return ROBOT_PROFILES.get(name) or next(
        (spec for spec in ROBOT_PROFILES.values() if spec.robot_type == name), None
    )


def pad_reach(drone, ground, fleet=None):
    flight = DroneConfig.from_session(
        fleet, drone.flight, drone.footprint_radius, drone.base_height
    )
    clearance = takeoff_clearance_radius(
        flight.takeoff_height_m, drone.base_height + drone.lidar_z
    )
    return (
        clearance
        + math.hypot(
            ground.length + MGG_SIZE_EXTENSION_M, ground.width + MGG_SIZE_EXTENSION_M
        )
        / 2.0
    )


def landing_reach(drone, lander, fleet=None):
    """How far from `drone`'s pad `lander` (another drone) may not land:
    the pad's take-off clearance, plus the lander's footprint."""
    flight = DroneConfig.from_session(
        fleet, drone.flight, drone.footprint_radius, drone.base_height
    )
    clearance = takeoff_clearance_radius(
        flight.takeoff_height_m, drone.base_height + drone.lidar_z
    )
    return clearance + lander.footprint_radius


def _placement(pose):
    yaw = float(pose.get("yaw", 0.0))
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [c, -s, 0, pose.get("x", 0)],
            [s, c, 0, pose.get("y", 0)],
            [0, 0, 1, pose.get("z", 0)],
            [0, 0, 0, 1],
        ],
        dtype=float,
    )


def _linked(first, second):
    return (
        first
        and second
        and first["mission_id"] == second["mission_id"]
        and first["component_id"] == second["component_id"]
        and compatible_solution_orders(
            first["solution_order"], second["solution_order"]
        )
    )


def _fleet_specs(fleet, robots):
    count = int(fleet.get("robot_count", 0))
    prefix = fleet.get("robot_prefix", "robot_")
    specs = {rid: platform_spec(r.robot_type) for rid, r in robots.items()}
    specs.update(
        {
            f"{prefix}{i}": platform_spec(name)
            for i, name in enumerate(robot_types(fleet, count, prefix))
        }
    )
    return specs


def retain_pad_mapping(robot):
    if robot is None:
        return None
    if robot.live_mapping is not None:
        previous = robot.pad_mapping
        current = deepcopy(robot.live_mapping)
        if (
            previous
            and previous.get("home")
            and not current.get("home")
            and _linked(previous, current)
            and previous["robot_map_epoch"] == current["robot_map_epoch"]
        ):
            current["home"] = deepcopy(previous["home"])
            current["home"]["T_navigation_home"] = np.linalg.solve(
                np.asarray(current["T_component_navigation"]),
                np.asarray(previous["T_component_navigation"])
                @ np.asarray(previous["home"]["T_navigation_home"]),
            ).tolist()
        robot.pad_mapping = current
    return robot.pad_mapping


def suspend_pad_marks(config, robots, robot_id):
    robot = robots.get(robot_id)
    if robot is not None:
        robot.pad_mapping = None
        robot.pad_suspended_marks = deepcopy(
            [
                mark
                for mark in (config.get("map") or {}).get("drone_pads", [])
                if mark["robot_id"] == robot_id
            ]
        )


def pad_exclusions(config, robots, robot_id):
    """A whole-set replacement; an empty set explicitly withdraws every pad."""
    robot = robots[robot_id]
    live = retain_pad_mapping(robot)
    frame = (
        live.get("navigation_frame", f"{robot_id}/odom") if live else f"{robot_id}/odom"
    )
    message = {
        "type": "pad_exclusions",
        "frame": frame,
        "authority": (
            {key: live[key] for key in AUTHORITY_FIELDS}
            if live and all(key in live for key in AUTHORITY_FIELDS)
            else None
        ),
        "zones": [],
    }
    ground = platform_spec(robot.robot_type)
    fleet = config.get("fleet") or {}
    if (
        ground is None
        or (fleet.get("drone") or {}).get("pad_exclusion_enabled") is False
    ):
        return message
    starts = (config.get("map") or {}).get("start_poses") or {}
    count = int(fleet.get("robot_count", 0))
    specs = _fleet_specs(fleet, robots)
    marks = (config.get("map") or {}).get("drone_pads") or []
    for drone_id, drone in specs.items():
        if drone is None or drone.flight is None or drone_id == robot_id:
            continue
        center = None
        # Known simulation world, independent of C-SLAM and drone connectivity.
        if count and drone_id in starts and robot_id in starts:
            world_navigation = (
                np.eye(4)
                if robot.coordinate_frame == "merged"
                else _placement(starts[robot_id])
            )
            center = np.linalg.solve(
                world_navigation, _placement(starts[drone_id])[:, 3]
            )[:3]
            message["authority"] = None
        else:
            source = robots.get(drone_id)
            drone_live = retain_pad_mapping(source)
            if _linked(live, drone_live) and drone_live.get("home"):
                center = (
                    np.linalg.solve(
                        np.asarray(live["T_component_navigation"]),
                        np.asarray(drone_live["T_component_navigation"])
                        @ np.asarray(drone_live["home"]["T_navigation_home"]),
                    )[:, 3]
                )[:3]
            # Explicit operator marks take precedence over an automatically found Home.
            for mark in marks:
                if mark.get("drone_id") != drone_id:
                    continue
                source = robots.get(mark.get("robot_id"))
                if source is None or mark in source.pad_suspended_marks:
                    continue
                source_live = retain_pad_mapping(source)
                source_frame = (
                    source_live["navigation_frame"]
                    if source_live
                    else f"{source.robot_id}/odom"
                )
                if source_live is not None and mark.get("frame") != source_frame:
                    continue
                point = np.asarray([*mark["center"], 1.0], dtype=float)
                if point.shape != (4,) or not np.all(np.isfinite(point)):
                    raise ValueError("invalid drone pad centre")
                if source.robot_id == robot_id:
                    center = point[:3]
                    message["frame"] = mark["frame"]
                elif _linked(live, source_live):
                    center = (
                        np.linalg.solve(
                            np.asarray(live["T_component_navigation"]),
                            np.asarray(source_live["T_component_navigation"]) @ point,
                        )
                    )[:3]
        if center is not None and np.all(np.isfinite(center)):
            message["zones"].append(
                {
                    "drone_id": drone_id,
                    "center": center.tolist(),
                    "radius_m": (
                        landing_reach(drone, ground, fleet)
                        if ground.flight
                        else pad_reach(drone, ground, fleet)
                    ),
                }
            )
    return message


async def sync_pad_exclusions(state=None):
    """Apply the fleet's current frame links, even with no GUI connected."""
    if state is None:
        from ..api import state
    for robot_id, robot in list(state.registry.robots.items()):
        previous_command, previous_zones = robot.pad_command, robot.pad_exclusions
        try:
            marks = (state.CONFIG.get("map") or {}).get("drone_pads", [])
            robot.pad_suspended_marks = [
                m for m in robot.pad_suspended_marks if m in marks
            ]
            mark_alert = f"drone_pad_mark_{robot_id}"
            if robot.pad_suspended_marks:
                frames = ", ".join(
                    sorted({m["frame"] for m in robot.pad_suspended_marks})
                )
                await state.raise_alert(
                    mark_alert,
                    "warn",
                    "drone_pad",
                    f"Drone pad mark for {frames} suspended after a map reset; re-mark the pad.",
                    robot_id,
                )
            elif mark_alert in state._alerts:
                await state.clear_alert(mark_alert)
            fleet = state.CONFIG.get("fleet") or {}
            enabled = (fleet.get("drone") or {}).get(
                "pad_exclusion_enabled"
            ) is not False
            # Another robot's pad to send: any drone's for a ground robot,
            # another drone's for a drone.
            has_drone = any(
                spec and spec.flight
                for rid, spec in _fleet_specs(fleet, state.registry.robots).items()
                if rid != robot_id
            )
            ground = platform_spec(robot.robot_type)
            previously_sent = bool(robot.pad_command and robot.pad_command["zones"])
            aid = f"drone_pad_{robot_id}"
            if (
                "pad_exclusions" not in robot.capabilities
                or (ground is None and not robot.pad_hello_pending)
                or not (
                    (enabled and has_drone)
                    or previously_sent
                    or robot.pad_hello_pending
                )
            ):
                if aid in state._alerts:
                    await state.clear_alert(aid)
                continue
            command = pad_exclusions(state.CONFIG, state.registry.robots, robot_id)
            robot.pad_exclusions = [
                {
                    "drone_id": z["drone_id"],
                    "x": z["center"][0],
                    "y": z["center"][1],
                    "z": z["center"][2],
                    "radius_m": z["radius_m"],
                }
                for z in command["zones"]
            ]
            if command != robot.pad_command:
                if await state.registry.send(robot_id, command):
                    robot.pad_command = command
                    robot.pad_hello_pending = False
            inside = any(
                math.hypot(robot.pose["x"] - z["x"], robot.pose["y"] - z["y"])
                <= z["radius_m"]
                for z in robot.pad_exclusions
            )
            if (
                robot.online
                and robot.pad_retrying
                and inside
                and robot.exploration_status == "waiting"
            ):
                await state.raise_alert(
                    aid,
                    "warn",
                    "drone_pad",
                    f"{robot_id} is inside the drone pad zone and has no way out yet; retrying",
                    robot_id,
                )
            elif aid in state._alerts:
                await state.clear_alert(aid)
        except Exception:
            robot.pad_command, robot.pad_exclusions = previous_command, previous_zones
            if not robot.pad_sync_warned:
                robot.pad_sync_warned = True
                _LOG.exception(
                    "Cannot synchronize drone pads for %s; keeping last command",
                    robot_id,
                )
