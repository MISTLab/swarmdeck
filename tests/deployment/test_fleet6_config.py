"""configs/6robot_subt_drone.yaml: five ground robots and the MGG-planned
drone, standing in the SubT staging hangar in their departure order."""

import itertools
import math
from pathlib import Path

import pytest
import yaml

from adapters.drone_config import DroneConfig
from adapters.landing_ground import takeoff_clearance_radius
from swarmdeck_protocol.odometry import resolve_odometry_types
from swarmdeck_ros.src.swarmdeck_sim.scenario.spawn_fleet import (
    MAX_FLEET_ROBOTS,
    robot_spec,
    robot_types,
)
from swarmdeck_server.fleet.departure import departure_order
from swarmdeck_server.fleet.drone_pads import pad_reach, platform_spec

REPO = Path(__file__).parents[2]
# The staging hangar (configs/4robot_subt_finals.yaml): back wall, front
# wall with the gate, side walls; and the ledges along the back wall (0.57 m
# high from x -20.0) and the side wall (0.52 m from |y| 5.0), which the
# drone's take-off check sees (ground truth, subt_ground_score).
BACK_X, FRONT_X, SIDE_Y = -20.0, -10.5, 5.5
BACK_LEDGE_X, SIDE_LEDGE_Y = -20.0, 5.0
DRONE = "robot_5"


@pytest.fixture(scope="module")
def config():
    return yaml.safe_load((REPO / "configs/6robot_subt_drone.yaml").read_text())


@pytest.fixture(scope="module")
def platforms(config):
    fleet = config["fleet"]
    count = fleet["robot_count"]
    names = [f"{fleet['robot_prefix']}{index}" for index in range(count)]
    return dict(zip(names, robot_types(fleet, count, fleet["robot_prefix"])))


def half_diagonal(platform):
    spec = robot_spec(platform)
    return math.hypot(spec.length, spec.width) / 2


def test_the_fleet_is_five_ground_robots_and_one_drone(config, platforms):
    assert config["world"] == "subt_finals"
    assert config["fleet"]["robot_count"] == MAX_FLEET_ROBOTS == 6
    assert platforms[DRONE] == "drone"
    ground = sorted(p for robot, p in platforms.items() if robot != DRONE)
    assert ground == ["bunker"] * 5
    assert set(config["map"]["start_poses"]) == set(platforms)


def test_every_robot_runs_drift_odometry_over_an_unlimited_mesh(config):
    fleet = config["fleet"]
    assert set(resolve_odometry_types(fleet, 6, fleet["robot_prefix"])) == {"drift"}
    mesh = config["simulation"]["mesh"]
    assert (mesh["range"], mesh["cap_bandwidth"]) == ("unlimited", False)


def test_the_odometry_drifts_by_a_stated_size(config):
    """Without the key the simulated odometry is the true motion from the
    start pose, and a fleet run says nothing about drift."""
    assert config["fleet"]["odometry"] == "drift"
    assert config["simulation"]["odometry_drift_percent"] == 0.2


def test_the_simulation_is_paced_below_real_time(config):
    # 0.7 fell to 0.68 late in a twenty-minute run with six robots driving
    # (fleet6-integ4-r1, 2026-11-17); sim_trial flags a run 5 % below.
    assert config["simulation"]["realtime_factor"] == 0.6


def test_mgg_plans_the_drone_and_its_battery_never_ends(config):
    spec = robot_spec("drone")
    drone = DroneConfig.from_session(
        config["fleet"], spec.flight, spec.footprint_radius, spec.base_height
    )
    assert drone.planner == "mgg"
    block = config["fleet"]["drone"]
    # Twenty minutes of exploring and the Home phase are far inside these.
    assert block["battery"]["flight_time_s"] >= 1e9
    for wait in ("no_plan_return_s", "no_plan_land_s", "ego_down_land_s"):
        assert block[wait] >= 1e9


def test_every_body_stands_inside_the_hangar_clear_of_the_others(config, platforms):
    poses = config["map"]["start_poses"]
    for robot, pose in poses.items():
        reach = half_diagonal(platforms[robot])
        assert pose["x"] - reach > BACK_X, robot
        assert pose["x"] + reach < FRONT_X, robot
        assert abs(pose["y"]) + reach < SIDE_Y, robot
    ground = [robot for robot in poses if robot != DRONE]
    for a, b in itertools.combinations(ground, 2):
        gap = math.hypot(poses[a]["x"] - poses[b]["x"], poses[a]["y"] - poses[b]["y"])
        # Each can turn on the spot without touching its neighbour.
        assert gap > half_diagonal(platforms[a]) + half_diagonal(platforms[b]), (a, b)


def test_the_pad_keeps_the_take_off_radius_clear(config, platforms):
    poses = config["map"]["start_poses"]
    pad = poses[DRONE]
    spec = robot_spec("drone")
    flight = DroneConfig.from_session(
        config["fleet"], spec.flight, spec.footprint_radius, spec.base_height
    )
    radius = takeoff_clearance_radius(
        flight.takeoff_height_m, flight.base_height_m + spec.lidar_z
    )
    assert pad["x"] - BACK_LEDGE_X > radius
    assert SIDE_LEDGE_Y - abs(pad["y"]) > radius
    assert pad["yaw"] == pytest.approx(
        math.atan2(0.0 - pad["y"], FRONT_X - pad["x"]), abs=1e-3
    )
    for robot, pose in poses.items():
        if robot == DRONE:
            continue
        gap = math.hypot(pose["x"] - pad["x"], pose["y"] - pad["y"])
        assert gap - half_diagonal(platforms[robot]) > radius, robot


# The largest shift of a ground robot's home goal from its slot measured in
# a fleet run (the home keyframe moving with the map; Home4, Diag11).
HOME_GOAL_SHIFT_M = 0.6


def test_every_home_goal_stays_outside_the_pads_no_go_zone(config, platforms):
    # fleet6-integ11-r1: robot_3's slot stood 2.50 m from the pad, its home
    # goal moved 0.21 m with the map, and every Return Home was refused as
    # entering the pad's no-go zone (2.43 m for a Bunker).
    poses = config["map"]["start_poses"]
    pad = poses[DRONE]
    drone = platform_spec("drone")
    for robot, pose in poses.items():
        if robot == DRONE:
            continue
        reach = pad_reach(drone, platform_spec(platforms[robot]), config["fleet"])
        gap = math.hypot(pose["x"] - pad["x"], pose["y"] - pad["y"])
        assert gap > reach + HOME_GOAL_SHIFT_M, (robot, gap, reach)


def test_ground_robots_leave_from_the_gate_backwards(config):
    """The fleet-wide Explore releases the head of the group first: nobody
    is released with a parked robot between it and the gate in its column."""
    poses = config["map"]["start_poses"]
    ground = {robot: pose for robot, pose in poses.items() if robot != DRONE}
    order = departure_order(ground)
    assert order == [f"robot_{index}" for index in range(5)]
    for rank, robot in enumerate(order):
        for later in order[rank + 1 :]:
            same_column = abs(ground[later]["y"] - ground[robot]["y"]) < 0.5
            assert not (same_column and ground[later]["x"] > ground[robot]["x"])
