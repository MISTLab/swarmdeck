"""Another robot is kept out of a robot's persistent map, and stays in every
live collision layer."""

from pathlib import Path

import yaml

from deploy.simulation_launch import process_environment

ROOT = Path(__file__).resolve().parents[2]


def test_simulation_masks_peer_bodies_when_it_knows_the_platforms(monkeypatch):
    """Every robot scans its neighbours at the grouped start; kept, they
    stand in its map as ghosts after they have driven away."""
    monkeypatch.setenv("SWARMDECK_PEER_BODY_MASK", "false")
    spec = {
        "container_config": "/config/session.yaml",
        "odometry": "ground_truth",
        "targets": 0,
        "explore": 0,
        "robot_count": 2,
        "robot_names": ["robot_0", "robot_1"],
        "services": [],
        "robot_platforms": {"robot_0": "scout_mini", "robot_1": "drone"},
    }
    assert process_environment(spec)["SWARMDECK_PEER_BODY_MASK"] == "true"
    # The mask needs each robot's platform: without them it stays off.
    del spec["robot_platforms"]
    assert process_environment(spec)["SWARMDECK_PEER_BODY_MASK"] == "false"


def test_mgg_local_planner_reads_the_live_unmasked_lidar():
    """The mask is applied to the captures the persistent map is built from
    (the peer bridge's normalized cloud); the local planner's rolling map
    takes the raw scan, so a robot in the way is an obstacle while it is
    seen."""
    launch = (ROOT / "deploy/mgg/robot.launch.py").read_text()
    assert '("pointcloud", cloud_topic or f"/{robot}/scan/points")' in launch
    bridge = (
        ROOT / "swarmdeck_ros/src/swarmdeck_peer/swarmdeck_peer/cslam_bridge.py"
    ).read_text()
    assert 'self.create_publisher(PointCloud2, "normalized_cloud", 5)' in bridge
    assert "xyz = self.peer_mask.apply(xyz, stamp_ns)" in bridge


def test_nav2_live_obstacle_sources_are_unmasked_planar_scans():
    config = yaml.safe_load(
        (ROOT / "swarmdeck_ros/src/swarmdeck_nav/config/nav2_params_v2.yaml")
        .read_text()
        .replace("<robot_namespace>", "robot_0")
    )
    layer = config["local_costmap"]["local_costmap"]["ros__parameters"][
        "obstacle_layer"
    ]
    assert layer["scan"]["topic"] == "/robot_0/nav_scan"
    assert layer["proximity_scan"]["topic"] == "/robot_0/nav_proximity_scan"
    bridge = (
        ROOT / "swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_argos_bridge.py"
    ).read_text()
    assert "peer_mask" not in bridge


def test_ego_uses_live_unmasked_cloud_and_capture_origin():
    launch = (ROOT / "deploy/drone/drone.launch.py").read_text()
    assert '("grid_map/cloud", f"/{robot}/scan/points_odom")' in launch
    assert '("grid_map/cloud_origin", f"/{robot}/scan/origin_odom")' in launch
