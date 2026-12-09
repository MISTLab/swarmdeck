"""Cliff input in the bridge's navigation proximity projection.

diag-nav: robot_2 (Scout) fell 5 m off a ledge in the SubT finals world while
turning. project_laserscan_proximity_navigation kept only returns at or above
the support plane's ground band, so Nav2's costmap could not represent a
drop. A return deeper than max(max_step_height, r * tan(18 deg)) below the
support plane now marks an obstacle where its ray crosses that plane.

The ring geometry below is the SubT profile, os1_32: 33 rings over +-22.5 deg.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

NODES_DIR = Path(__file__).resolve().parents[1] / "nodes"
if str(NODES_DIR) not in sys.path:
    sys.path.insert(0, str(NODES_DIR))

import swarmdeck_argos_bridge as bridge
from spawn_fleet import GROUND_PROFILES, LIDAR_PROFILES, ROBOT_PROFILES

LEVEL = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0) + (0.0,) * 6
AHEAD = int(np.floor((0.0 - bridge.SCAN_ANGLE_MIN) * bridge.INV_ANGLE_INC))
# Down-looking ring angles of the SubT lidar, steepest first.
OS1_32 = LIDAR_PROFILES["os1_32"]
DEPRESSIONS = np.linspace(OS1_32.vfov, 0.0, OS1_32.rings // 2 + 1)[:-1]


def hits(points):
    """Lidar-frame hits from (x, y, z) triples."""
    cloud = np.zeros(len(points), dtype=bridge.LIDAR_DTYPE)
    for field, values in zip(("x", "y", "z"), np.asarray(points, dtype=float).T):
        cloud[field] = values
    cloud["hit"] = 1
    return cloud


def nav_prox(platform, cloud, pose=LEVEL, cliff=True):
    spec = bridge.proximity_spec(platform)
    extra = {}
    if cliff:
        extra = {
            "cliff_min_drop": spec["cliff_min_drop"],
            "cliff_max_slope": spec["cliff_max_slope"],
        }
    return bridge.project_laserscan_proximity_navigation(
        cloud,
        spec["lidar_x"],
        spec["lidar_z"],
        spec["base_height"],
        pose,
        prox_min_height=spec["prox_min_height"],
        prox_range_max=spec["prox_range_max"],
        **extra,
    )


def forward_rays(platform, terrain_depth):
    """Where each down-looking ring hits terrain straight ahead, lidar frame.

    ``terrain_depth(x)`` is the terrain's depth below the support plane at
    base-frame distance ``x``; each ray is marched in 1 cm steps.
    """
    spec = bridge.proximity_spec(platform)
    height = spec["lidar_z"] + spec["base_height"]
    points = []
    for depression in DEPRESSIONS:
        for u in np.arange(0.01, 60.0, 0.01):
            z = -u * math.tan(depression)  # relative to the lidar
            if height + z <= -terrain_depth(spec["lidar_x"] + u):
                points.append((u, 0.0, z))
                break
    return hits(points)


@pytest.mark.parametrize("platform", sorted(GROUND_PROFILES))
def test_a_five_metre_ledge_ahead_is_an_obstacle(platform):
    """The floor ends 0.6 m ahead of base_link and continues 5 m lower."""
    cloud = forward_rays(platform, lambda x: 0.0 if x <= 0.6 else 5.0)
    assert np.all(np.isinf(nav_prox(platform, cloud, cliff=False))), "before"
    ranges = nav_prox(platform, cloud)
    spec = bridge.proximity_spec(platform)
    height = spec["lidar_z"] + spec["base_height"]
    # The steepest ring crosses the support plane beyond the edge; that
    # crossing is where the costmap now sees the drop.
    steepest = spec["lidar_x"] + height / math.tan(OS1_32.vfov)
    assert steepest > 0.6
    assert ranges[AHEAD] == pytest.approx(steepest, abs=0.02)


@pytest.mark.parametrize("platform", sorted(GROUND_PROFILES))
def test_a_return_one_metre_below_at_three_metres_is_an_obstacle(platform):
    spec = bridge.proximity_spec(platform)
    height = spec["lidar_z"] + spec["base_height"]
    cloud = hits([(3.0 - spec["lidar_x"], 0.0, -1.0 - height)])
    ranges = nav_prox(platform, cloud)
    assert math.isfinite(ranges[AHEAD])
    assert ranges[AHEAD] <= 3.0
    crossing = spec["lidar_x"] + (3.0 - spec["lidar_x"]) * height / (height + 1.0)
    assert ranges[AHEAD] == pytest.approx(crossing, abs=0.01)


@pytest.mark.parametrize("slope_deg", [16.0, 17.0, 18.0])
@pytest.mark.parametrize("platform", sorted(GROUND_PROFILES))
def test_a_down_ramp_up_to_the_slope_limit_stays_clear(platform, slope_deg):
    """A down-ramp starting under the robot's nose, seen from the level."""
    grade = math.tan(math.radians(slope_deg))
    cloud = forward_rays(platform, lambda x: max(0.0, x - 0.5) * grade)
    assert cloud.size, "the ramp must actually be observed"
    assert np.all(np.isinf(nav_prox(platform, cloud)))


def test_a_level_floor_and_walls_project_byte_identically():
    """Scans without drop-offs publish exactly what they did before."""
    rng = np.random.default_rng(20260923)
    for platform in sorted(GROUND_PROFILES):
        spec = bridge.proximity_spec(platform)
        height = spec["lidar_z"] + spec["base_height"]
        floor = forward_rays(platform, lambda x: 0.0)
        walls = hits(
            np.column_stack(
                [
                    rng.uniform(-6.0, 6.0, 2000),
                    rng.uniform(-6.0, 6.0, 2000),
                    rng.uniform(-height, 1.5, 2000),
                ]
            )
        )
        cloud = np.concatenate([floor, walls])
        for pose in (LEVEL, (0.0, 0.0, 0.0) + (0.97, 0.0, 0.24, 0.0) + (0.0,) * 6):
            before = nav_prox(platform, cloud, pose, cliff=False)
            after = nav_prox(platform, cloud, pose)
            assert np.isfinite(after).any()
            assert after.tobytes() == before.tobytes()


def test_the_session_config_sets_the_fleet_slope(tmp_path):
    config = tmp_path / "fleet.yaml"
    config.write_text(
        "fleet:\n  robot_count: 2\n  robot_type: spot\n  cliff_max_slope_deg: 12\n"
    )
    loaded = bridge.ArgosBridge._load_robot_specs(str(config))
    assert loaded["robot_1"]["cliff_max_slope"] == pytest.approx(math.radians(12))
    assert loaded["robot_1"]["cliff_min_drop"] == ROBOT_PROFILES["spot"].max_step_height
    config.write_text("fleet:\n  robot_count: 1\n  cliff_max_slope_deg: 95\n")
    loaded = bridge.ArgosBridge._load_robot_specs(str(config))
    assert loaded["robot_0"] == bridge.proximity_spec("bunker")
