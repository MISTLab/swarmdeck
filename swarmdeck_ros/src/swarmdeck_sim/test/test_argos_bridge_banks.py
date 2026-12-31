"""Rise input in the bridge's navigation proximity projection.

diag-live1 Q5: the proximity projection marked only returns more than 0.15 m
above the BODY plane. The first 0.15 m of a bank or of a wall's base cove was
invisible, and as a track climbed onto one the body plane rolled with it, so
the rest of the bank kept looking flat (robot_2 reached 26 deg of roll on a
bank, robot_1 23 deg on a cove). A return near the footprint whose
gravity-aligned height above the footprint edge's contact exceeds
max(0.05 m, d * tan(18 deg)) is now an obstacle too.

The scans are ray-marched over a heightfield with the SubT lidar, os1_32.
The bank and cove cases use the Scout Mini: the Bunker's and Spot's
steepest ring (22.5 deg down from 0.72 m and 0.97 m) meets such low terrain
only beyond the rule's reach, where the band already marks it.

benchmark_nav_proximity.py next to this file times the rule per scan.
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

OS1_32 = LIDAR_PROFILES["os1_32"]
STEP = 0.005  # ray-march step, metres
REACH = 6.0  # ray-march length, metres


def rotation(roll, pitch):
    """Body-to-level rotation, Ry(pitch) Rx(roll), angles in degrees."""
    r, p = math.radians(roll), math.radians(pitch)
    rx = np.array(
        [[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]]
    )
    ry = np.array(
        [[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]]
    )
    return ry @ rx


def pose(roll=0.0, pitch=0.0, yaw=0.0):
    """An odometry pose tuple with the given attitude, angles in degrees."""
    r, p, y = (math.radians(a) / 2.0 for a in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    quaternion = (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )
    return (0.0, 0.0, 0.0) + quaternion + (0.0,) * 6


def raycast(platform, terrain, roll=0.0, pitch=0.0, support_z=0.0, columns=360):
    """Lidar-frame hits of the SubT lidar over ``terrain(x, y) -> z``.

    The robot's support point, under base_link, is at (0, 0, support_z) and
    it faces +x. Each ray is marched until it is at or below the terrain.
    """
    spec = bridge.proximity_spec(platform)
    rot = rotation(roll, pitch)
    origin = np.array([0.0, 0.0, support_z]) + rot @ np.array(
        [spec["lidar_x"], 0.0, spec["base_height"] + spec["lidar_z"]]
    )
    elevation, azimuth = np.meshgrid(
        np.linspace(-OS1_32.vfov, OS1_32.vfov, OS1_32.rings),
        np.linspace(-math.pi, math.pi, columns, endpoint=False),
    )
    local = np.column_stack(
        [
            (np.cos(elevation) * np.cos(azimuth)).ravel(),
            (np.cos(elevation) * np.sin(azimuth)).ravel(),
            np.sin(elevation).ravel(),
        ]
    )
    world = local @ rot.T
    t = np.arange(STEP, REACH, STEP)
    found = []
    for start in range(0, len(local), 512):
        rays = world[start : start + 512]
        points = origin + t[:, None, None] * rays[None]
        below = points[..., 2] <= terrain(points[..., 0], points[..., 1])
        hit = below.any(axis=0)
        first = below.argmax(axis=0)
        found.append(t[first[hit], None] * local[start : start + 512][hit])
    return hits(np.concatenate(found))


def hits(points):
    """Lidar-frame hits from (x, y, z) triples."""
    cloud = np.zeros(len(points), dtype=bridge.LIDAR_DTYPE)
    for field, values in zip(("x", "y", "z"), np.asarray(points, dtype=float).T):
        cloud[field] = values
    cloud["hit"] = 1
    return cloud


def nav_prox(platform, cloud, attitude=pose(), rise=True):
    spec = bridge.proximity_spec(platform)
    extra = {}
    if rise:
        extra["footprint_half_extents"] = (
            spec["footprint_half_length"],
            spec["footprint_half_width"],
        )
    return bridge.project_laserscan_proximity_navigation(
        cloud,
        spec["lidar_x"],
        spec["lidar_z"],
        spec["base_height"],
        attitude,
        prox_min_height=spec["prox_min_height"],
        prox_range_max=spec["prox_range_max"],
        cliff_min_drop=spec["cliff_min_drop"],
        cliff_max_slope=spec["cliff_max_slope"],
        **extra,
    )


def bins(lo_deg, hi_deg):
    """Scan bins whose bearing lies in [lo_deg, hi_deg]."""
    lo, hi = (
        int(np.floor((math.radians(a) - bridge.SCAN_ANGLE_MIN) * bridge.INV_ANGLE_INC))
        for a in (lo_deg, hi_deg)
    )
    return slice(lo, hi + 1)


def bank(offset, rise, run=0.6, side=1.0):
    """Floor at 0, then a bank face rising ``rise`` over ``run`` metres.

    The face starts ``offset`` metres to the robot's left (``side`` 1) or
    right (``side`` -1) of base_link and runs along x.
    """

    def terrain(x, y):
        return np.clip((side * y - offset) * (rise / run), 0.0, rise)

    return terrain


def oblique_bank(offset, rise, run, turn):
    """``bank`` to the left, its foot line turned ``turn`` degrees clockwise.

    A robot heading +x is then turning ``turn`` degrees into the bank, as
    robot_2 did in run 2.
    """
    c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))

    def terrain(x, y):
        return np.clip((s * x + c * y - offset) * (rise / run), 0.0, rise)

    return terrain


def cove(gap, width):
    """robot_1's wall base, ``gap`` metres right of a footprint ``width`` wide.

    The floor rises 0.1 m over 0.3 m, then 0.64 m over 0.4 m to the wall.
    """

    def terrain(x, y):
        u = -y - width / 2.0 - gap
        return np.select(
            [u < 0.0, u < 0.3, u < 0.7],
            [0.0, u / 3.0, 0.1 + (u - 0.3) * 1.6],
            3.0,
        )

    return terrain


def projections(platform, terrain, roll=0.0, pitch=0.0, support_z=0.0):
    cloud = raycast(platform, terrain, roll, pitch, support_z)
    assert cloud.size, "the terrain must actually be observed"
    attitude = pose(roll, pitch)
    return (
        nav_prox(platform, cloud, attitude, rise=False),
        nav_prox(platform, cloud, attitude),
    )


def assert_added(before, after, side):
    """The rise rule marked ``side`` closer than the body band alone did."""
    assert np.all(after <= before), "the rise rule only ever adds obstacles"
    assert np.any(after[side] < before[side] - 0.03)


@pytest.mark.parametrize("rise", [0.2, 0.3])
def test_a_bank_face_beside_the_robot_is_marked(rise):
    """robot_2's bank: 0.2-0.3 m over 0.6 m from its left track."""
    half_width = ROBOT_PROFILES["scout_mini"].width / 2.0
    before, after = projections("scout_mini", bank(half_width, rise))
    left = bins(10, 170)
    assert_added(before, after, left)
    assert np.min(after[left]) < half_width + 0.5


@pytest.mark.parametrize("roll", [0.0, -7.0])
def test_a_wall_base_cove_is_marked(roll):
    """robot_1's cove, on the right, with the corridor's camber raising it."""
    width = ROBOT_PROFILES["scout_mini"].width
    before, after = projections("scout_mini", cove(0.05, width), roll=roll)
    right = bins(-170, -10)
    assert_added(before, after, right)
    assert np.min(after[right]) < width / 2.0 + 0.5


@pytest.mark.parametrize("turn", [0.0, 20.0])
def test_a_robot_rolled_on_a_bank_still_sees_the_bank(turn):
    """Left track on a 0.3 m bank face, rolled 15 deg with it.

    The body plane rolls with the robot, so the band alone sees the remaining
    face rise at 15 deg less than its 27 deg and leaves bearings unmarked. In
    the gravity frame it still rises at 27 deg, and the rise rule marks them.
    """
    roll = 15.0
    half_width = ROBOT_PROFILES["scout_mini"].width / 2.0
    lift = half_width * math.sin(math.radians(roll))
    rise, run = 0.3, 0.6
    foot = half_width * math.cos(math.radians(roll)) - 2.0 * lift * run / rise
    before, after = projections(
        "scout_mini",
        oblique_bank(foot, rise, run, turn),
        roll=roll,
        support_z=lift,
    )
    left = bins(10, 170)
    near = half_width + bridge.RISE_REACH
    assert np.any(np.isinf(before[left]) & (after[left] < near))
    assert_added(before, after, left)


RAMP = math.tan(math.radians(16.0))


@pytest.mark.parametrize("platform", sorted(GROUND_PROFILES))
def test_a_robot_on_a_16_degree_ramp_marks_nothing(platform):
    """Driving up, down, or standing across the ramp, both ways."""
    scenes = (
        (lambda x, y: x * RAMP, 0.0, -16.0),
        (lambda x, y: -x * RAMP, 0.0, 16.0),
        (lambda x, y: y * RAMP, 16.0, 0.0),
        (lambda x, y: -y * RAMP, -16.0, 0.0),
    )
    for terrain, roll, pitch in scenes:
        before, after = projections(platform, terrain, roll=roll, pitch=pitch)
        assert np.all(np.isinf(after))
        assert after.tobytes() == before.tobytes()


@pytest.mark.parametrize("platform", sorted(GROUND_PROFILES))
def test_a_16_degree_ramp_ahead_adds_nothing_and_clears_once_on_it(platform):
    """A level robot 0.3 m from a ramp's foot, then pitched up onto it.

    From the level the body band marks the ramp where it rises 0.15 m above
    the robot's plane (a residual of the band, not of the rise rule, which
    adds nothing); on the ramp the surface ahead is no longer marked.
    """
    spec = ROBOT_PROFILES[platform]
    foot = spec.length / 2.0 + 0.3

    def terrain(x, y):
        return np.maximum(0.0, x - foot) * RAMP

    before, after = projections(platform, terrain)
    ahead = bins(-10, 10)
    assert after.tobytes() == before.tobytes()
    assert foot + 0.15 / RAMP - 0.05 < np.min(after[ahead]) < foot + 1.0
    before, after = projections(
        platform,
        lambda x, y: (x + foot) * RAMP,
        pitch=-16.0,
        support_z=foot * RAMP,
    )
    assert np.all(np.isinf(after[ahead]))
    assert after.tobytes() == before.tobytes()


@pytest.mark.parametrize("platform", sorted(GROUND_PROFILES))
def test_flat_ground_and_walls_project_byte_identically(platform):
    """A level floor and vertical walls, some within reach, add nothing."""
    spec = bridge.proximity_spec(platform)
    height = spec["lidar_z"] + spec["base_height"]
    rng = np.random.default_rng(20260923)
    columns = np.column_stack(
        [rng.uniform(-3.0, 3.0, 400), rng.uniform(-3.0, 3.0, 400)]
    )
    walls = [(x, y, z - height) for x, y in columns for z in np.linspace(0.0, 1.5, 16)]
    cloud = np.concatenate([raycast(platform, lambda x, y: 0.0 * x), hits(walls)])
    for attitude in (pose(), pose(yaw=37.0)):
        before = nav_prox(platform, cloud, attitude, rise=False)
        after = nav_prox(platform, cloud, attitude)
        assert np.isfinite(after).any()
        assert after.tobytes() == before.tobytes()


def rise_reference(cloud, platform, attitude):
    """The rise rule written out point by point, without the height bound.

    It examines returns under the body band only; the band marks the rest.
    """
    spec = bridge.proximity_spec(platform)
    half = np.array([spec["footprint_half_length"], spec["footprint_half_width"]])
    qw, qx, qy, qz = bridge._unit_quaternion(attitude)
    up = np.array(
        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1 - 2 * (qx**2 + qy**2)]
    )
    slope = math.tan(spec["cliff_max_slope"])
    rise = []
    for x, y, z in zip(cloud["x"], cloud["y"], cloud["z"]):
        body = np.array(
            [x + spec["lidar_x"], y, z + spec["lidar_z"] + spec["base_height"]]
        )
        if body[2] >= spec["prox_min_height"]:
            rise.append(False)
            continue
        offset = body - np.append(np.clip(body[:2], -half, half), 0.0)
        height = float(offset @ up)
        reach = math.sqrt(max(float(offset @ offset) - height**2, 0.0))
        rise.append(
            reach <= bridge.RISE_REACH
            and height > max(bridge.RISE_MIN_HEIGHT, reach * slope)
        )
    return np.array(rise)


@pytest.mark.parametrize("roll, pitch", [(0.0, 0.0), (15.0, 0.0), (-8.0, 30.0)])
@pytest.mark.parametrize("platform", sorted(GROUND_PROFILES))
def test_the_height_bound_drops_no_rising_return(platform, roll, pitch):
    """``_rise_mask`` skips low hits early; every one it skips must fail."""
    rng = np.random.default_rng(7)
    spec = bridge.proximity_spec(platform)
    cloud = hits(
        np.column_stack(
            [
                rng.uniform(-2.0, 2.0, 20000) - spec["lidar_x"],
                rng.uniform(-2.0, 2.0, 20000),
                rng.uniform(-0.8, 0.4, 20000) - spec["lidar_z"] - spec["base_height"],
            ]
        )
    )
    attitude = pose(roll, pitch, 40.0)
    pz_floor = cloud["z"] + spec["lidar_z"] + spec["base_height"]
    rise = bridge._rise_mask(
        cloud,
        pz_floor,
        spec["prox_min_height"],
        spec["lidar_x"],
        attitude,
        (spec["footprint_half_length"], spec["footprint_half_width"]),
        spec["cliff_max_slope"],
    )
    expected = rise_reference(cloud, platform, attitude)
    assert expected.any()
    assert np.array_equal(rise, expected)
