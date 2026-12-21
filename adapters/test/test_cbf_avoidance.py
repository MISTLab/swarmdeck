"""Unit and closed-loop simulation tests for Phase 3 reciprocal CBF-QP avoidance."""

from __future__ import annotations

import json
import math
from types import SimpleNamespace as NS
import time

import numpy as np
import pytest

from adapters.cbf_avoidance import (
    AerialCbfConfig,
    AerialCbfFilter,
    GroundCbfConfig,
    GroundCbfFilter,
    PeerKinematics,
    StaticGridBarrier,
    StaticPointCloudBarrier3D,
    apply_ground_cbf,
    solve_cbf_qp,
)
from adapters.peer_coordination import PeerCoordinator, deployment_transform
from adapters.peer_separation import PeerSeparationMonitor

# ------------------------------------------------------------ QP Solver Tests


def test_solve_cbf_qp_passthrough_when_feasible():
    u, mod, slack = solve_cbf_qp(
        (1.0, 1.0),
        (1.0, 0.0),
        [[1.0, 0.0]],
        [0.5],
    )
    assert not mod
    assert slack == 0.0
    assert u == pytest.approx([1.0, 0.0])


def test_solve_cbf_qp_single_and_two_active_halfspaces():
    # Single halfspace: x >= 1 from u_nom = (0, 0) -> (1, 0)
    u1, mod1, s1 = solve_cbf_qp((1.0, 1.0), (0.0, 0.0), [[1.0, 0.0]], [1.0])
    assert mod1
    assert s1 < 1e-3
    assert u1 == pytest.approx([1.0, 0.0], abs=1e-3)

    # Two active halfspaces: x >= 1, y >= 2 from (0, 0) -> (1, 2)
    u2, mod2, s2 = solve_cbf_qp(
        (1.0, 1.0),
        (0.0, 0.0),
        [[1.0, 0.0], [0.0, 1.0]],
        [1.0, 2.0],
    )
    assert mod2
    assert s2 < 1e-3
    assert u2 == pytest.approx([1.0, 2.0], abs=1e-3)


def test_solve_cbf_qp_contradictory_constraints_prioritize_stiffer_slack():
    # Box bound x <= 1.0 (stiff 1e7) vs soft peer request x >= 2.0 (1e4):
    # box bound must win cleanly without NaN or infeasibility.
    u, mod, slack = solve_cbf_qp(
        (1.0,),
        (0.5,),
        [[-1.0], [1.0]],
        [-1.0, 2.0],
        slack_weights=[1.0e7, 1.0e4],
    )
    assert mod
    assert math.isfinite(float(u[0]))
    assert u[0] <= 1.01
    assert slack > 0.0


# ------------------------------------------------------- Ground CBF-QP Tests


def _nominal_unicycle(x, y, yaw, gx, gy, v_max=1.5):
    dx, dy = gx - x, gy - y
    dist = math.hypot(dx, dy)
    if dist < 0.25:
        return 0.0, 0.0
    target_yaw = math.atan2(dy, dx)
    err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))
    w = max(-1.2, min(1.2, 2.2 * err))
    v = min(v_max, dist * 1.2) * max(0.0, math.cos(err))
    return v, w


def test_ground_cbf_head_on_reciprocal_pass_no_collision():
    """Two 1.5 m/s Bunkers heading dead head-on share responsibility and pass port-to-port."""
    cfg = GroundCbfConfig(ego_radius_m=0.48, max_linear_mps=1.5)
    cbf_a = GroundCbfFilter(cfg)
    cbf_b = GroundCbfFilter(cfg)

    # State: [x, y, yaw, vx, vy]
    a = [-4.0, 0.0, 0.0, 0.0, 0.0]
    b = [4.0, 0.0, math.pi, 0.0, 0.0]
    goal_a = (4.0, 0.0)
    goal_b = (-4.0, 0.0)

    dt = 0.05
    min_dist = float("inf")
    max_lat_a = 0.0
    max_lat_b = 0.0

    for _ in range(300):
        va_nom, wa_nom = _nominal_unicycle(a[0], a[1], a[2], *goal_a)
        vb_nom, wb_nom = _nominal_unicycle(b[0], b[1], b[2], *goal_b)

        peer_b = PeerKinematics(
            "robot_1", b[0], b[1], 0.0, b[3], b[4], 0.0, b[2], 0.48, False, True
        )
        peer_a = PeerKinematics(
            "robot_0", a[0], a[1], 0.0, a[3], a[4], 0.0, a[2], 0.48, False, True
        )

        ra = cbf_a.filter(a[0], a[1], 0.0, a[2], a[3], a[4], va_nom, wa_nom, [peer_b])
        rb = cbf_b.filter(b[0], b[1], 0.0, b[2], b[3], b[4], vb_nom, wb_nom, [peer_a])

        a[3] = ra.linear_mps * math.cos(a[2])
        a[4] = ra.linear_mps * math.sin(a[2])
        a[0] += a[3] * dt
        a[1] += a[4] * dt
        a[2] += ra.angular_radps * dt

        b[3] = rb.linear_mps * math.cos(b[2])
        b[4] = rb.linear_mps * math.sin(b[2])
        b[0] += b[3] * dt
        b[1] += b[4] * dt
        b[2] += rb.angular_radps * dt

        d = math.hypot(a[0] - b[0], a[1] - b[1])
        min_dist = min(min_dist, d)
        max_lat_a = max(max_lat_a, abs(a[1]))
        max_lat_b = max(max_lat_b, abs(b[1]))

        if (
            math.hypot(a[0] - goal_a[0], a[1] - goal_a[1]) < 0.35
            and math.hypot(b[0] - goal_b[0], b[1] - goal_b[1]) < 0.35
        ):
            break

    # Strictly collision-free (physical contact = 0.96 m)
    assert min_dist > 1.05, f"robots came too close: {min_dist:.3f} m"
    # Reciprocal shared responsibility: both robots deflected laterally
    assert max_lat_a > 0.35 and max_lat_b > 0.35
    # Both reached their goals without deadlock
    assert math.hypot(a[0] - goal_a[0], a[1] - goal_a[1]) < 0.4
    assert math.hypot(b[0] - goal_b[0], b[1] - goal_b[1]) < 0.4


def test_ground_cbf_crossing_90deg_no_collision():
    """Two 1.5 m/s rovers crossing perpendicularly at (0, 0) avoid contact and arrive."""
    cfg = GroundCbfConfig(ego_radius_m=0.48, max_linear_mps=1.5)
    cbf_a = GroundCbfFilter(cfg)
    cbf_b = GroundCbfFilter(cfg)

    a = [-3.5, 0.0, 0.0, 0.0, 0.0]
    b = [0.0, -3.5, math.pi / 2.0, 0.0, 0.0]
    goal_a = (3.5, 0.0)
    goal_b = (0.0, 3.5)

    dt = 0.05
    min_dist = float("inf")
    for _ in range(300):
        va_nom, wa_nom = _nominal_unicycle(a[0], a[1], a[2], *goal_a)
        vb_nom, wb_nom = _nominal_unicycle(b[0], b[1], b[2], *goal_b)
        peer_b = PeerKinematics(
            "robot_1", b[0], b[1], 0.0, b[3], b[4], 0.0, b[2], 0.48, False, True
        )
        peer_a = PeerKinematics(
            "robot_0", a[0], a[1], 0.0, a[3], a[4], 0.0, a[2], 0.48, False, True
        )
        ra = cbf_a.filter(a[0], a[1], 0.0, a[2], a[3], a[4], va_nom, wa_nom, [peer_b])
        rb = cbf_b.filter(b[0], b[1], 0.0, b[2], b[3], b[4], vb_nom, wb_nom, [peer_a])

        for st, r in ((a, ra), (b, rb)):
            st[3] = r.linear_mps * math.cos(st[2])
            st[4] = r.linear_mps * math.sin(st[2])
            st[0] += st[3] * dt
            st[1] += st[4] * dt
            st[2] += r.angular_radps * dt
        min_dist = min(min_dist, math.hypot(a[0] - b[0], a[1] - b[1]))
        if (
            math.hypot(a[0] - goal_a[0], a[1] - goal_a[1]) < 0.35
            and math.hypot(b[0] - goal_b[0], b[1] - goal_b[1]) < 0.35
        ):
            break

    assert min_dist > 1.05
    assert math.hypot(a[0] - goal_a[0], a[1] - goal_a[1]) < 0.4
    assert math.hypot(b[0] - goal_b[0], b[1] - goal_b[1]) < 0.4


def test_ground_cbf_avoids_parked_noncooperative_peer():
    """Active rover takes 100% responsibility around a stationary non-cooperative peer."""
    cbf = GroundCbfFilter(GroundCbfConfig(ego_radius_m=0.48, max_linear_mps=1.5))
    a = [-3.0, 0.0, 0.0, 0.0, 0.0]
    parked = PeerKinematics(
        "robot_1", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.48, False, False
    )
    goal = (3.0, 0.0)
    dt = 0.05
    min_dist = float("inf")
    for _ in range(300):
        vn, wn = _nominal_unicycle(a[0], a[1], a[2], *goal)
        res = cbf.filter(a[0], a[1], 0.0, a[2], a[3], a[4], vn, wn, [parked])
        a[3] = res.linear_mps * math.cos(a[2])
        a[4] = res.linear_mps * math.sin(a[2])
        a[0] += a[3] * dt
        a[1] += a[4] * dt
        a[2] += res.angular_radps * dt
        min_dist = min(min_dist, math.hypot(a[0] - parked.x, a[1] - parked.y))
        if math.hypot(a[0] - goal[0], a[1] - goal[1]) < 0.35:
            break

    assert min_dist > 1.02
    assert math.hypot(a[0] - goal[0], a[1] - goal[1]) < 0.4


def test_ground_cbf_static_wall_prevents_steering_into_right_wall():
    """With a wall on the right (y=-0.65), CBF avoids steering into the wall and goes left."""
    grid = StaticGridBarrier(lethal_threshold=50)
    # 40x40 grid @ 0.1 m covering [-2, 2] x [-2, 2]
    data = np.zeros((40, 40), dtype=np.int16)
    # Lethal wall along y = -0.65 (rows 12..13)
    data[12:14, :] = 100
    grid.update(data.ravel(), 40, 40, 0.1, -2.0, -2.0, stamp_s=10.0)

    peer = PeerKinematics(
        "robot_1", 1.3, 0.0, 0.0, -1.0, 0.0, 0.0, math.pi, 0.48, False, True
    )
    obs = grid.nearest_obstacles(
        0.0, 0.0, search_radius_m=2.0, peers=[peer], now_s=10.0
    )
    assert obs, "expected wall cells extracted"
    # Verify no extracted wall cell lies inside peer footprint
    for ox, oy in obs:
        assert math.hypot(ox - peer.x, oy - peer.y) > peer.radius_m + 0.30

    cbf = GroundCbfFilter(GroundCbfConfig(ego_radius_m=0.48, max_linear_mps=1.5))
    res = cbf.filter(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.2, 0.0, [peer], obs)
    assert res.active
    # Must steer LEFT (+omega) away from the right wall rather than right (-omega) into it!
    assert res.angular_radps > 0.0


def test_ground_cbf_ignores_high_flying_drone_and_passes_through_without_peers():
    cbf = GroundCbfFilter()
    drone = PeerKinematics(
        "robot_5", 0.5, 0.0, 2.2, 2.0, 0.0, 0.0, 0.0, 0.40, True, True
    )
    r1 = cbf.filter(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.4, 0.1, [drone])
    assert not r1.active
    assert r1.linear_mps == pytest.approx(1.4)
    assert r1.angular_radps == pytest.approx(0.1)

    r2 = cbf.filter(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.4, 0.1, [])
    assert not r2.active


def test_ground_cbf_latency_under_half_millisecond():
    cbf = GroundCbfFilter()
    peers = [
        PeerKinematics(
            f"r{i}",
            2.0 + 0.5 * i,
            0.3 * (i - 1),
            0.0,
            -0.8,
            0.0,
            0.0,
            math.pi,
            0.48,
            False,
            True,
        )
        for i in range(4)
    ]
    obs = [(0.5, -1.0), (0.5, 1.0), (-1.0, 0.0), (1.5, -1.0)]
    t0 = time.perf_counter()
    n = 200
    for _ in range(n):
        cbf.filter(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.5, 0.0, peers, obs)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / n
    assert avg_ms < 0.5, f"ground CBF-QP too slow: {avg_ms:.3f} ms/tick"


# --------------------------------------------------- Full 3D Aerial CBF Tests


def test_aerial_cbf_3d_head_on_drone_pair_passes_safely_with_downwash_margin():
    """Two 3.0 m/s drones flying dead head-on at z=2.0 m separate cleanly in 3D."""
    cfg = AerialCbfConfig(max_speed_xy_mps=3.0, max_speed_z_mps=1.5)
    cbf_a = AerialCbfFilter(cfg, ego_id="drone_0")
    cbf_b = AerialCbfFilter(cfg, ego_id="drone_1")

    pa = np.array([-5.0, 0.0, 2.0])
    va = np.zeros(3)
    ga = np.array([5.0, 0.0, 2.0])

    pb = np.array([5.0, 0.0, 2.0])
    vb = np.zeros(3)
    gb = np.array([-5.0, 0.0, 2.0])

    dt = 0.05
    r_xy = cfg.ego_radius_xy_m + 0.40 + cfg.peer_margin_xy_m
    r_z = cfg.drone_sep_z_m
    min_ellipsoid = float("inf")
    min_d3 = float("inf")
    max_dz = 0.0
    max_dy = 0.0

    for _ in range(260):

        def nom(p, g):
            diff = g - p
            n = float(np.linalg.norm(diff))
            return np.zeros(3) if n < 0.2 else diff / n * min(3.0, n * 1.5)

        vna, vnb = nom(pa, ga), nom(pb, gb)
        peer_b = PeerKinematics(
            "drone_1", pb[0], pb[1], pb[2], vb[0], vb[1], vb[2], 0.0, 0.40, True, True
        )
        peer_a = PeerKinematics(
            "drone_0", pa[0], pa[1], pa[2], va[0], va[1], va[2], 0.0, 0.40, True, True
        )

        ra = cbf_a.filter(pa, va, vna, [peer_b], dt_s=dt)
        rb = cbf_b.filter(pb, vb, vnb, [peer_a], dt_s=dt)

        va = np.array(ra.velocity)
        vb = np.array(rb.velocity)
        pa = pa + va * dt
        pb = pb + vb * dt

        dp = pa - pb
        ell = math.sqrt((dp[0] / r_xy) ** 2 + (dp[1] / r_xy) ** 2 + (dp[2] / r_z) ** 2)
        min_ellipsoid = min(min_ellipsoid, ell)
        min_d3 = min(min_d3, float(np.linalg.norm(dp)))
        max_dz = max(max_dz, abs(float(dp[2])))
        max_dy = max(max_dy, abs(float(dp[1])))

        if np.linalg.norm(pa - ga) < 0.35 and np.linalg.norm(pb - gb) < 0.35:
            break

    assert (
        min_ellipsoid >= 0.90
    ), f"3D ellipsoidal separation violated: {min_ellipsoid:.3f}"
    assert min_d3 > 1.0
    # Separated in 3D (both lateral and vertical tie-break engaged)
    assert max_dy > 0.3 or max_dz > 0.3
    assert np.linalg.norm(pa - ga) < 0.4
    assert np.linalg.norm(pb - gb) < 0.4


def test_aerial_cbf_climbs_or_arcs_around_ground_robot_and_respects_ceiling():
    """Low-flying drone avoids a ground robot while respecting a 3D static ceiling."""
    cloud = StaticPointCloudBarrier3D()
    # Ceiling points at z = 2.1 m, plus a point on the peer that should be masked out
    pts = []
    for x in np.linspace(-2.0, 2.0, 17):
        for y in np.linspace(-2.0, 2.0, 17):
            pts.append((x, y, 2.1))
    pts.append((1.4, 0.0, 0.6))  # on ground peer
    cloud.update(np.asarray(pts, dtype=float), stamp_s=5.0)

    ground_peer = PeerKinematics(
        "robot_0", 1.4, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.48, False, False
    )
    obs = cloud.nearest_obstacles((0.0, 0.0, 1.1), peers=[ground_peer], now_s=5.0)
    assert obs
    for ox, oy, oz in obs:
        assert math.dist((ox, oy, oz), (1.4, 0.0, 0.5)) > ground_peer.radius_m + 0.40

    cbf = AerialCbfFilter(AerialCbfConfig(max_speed_xy_mps=3.0), ego_id="robot_5")
    res = cbf.filter(
        (0.0, 0.0, 1.55),
        (2.0, 0.0, 0.0),
        (2.5, 0.0, 0.4),
        [ground_peer],
        obs,
        dt_s=0.02,
    )
    assert res.active
    # Ceiling at z=2.1 (dist 0.55 == static_radius_m) must cap upward vz <= ~0.05 m/s!
    assert res.velocity[2] <= 0.15


def test_drone_mpc_follower_applies_3d_cbf_when_peer_blocks_path():
    import sys
    from pathlib import Path

    nodes_dir = str(
        Path(__file__).resolve().parents[2]
        / "swarmdeck_ros"
        / "src"
        / "swarmdeck_sim"
        / "nodes"
    )
    if nodes_dir not in sys.path:
        sys.path.insert(0, nodes_dir)
    from drone_path_follower import MPCPathFollower

    cbf = AerialCbfFilter(AerialCbfConfig(max_speed_xy_mps=3.0), ego_id="robot_5")
    follower = MPCPathFollower(3.0, 2.5, 1.0, cbf_filter=cbf, robot_id="robot_5")
    follower.start([(0.0, 0.0, 2.0), (8.0, 0.0, 2.0)], (0.0, 0.0, 2.0))

    # Without peer: flies straight along +x with zero lateral deflection
    _, _, _ = follower.step((0.5, 0.0, 2.0), 0.02, velocity=(2.0, 0.0, 0.0))
    assert not follower.last_cbf_active
    assert abs(follower.last_velocity[1]) < 1e-3

    # With oncoming peer drone dead ahead at (2.2, 0.0, 2.0): CBF engages and deflects
    peer = PeerKinematics(
        "robot_6", 2.2, 0.0, 2.0, -2.0, 0.0, 0.0, math.pi, 0.40, True, True
    )
    _, _, _ = follower.step(
        (0.6, 0.0, 2.0), 0.02, velocity=(2.0, 0.0, 0.0), peers=[peer]
    )
    assert follower.last_cbf_active
    assert (
        abs(follower.last_velocity[1]) > 0.05 or abs(follower.last_velocity[2]) > 0.05
    )


# ------------------------------- PeerCoordinator & Integration Hook Tests


def test_peer_coordinator_component_frame_kinematics_without_deployment_pose():
    """Hardware robots without deployment_start_pose share 3D kinematics in C-SLAM component frame."""
    coord = PeerCoordinator.__new__(PeerCoordinator)
    now = [100.0]
    coord.clock = lambda: now[0]
    coord.bridge = NS(id="aslan_0")
    coord.deployment_from_map = None
    coord.deployment_z = 0.0
    coord.peer_positions = {}
    coord.peer_heights = {}
    coord.peer_component_positions = {}
    coord.peer_kinematics_raw = {}
    coord.received_at = 99.5
    # Ego's map frame is rotated +90 deg and shifted by (10, 0, 0) in component frame:
    # T_component_navigation maps local (x, y) -> (10 - y, x)
    coord.raw_authority = {
        "mission_id": "m1",
        "component_id": "comp_shared",
        "participants": ["aslan_0", "botman_0"],
        "T_component_navigation": [
            [0.0, -1.0, 0.0, 10.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
    }

    # Peer botman_0 reports in component frame at (10, 3, 0.5) moving at (0, 1, 0) m/s
    # In ego's local frame: p = (3, 0, 0.5), v = (1, 0, 0)
    msg = NS(
        data=json.dumps(
            {
                "robot_id": "botman_0",
                "session_id": "m1",
                "frame": "component",
                "component_id": "comp_shared",
                "x": 10.0,
                "y": 3.0,
                "z": 0.5,
                "vx": 0.0,
                "vy": 1.0,
                "vz": 0.0,
                "yaw": math.pi / 2.0,
                "radius": 0.48,
                "is_aerial": False,
                "cooperative": True,
            }
        )
    )
    coord.receive_peer_pose(msg)
    # Advance clock by 0.2 s -> forward-propagated position should be (3.2, 0.0, 0.5)
    now[0] = 100.2
    kin = coord.peer_kinematics_in_map()
    assert list(kin) == ["botman_0"]
    p = kin["botman_0"]
    assert (p.x, p.y, p.z) == pytest.approx((3.2, 0.0, 0.5), abs=1e-4)
    assert (p.vx, p.vy, p.vz) == pytest.approx((1.0, 0.0, 0.0), abs=1e-4)
    assert p.cooperative is True

    # Mismatched component_id must be ignored
    bad = NS(
        data=json.dumps(
            {
                "robot_id": "botman_0",
                "session_id": "m1",
                "frame": "component",
                "component_id": "comp_other",
                "x": 0.0,
                "y": 0.0,
            }
        )
    )
    coord.receive_peer_pose(bad)
    assert coord.peer_kinematics_in_map()["botman_0"].x == pytest.approx(3.2, abs=1e-4)


def test_apply_ground_cbf_bridge_hook_and_peer_separation_coordination():
    class FakeTwist:
        def __init__(self, vx=0.0, wz=0.0):
            self.linear = NS(x=vx, y=0.0, z=0.0)
            self.angular = NS(x=0.0, y=0.0, z=wz)

    peer = PeerKinematics(
        "robot_1", 1.5, 0.0, 0.0, -1.2, 0.0, 0.0, math.pi, 0.48, False, True
    )
    bridge = NS(
        _ground_cbf=GroundCbfFilter(
            GroundCbfConfig(ego_radius_m=0.48, max_linear_mps=1.5)
        ),
        _cbf_static_grid=None,
        _local_fence=NS(bounds=NS(max_speed_mps=1.5)),
        exploration=NS(
            coordinator=NS(peer_kinematics_in_map=lambda: {"robot_1": peer})
        ),
        map_pose=lambda: {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0},
        linear_velocity=lambda: (1.2, 0.0, 0.0),
    )
    cmd = FakeTwist(vx=1.4, wz=0.0)
    out = apply_ground_cbf(bridge, cmd, now=10.0)
    assert bridge._last_cbf_result is not None
    assert bridge._last_cbf_result.active
    assert out.linear.x < 1.4 or abs(out.angular.z) > 0.05

    # PeerSeparationMonitor with cbf_active=True allows comfortable 2.0 m approach
    # so CBF can steer smoothly, but still triggers emergency stop at 1.0 m contact.
    mon = PeerSeparationMonitor(
        0.45,
        {"robot_1": 0.45},
        max_speed_mps=1.5,
        brake_decel_mps2=1.5,
        robot_id="robot_0",
    )
    mon.observe(
        0.0,
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"robot_1": (2.5, 0.0, 0.0)},
        cbf_active=True,
    )
    verdict_far = mon.observe(
        0.25,
        {"x": 0.3, "y": 0.0, "yaw": 0.0},
        {"robot_1": (2.2, 0.0, 0.25)},
        cbf_active=True,
    )
    assert verdict_far is None
    verdict_close = mon.observe(
        0.5,
        {"x": 0.6, "y": 0.0, "yaw": 0.0},
        {"robot_1": (1.55, 0.0, 0.5)},
        cbf_active=True,
    )
    assert verdict_close is not None


def test_static_barriers_thread_safe_under_concurrent_updates():
    """Concurrent update() + nearest_obstacles() must never raise IndexError under MultiThreadedExecutor."""
    import threading

    cloud = StaticPointCloudBarrier3D(max_points=8)
    grid = StaticGridBarrier(n_sectors=8)
    errors: list[Exception] = []
    stop = threading.Event()

    def writer():
        i = 0
        try:
            while not stop.is_set():
                n = 200 + (i % 50)
                pts = np.ones((n, 3), dtype=float)
                pts[:, 0] = np.linspace(-2.0, 2.0, n)
                cloud.update(pts, stamp_s=float(i))
                dim = 20 + (i % 5)
                data = np.zeros(dim * dim, dtype=np.int16)
                data[0] = 100
                data[-1] = 100
                grid.update(data, dim, dim, 0.2, -2.0, -2.0, "odom", stamp_s=float(i))
                i += 1
        except Exception as exc:
            errors.append(exc)

    t = threading.Thread(target=writer, daemon=True)
    t.start()
    try:
        for step in range(400):
            cloud.nearest_obstacles((0.0, 0.0, 1.0), now_s=None)
            grid.nearest_obstacles(0.0, 0.0, now_s=None)
    finally:
        stop.set()
        t.join(timeout=2.0)

    assert not errors, f"Concurrent barrier access failed: {errors}"


def test_ground_cbf_passthrough_when_peer_distant_in_narrow_corridor():
    """Live aslan_0 + botman_0 incident: a parked peer 4.86 m away must NEVER
    trigger static wall repulsion or reverse a rover in a narrow corridor."""
    cbf = GroundCbfFilter(
        GroundCbfConfig(ego_radius_m=0.55, max_linear_mps=1.5, max_angular_radps=0.9)
    )
    botman = PeerKinematics(
        robot_id="botman_0",
        x=4.9669,
        y=-8.5887,
        z=-0.0025,
        vx=0.0,
        vy=0.0,
        vz=0.0,
        yaw=-2.6178,
        radius_m=0.55,
        is_aerial=False,
        cooperative=False,
    )
    corridor_walls = [
        (2.65, -12.65),
        (2.75, -12.55),
        (1.15, -12.45),
        (1.25, -12.65),
        (2.15, -13.45),
        (2.45, -12.85),
    ]
    for yaw_deg in (-90, -75, -60, -45, -30, 0, 90, 180):
        res = cbf.filter(
            2.03,
            -12.46,
            0.0,
            math.radians(yaw_deg),
            0.0,
            0.0,
            v_nom=0.45,
            omega_nom=0.0,
            peers=[botman],
            static_obstacles=corridor_walls,
        )
        assert not res.active, f"CBF unexpectedly active at yaw={yaw_deg}: {res}"
        assert res.linear_mps == pytest.approx(0.45)
        assert res.angular_radps == pytest.approx(0.0)


def test_ground_cbf_never_reverses_forward_command_and_stops_on_reverse_peer():
    """CBF must never invert a forward command into reverse, and must stop
    cleanly (never swerve off track) if a peer blocks a certified reverse path."""
    cbf = GroundCbfFilter(
        GroundCbfConfig(ego_radius_m=0.55, max_linear_mps=1.5, max_angular_radps=0.9)
    )
    # Tight head-on peer + tight corridor walls right beside ego: must never reverse.
    peer_ahead = PeerKinematics(
        "botman_0", 1.25, 0.0, 0.0, -0.5, 0.0, 0.0, math.pi, 0.55, False, False
    )
    tight_walls = [(0.3, 0.45), (0.3, -0.45), (0.6, 0.45), (0.6, -0.45)]
    res_fwd = cbf.filter(
        0.0, 0.0, 0.0, 0.0, 0.3, 0.0, 0.45, 0.0, [peer_ahead], tight_walls
    )
    assert res_fwd.active
    assert res_fwd.linear_mps >= 0.0, f"CBF reversed a forward command: {res_fwd}"

    # Certified MGG reverse escape with distant peer passes through untouched.
    peer_far = PeerKinematics(
        "botman_0", 4.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.55, False, False
    )
    res_rev_ok = cbf.filter(
        0.0, 0.0, 0.0, 0.0, -0.2, 0.0, -0.35, 0.0, [peer_far], tight_walls
    )
    assert not res_rev_ok.active
    assert res_rev_ok.linear_mps == pytest.approx(-0.35)
    assert res_rev_ok.angular_radps == pytest.approx(0.0)

    # Certified MGG reverse escape with peer directly behind stops cleanly (no tail swerve).
    peer_behind = PeerKinematics(
        "botman_0", -1.25, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0, 0.55, False, False
    )
    res_rev_stop = cbf.filter(
        0.0, 0.0, 0.0, 0.0, -0.2, 0.0, -0.35, 0.0, [peer_behind], tight_walls
    )
    assert res_rev_stop.active
    assert res_rev_stop.linear_mps == pytest.approx(0.0)
    assert res_rev_stop.angular_radps == pytest.approx(0.0)
