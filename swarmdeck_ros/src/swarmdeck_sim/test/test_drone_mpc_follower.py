"""Closed-loop tests for MPCPathFollower against the CJoltDroneModel plant."""

import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
from drone_path_follower import MPCPathFollower, PathFollower  # noqa: E402


def _polyline_deviation(point, path) -> float:
    best = math.inf
    for a, b in zip(path, path[1:]):
        ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
        len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]
        t = 0.0
        if len2 > 1e-12:
            t = (
                (point[0] - a[0]) * ab[0]
                + (point[1] - a[1]) * ab[1]
                + (point[2] - a[2]) * ab[2]
            ) / len2
            t = min(1.0, max(0.0, t))
        near = (a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2])
        best = min(best, math.dist(point, near))
    return best


def _jolt_step(
    pos: np.ndarray,
    vel: np.ndarray,
    target: tuple[float, float, float],
    dt: float = 0.02,
    xy_pos_kp: float = 1.0,
    xy_vel_kp: float = 3.0,
    z_kp: float = 5.0,
    z_kd: float = 6.0,
    mass_kg: float = 0.812,
    v_xy_max: float = 5.5,
    max_tilt_rad: float = 0.5,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Simulate one 50 Hz tick of ARGoS CJoltDroneModel translational dynamics."""
    err = np.array(target, dtype=float) - pos
    v_des_xy = err[:2] * xy_pos_kp
    v_des_norm = math.hypot(v_des_xy[0], v_des_xy[1])
    if v_des_norm > v_xy_max:
        v_des_xy *= v_xy_max / v_des_norm
    a_xy = xy_vel_kp * (v_des_xy - vel[:2])
    a_tilt_max = 9.81 * math.tan(max_tilt_rad)
    a_xy = np.clip(a_xy, -a_tilt_max, a_tilt_max)
    a_z = (z_kp * err[2] - z_kd * vel[2]) / mass_kg
    a_z = max(-8.0, min(8.0, a_z))
    acc = np.array([a_xy[0], a_xy[1], a_z], dtype=float)
    vel_next = vel + acc * dt
    pos_next = pos + vel * dt + 0.5 * acc * dt * dt
    return pos_next, vel_next, acc


def _simulate_course(follower, path, max_steps=1500, dt=0.02, pass_vel=True):
    pos = np.array(path[0], dtype=float)
    vel = np.zeros(3, dtype=float)
    follower.start(path, tuple(pos))
    max_speed = 0.0
    max_dev = 0.0
    max_acc = 0.0
    max_yaw_rate = 0.0
    prev_acc = np.zeros(3, dtype=float)
    prev_yaw = follower.yaw
    jerk_sq_sum = 0.0
    arrived_step = None
    for step in range(max_steps):
        if pass_vel and isinstance(follower, MPCPathFollower):
            target, yaw, arrived = follower.step(tuple(pos), dt, velocity=tuple(vel))
        else:
            target, yaw, arrived = follower.step(tuple(pos), dt)
        if step > 0:
            dyaw = abs(math.atan2(math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw)))
            max_yaw_rate = max(max_yaw_rate, dyaw / dt)
        prev_yaw = yaw
        if arrived:
            arrived_step = step
            break
        pos, vel, acc = _jolt_step(pos, vel, target, dt=dt)
        max_speed = max(max_speed, float(np.linalg.norm(vel)))
        max_dev = max(max_dev, _polyline_deviation(tuple(pos), path))
        max_acc = max(max_acc, float(np.linalg.norm(acc)))
        if step > 0:
            jerk = (acc - prev_acc) / dt
            jerk_sq_sum += float(np.dot(jerk, jerk))
        prev_acc = acc
    steps = arrived_step if arrived_step is not None else max_steps
    rms_jerk = math.sqrt(jerk_sq_sum / max(1, steps - 1))
    return {
        "arrived": arrived_step is not None,
        "time_s": steps * dt,
        "max_speed": max_speed,
        "max_dev": max_dev,
        "max_acc": max_acc,
        "max_yaw_rate": max_yaw_rate,
        "rms_jerk": rms_jerk,
        "end_err": math.dist(tuple(pos), path[-1]),
    }


def test_mpc_high_speed_straight_flight():
    line = [(0.0, 0.0, 1.5), (30.0, 0.0, 1.5)]
    follower = MPCPathFollower(cruise_mps=3.0, accel_mps2=3.0)
    res = _simulate_course(follower, line)
    assert res["arrived"]
    assert res["max_speed"] >= 2.85
    assert res["max_dev"] < 0.05
    assert res["end_err"] <= 0.2


def test_mpc_sharp_90_bend_stays_within_corridor_and_smooth():
    bend = [(0.0, 0.0, 1.5), (8.0, 0.0, 1.5), (8.0, 8.0, 2.5)]
    follower = MPCPathFollower(cruise_mps=3.0, accel_mps2=3.0, max_yaw_rate_rps=1.5)
    res = _simulate_course(follower, bend)
    assert res["arrived"]
    assert res["max_dev"] < 0.20, f"corner deviation {res['max_dev']:.3f} m >= 0.20 m"
    assert res["max_acc"] <= 4.0
    assert res["max_yaw_rate"] <= 1.55


def test_mpc_is_faster_and_smoother_than_carrot_on_multi_bend_course():
    course = [
        (0.0, 0.0, 1.5),
        (10.0, 0.0, 1.5),
        (18.0, 6.0, 1.5),
        (18.0, 16.0, 3.0),
        (10.0, 16.0, 3.0),
    ]
    mpc = MPCPathFollower(cruise_mps=3.0, accel_mps2=3.0)
    carrot = PathFollower(cruise_mps=3.0, accel_mps2=3.0, lead_s=1.0)
    res_mpc = _simulate_course(mpc, course)
    res_carrot = _simulate_course(carrot, course, pass_vel=False)
    assert res_mpc["arrived"] and res_carrot["arrived"]
    assert (
        res_mpc["time_s"] < res_carrot["time_s"]
    ), f"MPC {res_mpc['time_s']:.2f}s not faster than carrot {res_carrot['time_s']:.2f}s"
    assert (
        res_mpc["rms_jerk"] < res_carrot["rms_jerk"]
    ), f"MPC jerk {res_mpc['rms_jerk']:.2f} not smoother than carrot {res_carrot['rms_jerk']:.2f}"
    assert res_mpc["max_dev"] < 0.20


def test_mpc_mid_cruise_splice_keeps_speed_and_smoothness():
    follower = MPCPathFollower(cruise_mps=3.0, accel_mps2=3.0)
    path1 = [(0.0, 0.0, 1.5), (20.0, 0.0, 1.5)]
    pos = np.array(path1[0], dtype=float)
    vel = np.zeros(3, dtype=float)
    follower.start(path1, tuple(pos))
    # Accelerate to cruise (~2.8+ m/s).
    for _ in range(150):
        target, _, _ = follower.step(tuple(pos), 0.02, velocity=tuple(vel))
        pos, vel, _ = _jolt_step(pos, vel, target, dt=0.02)
    assert vel[0] >= 2.7
    # Splice a new extended path starting behind current pose.
    path2 = [(float(pos[0]) - 1.0, 0.0, 1.5), (float(pos[0]) + 20.0, 0.0, 1.5)]
    follower.start(path2, tuple(pos))
    min_vx = vel[0]
    max_ax = 0.0
    for _ in range(50):
        target, _, _ = follower.step(tuple(pos), 0.02, velocity=tuple(vel))
        pos, vel, acc = _jolt_step(pos, vel, target, dt=0.02)
        min_vx = min(min_vx, float(vel[0]))
        max_ax = max(max_ax, abs(float(acc[0])))
    assert min_vx >= 2.5
    assert max_ax <= 3.5


def test_mpc_withdrawn_path_holds_immediately_and_restarts_from_rest():
    follower = MPCPathFollower(cruise_mps=3.0, accel_mps2=3.0)
    line = [(0.0, 0.0, 1.5), (20.0, 0.0, 1.5)]
    pos = np.array(line[0], dtype=float)
    vel = np.zeros(3, dtype=float)
    follower.start(line, tuple(pos))
    for _ in range(100):
        target, _, _ = follower.step(tuple(pos), 0.02, velocity=tuple(vel))
        pos, vel, _ = _jolt_step(pos, vel, target, dt=0.02)
    hold = follower.stop(tuple(pos))
    assert hold == tuple(pos)
    assert follower.speed == 0.0
    assert follower.last_velocity == (0.0, 0.0, 0.0)
    assert follower.last_acceleration == (0.0, 0.0, 0.0)
    # Next path starts cleanly from rest with zero coasting along the old line.
    follower.start([tuple(pos), (float(pos[0]), 5.0, 1.5)], tuple(pos))
    target, _, _ = follower.step(tuple(pos), 0.02, velocity=(0.0, 0.0, 0.0))
    assert abs(target[0] - float(pos[0])) < 1e-6
    assert 0.0 < target[1] < 1.0
    assert follower.speed < 0.1


def test_mpc_50hz_realtime_solve_budget():
    course = [(0.0, 0.0, 1.5), (10.0, 0.0, 1.5), (10.0, 10.0, 2.5)]
    follower = MPCPathFollower(cruise_mps=3.0, accel_mps2=3.0)
    follower.start(course, course[0])
    pos = np.array(course[0], dtype=float)
    vel = np.zeros(3, dtype=float)
    t0 = time.perf_counter()
    for _ in range(500):
        target, _, _ = follower.step(tuple(pos), 0.02, velocity=tuple(vel))
        pos, vel, _ = _jolt_step(pos, vel, target, dt=0.02)
    elapsed = time.perf_counter() - t0
    assert elapsed < 0.35, f"500 MPC ticks took {elapsed:.3f}s (> 0.35s)"


def test_mpc_corridor_reaches_high_cruise_speed():
    """A 25 m corridor with gentle <= 5 deg bends should cruise near 3.5 m/s."""
    path = [
        (0.0, 0.0, 1.5),
        (8.0, 0.0, 1.5),
        (16.0, 0.5, 1.5),
        (25.0, 0.5, 1.5),
    ]
    follower = MPCPathFollower(cruise_mps=3.5, accel_mps2=3.2)
    res = _simulate_course(follower, path, max_steps=1500)
    assert res["arrived"]
    assert res["max_speed"] >= 3.2, f"corridor max_speed={res['max_speed']:.2f} < 3.2"
    assert res["max_dev"] < 0.15, f"corridor max_dev={res['max_dev']:.3f} >= 0.15"


def test_mpc_sharp_90_bend_at_4mps_stays_safe():
    bend = [(0.0, 0.0, 1.5), (10.0, 0.0, 1.5), (10.0, 10.0, 2.5)]
    follower = MPCPathFollower(cruise_mps=4.0, accel_mps2=3.5, max_yaw_rate_rps=1.5)
    res = _simulate_course(follower, bend)
    assert res["arrived"]
    assert (
        res["max_dev"] < 0.22
    ), f"4 m/s 90-deg corner dev {res['max_dev']:.3f} m >= 0.22 m"
    assert res["max_yaw_rate"] <= 1.55


def test_mpc_snag_recovery_pulls_back_to_certified_path():
    bend = [(0.0, 0.0, 1.5), (1.0, 0.0, 1.5), (1.0, 10.0, 1.5)]
    follower = MPCPathFollower(cruise_mps=3.5, accel_mps2=3.2)
    pinned = (0.0, 0.35, 1.5)
    follower.start(bend, pinned)
    target = pinned
    for _ in range(100):
        target, _, _ = follower.step(pinned, 0.02, velocity=(0.0, 0.0, 0.0))
    assert (
        target[1] < pinned[1]
    ), f"snag recovery should pull back toward y=0 certified path, got y={target[1]:.3f}"


def test_mpc_dense_smooth_3d_curve_respects_lateral_accel_and_stays_tight():
    """A dense 0.4 m smooth 3D curve (R = 0.9 m + climb) must bound corner speed
    by its true osculating radius so the drone never overshoots into outer walls."""
    pts = [(0.0, 0.0, 1.5), (3.0, 0.0, 1.5)]
    # 90-degree smooth circular fillet of radius R = 0.9 m around (3.0, 0.9),
    # sampled every ~0.35 m while climbing smoothly.
    r = 0.9
    steps = 8
    for k in range(1, steps + 1):
        ang = -0.5 * math.pi + (0.5 * math.pi) * (k / steps)
        pts.append(
            (3.0 + r * math.cos(ang), 0.9 + r * math.sin(ang), 1.5 + 0.5 * (k / steps))
        )
    pts.append((3.0 + r, 5.0, 2.5))
    follower = MPCPathFollower(cruise_mps=3.5, accel_mps2=3.2)
    res = _simulate_course(follower, pts, max_steps=1500)
    assert res["arrived"]
    assert (
        res["max_dev"] < 0.16
    ), f"dense curve overshoot {res['max_dev']:.3f} m >= 0.16 m"
    assert res["max_speed"] >= 2.2, f"dense curve too slow {res['max_speed']:.2f} m/s"
