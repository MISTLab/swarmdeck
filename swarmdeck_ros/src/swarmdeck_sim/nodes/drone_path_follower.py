#!/usr/bin/env python3
"""Fly MGG's local paths (fleet.drone.planner: mgg): a FollowPath action
server, as Nav2's controller is for the ground robots, whose output is the
drone's PositionCommand on /<robot>/flight/follower_cmd.

    python3 drone_path_follower.py --robot robot_0 --cruise-mps 1.5

The adapter hands it only a path's commitment (adapters/local_path.py
committed_route), so stopping at a path's end is stopping within it. A path
cut there (goal_checker_id "commitment") is held at its end, never
succeeded: only a path's own end finishes it, as Nav2's controller does. The
command is a carrot on the path, `lead_s` of the commanded speed ahead of
the drone's progress and never past the end: the simulated position
controller (proportional on position) flies at about that speed, round the
path's bends rather than along a tangent, and slows into the end on its own.
The setpoint relay forwards the command as sent (drone_setpoint.py).
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np

_REPO_ROOT = str(Path(__file__).resolve().parents[4])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from adapters.cbf_avoidance import (  # noqa: E402
    AerialCbfConfig,
    AerialCbfFilter,
    PeerKinematics,
    StaticPointCloudBarrier3D,
)


class PathFollower:
    """The carrot along one path at a time. No ROS here."""

    def __init__(self, cruise_mps, accel_mps2, lead_s, arrive_m=0.2):
        self.cruise, self.accel, self.lead = cruise_mps, accel_mps2, lead_s
        self.arrive = arrive_m
        self.points: list[tuple[float, float, float]] = []
        self.arcs: list[float] = []
        self.index = 0  # segment the drone's progress is on
        self.progress = 0.0
        self.speed = 0.0  # commanded, kept across paths: a splice never stops it
        self.yaw = 0.0

    def start(self, points, pose) -> None:
        self.points = [tuple(map(float, p)) for p in points]
        self.arcs = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.arcs.append(self.arcs[-1] + math.dist(a, b))
        self.index, self.progress = 0, 0.0
        self._project(pose, everywhere=True)

    def _project(self, pose, everywhere=False) -> None:
        if len(self.points) < 2:
            return
        last = len(self.points) - 2
        low, high = (0, last) if everywhere else (self.index, min(last, self.index + 3))
        best = None
        for i in range(low, high + 1):
            a, b = self.points[i], self.points[i + 1]
            ab = [q - p for p, q in zip(a, b)]
            length2 = sum(c * c for c in ab)
            t = 0.0
            if length2 > 0:
                t = sum((pose[k] - a[k]) * ab[k] for k in range(3)) / length2
                t = min(1.0, max(0.0, t))
            near = [a[k] + t * ab[k] for k in range(3)]
            distance = math.dist(near, pose)
            if best is None or distance < best[0] - 1e-9:
                best = (distance, i, self.arcs[i] + t * math.sqrt(length2))
        if everywhere or best[2] >= self.progress:
            _, self.index, self.progress = best

    def _interp(self, s: float) -> tuple[float, float, float]:
        s = min(max(s, 0.0), self.arcs[-1])
        i = max(0, min(len(self.points) - 2, self.index))
        while i + 1 < len(self.arcs) - 1 and self.arcs[i + 1] < s:
            i += 1
        a, b = self.points[i], self.points[min(i + 1, len(self.points) - 1)]
        length = self.arcs[min(i + 1, len(self.arcs) - 1)] - self.arcs[i]
        t = (s - self.arcs[i]) / length if length > 0 else 1.0
        return tuple(a[k] + t * (b[k] - a[k]) for k in range(3))

    def _safe_lookahead(self, s_end: float, max_cut: float = 0.20) -> float:
        """Cap the carrot arc length so the straight chord from progress to
        carrot never cuts inside any intermediate bend by more than max_cut."""
        if len(self.points) < 3 or s_end <= self.progress:
            return s_end
        start = self._interp(self.progress)
        verts = [
            (self.arcs[k], self.points[k])
            for k in range(self.index + 1, len(self.points) - 1)
            if self.progress + 1e-6 < self.arcs[k] < s_end - 1e-6
        ]
        if not verts:
            return s_end
        limit = s_end
        for arc_v, v in verts:
            if arc_v >= limit:
                break
            end = self._interp(limit)
            ab = (end[0] - start[0], end[1] - start[1], end[2] - start[2])
            len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]
            t = (
                (
                    (v[0] - start[0]) * ab[0]
                    + (v[1] - start[1]) * ab[1]
                    + (v[2] - start[2]) * ab[2]
                )
                / len2
                if len2 > 1e-12
                else 0.0
            )
            t = min(1.0, max(0.0, t))
            proj = (
                start[0] + t * ab[0],
                start[1] + t * ab[1],
                start[2] + t * ab[2],
            )
            if math.dist(v, proj) > max_cut:
                limit = arc_v
                break
        return limit

    def point_at(self, s: float) -> tuple[float, float, float]:
        s = min(max(s, 0.0), self.arcs[-1])
        i = max(0, min(len(self.points) - 2, self.index))
        while i + 1 < len(self.arcs) - 1 and self.arcs[i + 1] < s:
            i += 1
        a, b = self.points[i], self.points[min(i + 1, len(self.points) - 1)]
        length = self.arcs[min(i + 1, len(self.arcs) - 1)] - self.arcs[i]
        t = (s - self.arcs[i]) / length if length > 0 else 1.0
        if length > 0:
            dx, dy = b[0] - a[0], b[1] - a[1]
            if math.hypot(dx, dy) > 1e-3:
                self.yaw = math.atan2(dy, dx)
        return tuple(a[k] + t * (b[k] - a[k]) for k in range(3))

    def step(self, pose, dt: float):
        """The command for the drone at `pose`: (carrot, yaw, arrived)."""
        self._project(pose)
        self.speed = min(self.cruise, self.speed + self.accel * max(0.0, dt))
        # The carrot stops at the end: so does the speed it stands for.
        self.speed = min(self.speed, (self.arcs[-1] - self.progress) / self.lead)
        s_target = self._safe_lookahead(self.progress + self.speed * self.lead)
        carrot = self.point_at(s_target)
        end = self.points[-1]
        arrived = (
            self.arcs[-1] - self.progress <= self.arrive
            and math.dist(pose, end) <= self.arrive
        )
        return carrot, self.yaw, arrived

    def stop(self, pose):
        """Where to hold when the path is withdrawn: where the drone is.

        A withdrawn path is no longer certified ahead of the drone (a map
        change, Stop, the end of a session), so the drone stops within what
        it has already flown, braking as hard as its controller does, as a
        ground robot's fence zeroes its command. The stop point ahead on the
        withdrawn line (progress + v^2 / 2a) took db-b1r 0.4 m on toward the
        wall that withdrew it, to 0.35 m of it (lane dronebox).
        """
        self.speed = 0.0
        return tuple(map(float, pose))


class MPCPathFollower:
    """Receding-horizon linear-quadratic MPC path follower for speed and
    smoothness. No ROS here.

    Tracks MGG's certified 3D polyline using:
    1. A curvature-aware forward/backward kinematic speed envelope that
       bounds corner deviation to `max_corner_dev_m` and brakes smoothly into
       the end of the certified commitment.
    2. A 15-step (1.5 s) 3D double-integrator QP minimizing position error,
       velocity error, acceleration effort, and jerk (with continuity across
       ticks and path splices), solved via exact inverse + warm-started FISTA
       projected onto cylindrical XY/Z acceleration limits (< 0.2 ms/tick).
    3. Exact inverse-dynamics setpoint mapping for ARGoS CJoltDroneModel
       (XY_POS_KP=1.0, XY_VEL_KP=3.0, ALTITUDE_KP=5.0, ALTITUDE_KD=6.0,
       MASS=0.812) plus rate-limited yaw, while exposing smooth velocity,
       acceleration, and yaw_dot for PositionCommand / PX4 offboard.
    """

    def __init__(
        self,
        cruise_mps: float,
        accel_mps2: float,
        lead_s: float = 1.0,
        arrive_m: float = 0.2,
        max_yaw_rate_rps: float = 1.5,
        horizon: int = 15,
        dt_mpc: float = 0.10,
        max_corner_dev_m: float = 0.09,
        xy_pos_kp: float = 1.0,
        xy_vel_kp: float = 3.0,
        z_kp: float = 5.0,
        z_kd: float = 6.0,
        mass_kg: float = 0.812,
        cbf_filter: AerialCbfFilter | None = None,
        robot_id: str = "",
    ) -> None:
        self.cruise = float(cruise_mps)
        self.accel = float(accel_mps2)
        self.lead = float(lead_s)
        self.arrive = float(arrive_m)
        self.max_yaw_rate = float(max_yaw_rate_rps)
        self.horizon = int(horizon)
        self.dt_mpc = float(dt_mpc)
        self.max_corner_dev = float(max_corner_dev_m)
        self.xy_pos_kp = float(xy_pos_kp)
        self.xy_vel_kp = float(xy_vel_kp)
        self.z_kp = float(z_kp)
        self.z_kd = float(z_kd)
        self.mass_kg = float(mass_kg)

        self.a_max_xy = min(self.accel, 3.2)
        self.a_max_z = min(self.accel, 2.0)
        self.a_lat = 0.85 * self.a_max_xy
        self.a_brake = 0.80 * self.a_max_xy

        # Precompute 1D ZOH double-integrator prediction & Hessian matrices.
        n = self.horizon
        dt = self.dt_mpc
        phi_p = np.zeros((n, 2), dtype=float)
        phi_v = np.zeros((n, 2), dtype=float)
        gamma_p = np.zeros((n, n), dtype=float)
        gamma_v = np.zeros((n, n), dtype=float)
        for k in range(n):
            phi_p[k, 0] = 1.0
            phi_p[k, 1] = (k + 1) * dt
            phi_v[k, 1] = 1.0
            for j in range(k + 1):
                gamma_p[k, j] = ((k - j) + 0.5) * dt * dt
                gamma_v[k, j] = dt
        diff = np.eye(n, dtype=float)
        for k in range(1, n):
            diff[k, k - 1] = -1.0

        w_p = np.full(n, 28.0, dtype=float)
        w_p[-1] = 56.0
        w_v = np.full(n, 4.0, dtype=float)
        w_v[-1] = 8.0
        w_a = 0.25
        w_j = 3.0

        qp_mat = np.diag(w_p)
        qv_mat = np.diag(w_v)
        hess = (
            gamma_p.T @ qp_mat @ gamma_p
            + gamma_v.T @ qv_mat @ gamma_v
            + w_a * np.eye(n, dtype=float)
            + w_j * (diff.T @ diff)
        )
        self._phi_p = phi_p
        self._phi_v = phi_v
        self._gamma_p_qp = gamma_p.T @ qp_mat
        self._gamma_v_qv = gamma_v.T @ qv_mat
        self._wj_dt = w_j * diff.T
        self._H = hess
        self._H_inv = np.linalg.inv(hess)
        self._step_alpha = 1.0 / float(np.linalg.eigvalsh(hess)[-1])

        self.points: list[tuple[float, float, float]] = []
        self.arcs: list[float] = []
        self.v_env: list[float] = []
        self.index = 0
        self.progress = 0.0
        self.speed = 0.0
        self.yaw = 0.0
        self.last_velocity = (0.0, 0.0, 0.0)
        self.last_acceleration = (0.0, 0.0, 0.0)
        self.last_yaw_dot = 0.0
        self.cbf: AerialCbfFilter | None = cbf_filter
        self.robot_id = str(robot_id or "")
        self.last_cbf_active: bool = False

        self._prev_pose: np.ndarray | None = None
        self._v_est = np.zeros(3, dtype=float)
        self._a_prev = np.zeros(3, dtype=float)
        self._A_warm = np.zeros((n, 3), dtype=float)
        self._stall_s = 0.0

    def start(self, points, pose) -> None:
        self.points = [tuple(map(float, p)) for p in points]
        self.arcs = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.arcs.append(self.arcs[-1] + math.dist(a, b))
        self.index, self.progress = 0, 0.0
        self._stall_s = 0.0
        self._project(pose, everywhere=True)
        self._build_speed_envelope()

    def _point_at_arc(self, s: float) -> tuple[float, float, float]:
        if len(self.points) == 1:
            return self.points[0]
        s = min(max(s, 0.0), self.arcs[-1])
        lo, hi = 0, len(self.arcs) - 2
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.arcs[mid] <= s:
                lo = mid
            else:
                hi = mid - 1
        a, b = self.points[lo], self.points[lo + 1]
        ds = self.arcs[lo + 1] - self.arcs[lo]
        t = (s - self.arcs[lo]) / ds if ds > 1e-9 else 1.0
        return (
            a[0] + t * (b[0] - a[0]),
            a[1] + t * (b[1] - a[1]),
            a[2] + t * (b[2] - a[2]),
        )

    def _build_speed_envelope(self) -> None:
        m = len(self.points)
        if m == 0:
            self.v_env = []
            return
        if m == 1:
            self.v_env = [0.0]
            return
        v_env = [self.cruise] * m
        v_env[-1] = 0.0
        for k in range(1, m - 1):
            a, b, c = self.points[k - 1], self.points[k], self.points[k + 1]
            d1 = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
            d2 = (c[0] - b[0], c[1] - b[1], c[2] - b[2])
            l1 = math.sqrt(d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2])
            l2 = math.sqrt(d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2])
            if l1 < 1e-6 or l2 < 1e-6:
                continue
            cos_th = max(
                -1.0,
                min(
                    1.0,
                    (d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2]) / (l1 * l2),
                ),
            )
            theta = math.acos(cos_th)
            if theta < 1e-3:
                v_corner = self.cruise
            elif theta > math.pi - 0.15:
                v_corner = 0.0
            else:
                sec_m1 = (1.0 / math.cos(0.5 * theta)) - 1.0
                r_max = self.max_corner_dev / max(sec_m1, 1e-6)
                # Also bound speed by the actual osculating radius of smooth
                # dense curves so curved 3D splines stay within a_lat.
                r_curve = 0.5 * (l1 + l2) / max(theta, 1e-6)
                v_corner = min(self.cruise, math.sqrt(self.a_lat * min(r_max, r_curve)))
            v_env[k] = min(v_env[k], v_corner)
        for k in range(m - 2, -1, -1):
            ds = max(0.0, self.arcs[k + 1] - self.arcs[k])
            v_env[k] = min(
                v_env[k], math.sqrt(v_env[k + 1] ** 2 + 2.0 * self.a_brake * ds)
            )
        for k in range(1, m):
            ds = max(0.0, self.arcs[k] - self.arcs[k - 1])
            v_env[k] = min(
                v_env[k], math.sqrt(v_env[k - 1] ** 2 + 2.0 * self.a_max_xy * ds)
            )
        self.v_env = v_env

    def _project(self, pose, everywhere: bool = False) -> None:
        if len(self.points) < 2:
            return
        last = len(self.points) - 2
        low, high = (0, last) if everywhere else (self.index, min(last, self.index + 3))
        best = None
        for i in range(low, high + 1):
            a, b = self.points[i], self.points[i + 1]
            ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
            length2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]
            t = 0.0
            if length2 > 0:
                t = (
                    (pose[0] - a[0]) * ab[0]
                    + (pose[1] - a[1]) * ab[1]
                    + (pose[2] - a[2]) * ab[2]
                ) / length2
                t = min(1.0, max(0.0, t))
            near = (a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2])
            distance = math.dist(near, pose)
            if best is None or distance < best[0] - 1e-9:
                best = (distance, i, self.arcs[i] + t * math.sqrt(length2))
        if best is not None and (everywhere or best[2] >= self.progress):
            _, self.index, self.progress = best

    def _sample(self, s: float) -> tuple[np.ndarray, np.ndarray, float]:
        """Return (position, unit_tangent, envelope_speed) at arc length s."""
        if len(self.points) < 2:
            p = np.array(self.points[0], dtype=float)
            return p, np.zeros(3, dtype=float), 0.0
        s = min(max(s, 0.0), self.arcs[-1])
        i = max(0, min(len(self.points) - 2, self.index))
        while i + 1 < len(self.arcs) - 1 and self.arcs[i + 1] < s:
            i += 1
        while i > 0 and self.arcs[i] > s:
            i -= 1
        a, b = self.points[i], self.points[i + 1]
        ds = self.arcs[i + 1] - self.arcs[i]
        if ds <= 1e-9:
            return np.array(b, dtype=float), np.zeros(3, dtype=float), self.v_env[i + 1]
        t = (s - self.arcs[i]) / ds
        pos = np.array(
            (
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                a[2] + t * (b[2] - a[2]),
            ),
            dtype=float,
        )
        tan = np.array(
            ((b[0] - a[0]) / ds, (b[1] - a[1]) / ds, (b[2] - a[2]) / ds), dtype=float
        )
        # Exact kinematic envelope inside segment [i, i+1].
        v_fwd = math.sqrt(
            self.v_env[i] ** 2 + 2.0 * self.a_max_xy * max(0.0, s - self.arcs[i])
        )
        v_bwd = math.sqrt(
            self.v_env[i + 1] ** 2 + 2.0 * self.a_brake * max(0.0, self.arcs[i + 1] - s)
        )
        v_cap = min(self.cruise, v_fwd, v_bwd)
        return pos, tan, v_cap

    def _project_accel(self, acc: np.ndarray) -> np.ndarray:
        out = acc.copy()
        xy_norm = np.hypot(out[:, 0], out[:, 1])
        scale = np.where(
            xy_norm > self.a_max_xy, self.a_max_xy / np.maximum(xy_norm, 1e-12), 1.0
        )
        out[:, 0] *= scale
        out[:, 1] *= scale
        out[:, 2] = np.clip(out[:, 2], -self.a_max_z, self.a_max_z)
        return out

    def _solve_qp(
        self, x0: np.ndarray, p_ref: np.ndarray, v_ref: np.ndarray
    ) -> np.ndarray:
        d_prev = np.zeros((self.horizon, 3), dtype=float)
        d_prev[0] = self._a_prev
        grad_c = (
            self._gamma_p_qp @ (self._phi_p @ x0 - p_ref)
            + self._gamma_v_qv @ (self._phi_v @ x0 - v_ref)
            - self._wj_dt @ d_prev
        )
        acc = -(self._H_inv @ grad_c)
        xy_max = float(np.max(np.hypot(acc[:, 0], acc[:, 1])))
        z_max = float(np.max(np.abs(acc[:, 2])))
        if xy_max <= self.a_max_xy + 1e-9 and z_max <= self.a_max_z + 1e-9:
            return acc
        # Warm-started Nesterov projected gradient (FISTA).
        acc = self._project_accel(self._A_warm)
        y = acc.copy()
        t_k = 1.0
        for _ in range(15):
            grad = self._H @ y + grad_c
            acc_next = self._project_accel(y - self._step_alpha * grad)
            t_next = 0.5 * (1.0 + math.sqrt(1.0 + 4.0 * t_k * t_k))
            y = acc_next + ((t_k - 1.0) / t_next) * (acc_next - acc)
            acc = acc_next
            t_k = t_next
        return acc

    def step(
        self,
        pose,
        dt: float,
        velocity=None,
        *,
        peers=(),
        static_obstacles=(),
    ):
        """Solve one receding-horizon MPC tick: returns (setpoint, yaw, arrived)."""
        p0 = np.array(pose, dtype=float)
        if velocity is not None:
            v0 = np.array(velocity, dtype=float)
            self._v_est = v0.copy()
        else:
            if self._prev_pose is not None and 1e-4 < dt < 0.5:
                v_raw = (p0 - self._prev_pose) / dt
                raw_norm = float(np.linalg.norm(v_raw))
                if raw_norm > 2.0 * self.cruise:
                    v_raw *= (2.0 * self.cruise) / raw_norm
                self._v_est = 0.45 * v_raw + 0.55 * self._v_est
            v0 = self._v_est.copy()
        self._prev_pose = p0.copy()

        self._project(pose)
        total_len = self.arcs[-1] if self.arcs else 0.0
        end = self.points[-1]
        arrived = (
            total_len - self.progress <= self.arrive
            and math.dist(pose, end) <= self.arrive
        )

        # Detect wall-lip snag: if stalled far from path end, pull directly back
        # onto the certified path centerline instead of cutting across corners.
        rem = total_len - self.progress
        speed_now = float(np.linalg.norm(v0))
        if rem > 0.5 and speed_now < 0.20 and 0.0 < dt < 0.5:
            self._stall_s += dt
        elif speed_now >= 0.25 or rem <= 0.5:
            self._stall_s = 0.0
        snag_recovery = self._stall_s >= 1.5

        # Roll out N-step curvature-aware reference along the certified path.
        n = self.horizon
        dt_m = self.dt_mpc
        p_ref = np.zeros((n, 3), dtype=float)
        v_ref = np.zeros((n, 3), dtype=float)
        p_proj_tuple = self._point_at_arc(self.progress)
        pull_centerline = snag_recovery and math.dist(pose, p_proj_tuple) >= 0.08
        if pull_centerline:
            p_ref[:] = np.array(p_proj_tuple, dtype=float)
            v_ref[:] = 0.0
        else:
            s = self.progress
            _, tan0, cap0 = self._sample(s)
            if snag_recovery:
                cap0 = min(cap0, 0.6)
            v_s = max(0.0, min(cap0, float(np.dot(v0, tan0))))
            for k in range(n):
                _, _, cap = self._sample(s)
                if snag_recovery:
                    cap = min(cap, 0.6)
                if v_s < cap:
                    v_s = min(cap, v_s + self.a_max_xy * dt_m)
                else:
                    v_s = max(cap, v_s - self.a_brake * dt_m)
                s = min(total_len, s + v_s * dt_m)
                pk, tank, cap_k = self._sample(s)
                if snag_recovery:
                    cap_k = min(cap_k, 0.6)
                v_k = 0.0 if s >= total_len - 1e-6 else min(v_s, cap_k)
                p_ref[k] = pk
                v_ref[k] = v_k * tank

        x0 = np.vstack((p0, v0))
        acc_seq = self._solve_qp(x0, p_ref, v_ref)
        a0 = acc_seq[0]
        self._a_prev = a0.copy()
        self._A_warm[:-1] = acc_seq[1:]
        self._A_warm[-1] = 0.0

        dt_step = min(self.dt_mpc, max(0.01, dt if dt > 0.0 else 0.02))
        p_next = p0 + dt_step * v0 + 0.5 * dt_step * dt_step * a0
        v_next = v0 + dt_step * a0
        v_xy = math.hypot(v_next[0], v_next[1])
        if v_xy > self.cruise:
            scale = self.cruise / v_xy
            v_next[0] *= scale
            v_next[1] *= scale

        # Phase 3: Full 3D reciprocal CBF-QP multi-robot collision avoidance.
        self.last_cbf_active = False
        if self.cbf is not None and peers:
            cbf_res = self.cbf.filter(
                p0,
                v0,
                v_next,
                peers,
                static_obstacles,
                dt_s=dt_step,
                max_speed_xy_mps=self.cruise,
                max_speed_z_mps=min(1.5, self.cruise),
            )
            if cbf_res.active:
                self.last_cbf_active = True
                self._stall_s = 0.0
                v_next = np.array(cbf_res.velocity, dtype=float)
                a_raw = (v_next - v0) / dt_step
                a_xy_norm = math.hypot(a_raw[0], a_raw[1])
                if a_xy_norm > self.a_max_xy:
                    s_a = self.a_max_xy / a_xy_norm
                    a_raw[0] *= s_a
                    a_raw[1] *= s_a
                a_raw[2] = float(np.clip(a_raw[2], -self.a_max_z, self.a_max_z))
                a0 = a_raw
                self._a_prev = a0.copy()
                p_next = p0 + dt_step * v0 + 0.5 * dt_step * dt_step * a0

        self.speed = float(np.linalg.norm(v_next))

        # Exact inverse-dynamics setpoint for ARGoS CJoltDroneModel.
        u_x = (
            p_next[0]
            + v_next[0] / self.xy_pos_kp
            + a0[0] / (self.xy_pos_kp * self.xy_vel_kp)
        )
        u_y = (
            p_next[1]
            + v_next[1] / self.xy_pos_kp
            + a0[1] / (self.xy_pos_kp * self.xy_vel_kp)
        )
        u_z = (
            p_next[2]
            + (self.z_kd / self.z_kp) * v_next[2]
            + (self.mass_kg / self.z_kp) * a0[2]
        )

        max_lead_xy = self.cruise / self.xy_pos_kp + self.a_max_xy / (
            self.xy_pos_kp * self.xy_vel_kp
        )
        dx, dy = u_x - p0[0], u_y - p0[1]
        d_xy = math.hypot(dx, dy)
        if d_xy > max_lead_xy:
            s_xy = max_lead_xy / d_xy
            u_x = p0[0] + dx * s_xy
            u_y = p0[1] + dy * s_xy

        # Smooth terminal hover blend right at the end of the commitment.
        rem = total_len - self.progress
        if rem < 0.35 and float(np.linalg.norm(v0)) < 0.35:
            blend = max(0.0, min(1.0, (0.35 - rem) / 0.35))
            u_x = (1.0 - blend) * u_x + blend * end[0]
            u_y = (1.0 - blend) * u_y + blend * end[1]
            u_z = (1.0 - blend) * u_z + blend * end[2]

        # Rate-limited yaw toward predicted horizontal velocity or path tangent.
        desired_yaw = self.yaw
        if math.hypot(v_next[0], v_next[1]) > 0.35:
            desired_yaw = math.atan2(v_next[1], v_next[0])
        else:
            _, tan_ahead, _ = self._sample(min(total_len, self.progress + 0.5))
            if math.hypot(tan_ahead[0], tan_ahead[1]) > 1e-3:
                desired_yaw = math.atan2(tan_ahead[1], tan_ahead[0])
        dt_yaw = min(0.05, max(0.005, dt if dt > 0.0 else 0.02))
        yaw_err = math.atan2(
            math.sin(desired_yaw - self.yaw), math.cos(desired_yaw - self.yaw)
        )
        max_dyaw = self.max_yaw_rate * dt_yaw
        dyaw = max(-max_dyaw, min(max_dyaw, yaw_err))
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.last_yaw_dot = dyaw / dt_yaw
        self.last_velocity = (float(v_next[0]), float(v_next[1]), float(v_next[2]))
        self.last_acceleration = (float(a0[0]), float(a0[1]), float(a0[2]))
        return (float(u_x), float(u_y), float(u_z)), self.yaw, arrived

    def stop(self, pose):
        """Withdrawn path: hold current pose immediately and reset MPC state."""
        self.speed = 0.0
        self._stall_s = 0.0
        self._a_prev.fill(0.0)
        self._A_warm.fill(0.0)
        self._v_est.fill(0.0)
        self._prev_pose = np.array(pose, dtype=float)
        self.last_velocity = (0.0, 0.0, 0.0)
        self.last_acceleration = (0.0, 0.0, 0.0)
        self.last_yaw_dot = 0.0
        self.last_cbf_active = False
        return tuple(map(float, pose))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", required=True)
    ap.add_argument("--cruise-mps", type=float, default=1.5)
    ap.add_argument("--accel-mps2", type=float, default=1.5)
    ap.add_argument(
        "--lead-s",
        type=float,
        default=float(os.environ.get("SWARMDECK_DRONE_LEAD_S") or 1.0),
    )
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument(
        "--controller",
        choices=["mpc", "carrot"],
        default=os.environ.get("SWARMDECK_DRONE_CONTROLLER") or "mpc",
    )
    ap.add_argument("--max-yaw-rate", type=float, default=1.5)
    ap.add_argument("--no-cbf", action="store_true", default=False)
    args = ap.parse_args(argv)

    import rclpy
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Odometry
    from quadrotor_msgs.msg import PositionCommand
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node(f"{args.robot}_path_follower")
    group = ReentrantCallbackGroup()
    use_mpc = args.controller == "mpc"
    cbf_filter = (
        None
        if args.no_cbf
        else AerialCbfFilter(
            AerialCbfConfig(
                max_speed_xy_mps=float(args.cruise_mps),
                max_accel_mps2=max(2.0, float(args.accel_mps2)),
            ),
            ego_id=args.robot,
        )
    )
    static_cloud = StaticPointCloudBarrier3D()
    follower = (
        MPCPathFollower(
            args.cruise_mps,
            args.accel_mps2,
            args.lead_s,
            max_yaw_rate_rps=args.max_yaw_rate,
            cbf_filter=cbf_filter,
            robot_id=args.robot,
        )
        if use_mpc
        else PathFollower(args.cruise_mps, args.accel_mps2, args.lead_s)
    )
    lock = threading.Lock()
    state = {
        "goal": None,
        "pose": None,
        "vel": (0.0, 0.0, 0.0),
        "odom_stamp": None,
        "frame": None,
        "hold": None,
        "arrived": False,
        "tick": None,
        "peers": [],
        "peers_at": 0.0,
    }
    # Above any id an earlier process used: the relay flies only goals newer
    # than those it saw before switching to the follower.
    ids = iter(range(int(time.time() * 100) % 2**32, 2**32))
    trajectory = [0]
    pub = node.create_publisher(
        PositionCommand, f"/{args.robot}/flight/follower_cmd", 10
    )

    def publish(
        point, yaw, vel=(0.0, 0.0, 0.0), acc=(0.0, 0.0, 0.0), yaw_dot=0.0
    ) -> None:
        msg = PositionCommand()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = state["frame"] or f"{args.robot}/odom"
        msg.position.x, msg.position.y, msg.position.z = point
        msg.velocity.x, msg.velocity.y, msg.velocity.z = vel
        msg.acceleration.x, msg.acceleration.y, msg.acceleration.z = acc
        msg.yaw = yaw
        msg.yaw_dot = yaw_dot
        msg.trajectory_id = trajectory[0]
        msg.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        pub.publish(msg)

    def on_odom(msg) -> None:
        p = msg.pose.pose.position
        pos = (float(p.x), float(p.y), float(p.z))
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with lock:
            prev_pos = state["pose"]
            prev_stamp = state["odom_stamp"]
            if prev_pos is not None and prev_stamp is not None:
                dt_sim = stamp_s - prev_stamp
                if 1e-4 < dt_sim < 0.5:
                    vx = (pos[0] - prev_pos[0]) / dt_sim
                    vy = (pos[1] - prev_pos[1]) / dt_sim
                    vz = (pos[2] - prev_pos[2]) / dt_sim
                    v_norm = math.sqrt(vx * vx + vy * vy + vz * vz)
                    cap = 2.0 * args.cruise_mps
                    if v_norm > cap:
                        s = cap / v_norm
                        vx, vy, vz = vx * s, vy * s, vz * s
                    ovx, ovy, ovz = state["vel"]
                    state["vel"] = (
                        0.45 * vx + 0.55 * ovx,
                        0.45 * vy + 0.55 * ovy,
                        0.45 * vz + 0.55 * ovz,
                    )
            state["pose"] = pos
            state["odom_stamp"] = stamp_s
            state["frame"] = msg.header.frame_id

    def on_peer_kinematics(msg) -> None:
        try:
            payload = json.loads(msg.data)
            raw_peers = payload.get("peers") or []
            now_m = time.monotonic()
            parsed: list[PeerKinematics] = []
            for p in raw_peers:
                rid = str(p.get("robot_id") or "")
                if not rid or rid == args.robot:
                    continue
                x = float(p["x"])
                y = float(p["y"])
                z = float(p.get("z", 0.0))
                if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                    continue
                parsed.append(
                    PeerKinematics(
                        robot_id=rid,
                        x=x,
                        y=y,
                        z=z,
                        vx=float(p.get("vx", 0.0)),
                        vy=float(p.get("vy", 0.0)),
                        vz=float(p.get("vz", 0.0)),
                        yaw=float(p.get("yaw", 0.0)),
                        radius_m=float(p.get("radius", 0.48)),
                        is_aerial=bool(p.get("is_aerial", False)),
                        cooperative=bool(p.get("cooperative", False)),
                        stamp_s=now_m,
                    )
                )
            with lock:
                state["peers"] = parsed
                state["peers_at"] = now_m
        except Exception:
            return

    def on_scan_odom(msg) -> None:
        if cbf_filter is None:
            return
        now_m = time.monotonic()
        with lock:
            has_peers = bool(state["peers"]) and (now_m - state["peers_at"] <= 2.0)
        if not has_peers:
            return
        try:
            n_pts = int(msg.width) * int(msg.height)
            step = int(msg.point_step)
            if n_pts <= 0 or step < 12:
                return
            offsets = {f.name: int(f.offset) for f in msg.fields}
            if not {"x", "y", "z"}.issubset(offsets):
                return
            ox, oy, oz = offsets["x"], offsets["y"], offsets["z"]
            endian = ">" if msg.is_bigendian else "<"
            raw = memoryview(msg.data)
            n_avail = min(n_pts, len(raw) // step)
            if n_avail <= 0:
                return
            dtype = np.dtype(
                {
                    "names": ["x", "y", "z"],
                    "formats": [f"{endian}f4", f"{endian}f4", f"{endian}f4"],
                    "offsets": [ox, oy, oz],
                    "itemsize": step,
                }
            )
            arr = np.frombuffer(raw, dtype=dtype, count=n_avail)[::4]
            xyz = np.column_stack((arr["x"], arr["y"], arr["z"])).astype(
                np.float64, copy=False
            )
            finite = np.all(np.isfinite(xyz), axis=1)
            if np.any(finite):
                static_cloud.update(xyz[finite], stamp_s=now_m)
        except Exception:
            return

    def tick() -> None:
        now = time.monotonic()
        with lock:
            dt = 0.0 if state["tick"] is None else now - state["tick"]
            state["tick"] = now
            if state["goal"] is not None and state["pose"] is not None:
                if use_mpc:
                    active_peers: list[PeerKinematics] = []
                    if state["peers"] and (now - state["peers_at"] <= 2.0):
                        lead = max(0.0, min(0.5, now - state["peers_at"]))
                        for p in state["peers"]:
                            px, py, pz = p.predicted_position(lead)
                            active_peers.append(
                                PeerKinematics(
                                    robot_id=p.robot_id,
                                    x=px,
                                    y=py,
                                    z=pz,
                                    vx=p.vx,
                                    vy=p.vy,
                                    vz=p.vz,
                                    yaw=p.yaw,
                                    radius_m=p.radius_m,
                                    is_aerial=p.is_aerial,
                                    cooperative=p.cooperative,
                                    stamp_s=p.stamp_s,
                                )
                            )
                    static_obs = (
                        static_cloud.nearest_obstacles(
                            state["pose"], peers=active_peers, now_s=now
                        )
                        if active_peers
                        else ()
                    )
                    carrot, yaw, arrived = follower.step(
                        state["pose"],
                        dt,
                        velocity=state["vel"],
                        peers=active_peers,
                        static_obstacles=static_obs,
                    )
                    state["hold"] = (
                        carrot,
                        yaw,
                        follower.last_velocity,
                        follower.last_acceleration,
                        follower.last_yaw_dot,
                    )
                else:
                    carrot, yaw, arrived = follower.step(state["pose"], dt)
                    state["hold"] = (carrot, yaw, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
                state["arrived"] = arrived
            if state["hold"] is not None:
                # Held after a path ends too, as traj_server holds its end.
                publish(*state["hold"])

    def on_goal(request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def on_cancel(handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute(handle):
        poses = handle.request.path.poses
        frame = handle.request.path.header.frame_id
        with lock:
            refusal = None
            if not poses:
                refusal = "empty path"
            elif state["pose"] is None:
                refusal = "no odometry"
            elif frame and frame != state["frame"]:
                refusal = f"path in {frame}, odometry in {state['frame']}"
            if refusal is None:
                # The newest goal preempts: the older one's loop ends below.
                state["goal"] = handle
                state["arrived"] = False
                trajectory[0] = next(ids)
                points = [
                    (p.pose.position.x, p.pose.position.y, p.pose.position.z)
                    for p in poses
                ]
                follower.start(points, state["pose"])
        if refusal is not None:
            node.get_logger().warn(f"[{args.robot}] path refused: {refusal}")
            handle.abort()
            return FollowPath.Result()
        while rclpy.ok():
            with lock:
                if state["goal"] is not handle:
                    handle.abort()
                    break
                if handle.is_cancel_requested:
                    state["goal"] = None
                    state["hold"] = (
                        follower.stop(state["pose"]),
                        follower.yaw,
                        (0.0, 0.0, 0.0),
                        (0.0, 0.0, 0.0),
                        0.0,
                    )
                    handle.canceled()
                    break
                if state["arrived"] and handle.request.goal_checker_id != "commitment":
                    state["goal"] = None
                    handle.succeed()
                    break
            time.sleep(1.0 / args.rate)
        return FollowPath.Result()

    node.create_subscription(
        Odometry, f"/{args.robot}/odom", on_odom, 10, callback_group=group
    )
    node.create_subscription(
        String,
        f"/{args.robot}/mgg/peer_kinematics",
        on_peer_kinematics,
        10,
        callback_group=group,
    )
    node.create_subscription(
        PointCloud2,
        f"/{args.robot}/scan/points_odom",
        on_scan_odom,
        qos_profile_sensor_data,
        callback_group=group,
    )
    ActionServer(
        node,
        FollowPath,
        f"/{args.robot}/follow_path",
        execute_callback=execute,
        goal_callback=on_goal,
        cancel_callback=on_cancel,
        callback_group=group,
    )
    node.create_timer(1.0 / args.rate, tick, callback_group=group)
    node.get_logger().info(
        f"[{args.robot}] path follower ({args.controller}), cruise {args.cruise_mps} m/s, "
        f"accel {args.accel_mps2} m/s^2, lead {args.lead_s} s"
    )
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
