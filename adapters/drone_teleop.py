"""Drone teleoperation (drone scout design §5): velocity commands become a
moving position setpoint.

The flight system takes positions (the PX4 offboard shape), so a held drive
key moves the adapter setpoint at the commanded velocity: forward along the
heading, a yaw rate, and a climb or descent (Move up / Move down). Landing is
the Land button's job.

Smooth teleop (lane drone-smooth; the operator: "even teleoperating the drone
oscillates a lot"). The simulated drone's position controller (ARGoS's Jolt
drone, argos3 90a4c804) commands a velocity of XY_POS_KP (1/s) times its
position error and reaches it through a velocity loop (XY_VEL_KP 3/s) under
a tilt limit. The old setpoint stepped to full speed at once, ran a fixed
1 m leash ahead and, on release, snapped back to the drone: a drone at
1 m/s then overshot the release point by 0.28 m and flew 0.29 m back (a
-0.29 m/s reversal). Now:

- a reference point moves at a velocity ramped towards the command at
  TELEOP_ACCEL_MPS2 (the yaw rate at TELEOP_YAW_ACCEL_RPS2), starting from
  the drone's own velocity, and the setpoint leads it by that velocity times
  TELEOP_LEAD_S (1/XY_POS_KP): the drone flies on the reference, the lead
  consistent with its speed rather than a fixed leash;
- a release holds a stop point ahead of the drone by its velocity times a
  stop lead (`release`): TELEOP_RELEASE_S for the operator's release, which
  it decelerates to at about 1.1 m/s^2 with no reversal, TELEOP_STOP_S for
  the deadman and a lost link (about 1.4 m/s^2). A drone that does not move
  (held back by a wall) holds where it is, as before; a released axis does
  the same per axis (`reanchor`);
- the reference stays within TELEOP_TRACKING_M of the drone, the setpoint
  and any stop point within `leash_m` (the old bound), and above observed
  ground by a clearance, so Move down stops short of the floor; over
  unobserved ground (a shaft) it keeps descending.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from adapters.drone_config import DroneConfig
from adapters.flight_supervisor import Hold

# A late timer tick never moves the setpoint more than this much time's worth.
MAX_STEP_S = 0.2


@dataclass(frozen=True)
class TeleopCommand:
    forward_mps: float
    yaw_rate_rps: float
    climb_mps: float

    @property
    def moving(self) -> bool:
        return any(
            abs(v) > 1e-3 for v in (self.forward_mps, self.yaw_rate_rps, self.climb_mps)
        )


def _bounded(value, low: float, high: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(number):
        return 0.0
    return min(high, max(low, number))


def teleop_command(linear, angular, vertical, config: DroneConfig) -> TeleopCommand:
    """The operator's drive command within the drone's teleop limits:
    teleop_mps along the heading, teleop_yaw_rate_rps, a climb of at most
    climb_mps and a descent of at most descent_mps. Non-numbers are zero."""
    return TeleopCommand(
        _bounded(linear, -config.teleop_mps, config.teleop_mps),
        _bounded(angular, -config.teleop_yaw_rate_rps, config.teleop_yaw_rate_rps),
        _bounded(vertical, -config.descent_mps, config.climb_mps),
    )


# The setpoint's lead per m/s of reference velocity: the inverse of the
# position gain (ARGoS XY_POS_KP = 1/s), so the drone flies on the reference.
TELEOP_LEAD_S = 1.0
# The reference velocity's ramp, up and down (a released axis while another
# is held, a turn), and the yaw rate's.
TELEOP_ACCEL_MPS2 = 1.5
TELEOP_YAW_ACCEL_RPS2 = 3.0
# Stop points: the drone's velocity times these ahead of it. Placed closer
# than about 0.5 s the controller reverses (0.4 s: -0.05 m/s); 0.7 s stops a
# drone at 1 m/s 0.7 m on, at a peak 1.1 m/s^2, in about 1.6 s.
TELEOP_RELEASE_S = 0.7
TELEOP_STOP_S = 0.5
# The reference is kept this close to the drone (a drone held back).
TELEOP_TRACKING_M = 0.5


def _limited(vector, limit: float):
    norm = math.sqrt(sum(v * v for v in vector))
    if norm <= limit or norm <= 0.0:
        return tuple(vector)
    return tuple(v * limit / norm for v in vector)


def _velocity(velocity):
    """A finite (vx, vy, vz), or at rest."""
    if velocity is None:
        return (0.0, 0.0, 0.0)
    try:
        values = tuple(float(v) for v in velocity)
    except (TypeError, ValueError):
        return (0.0, 0.0, 0.0)
    if len(values) != 3 or not all(map(math.isfinite, values)):
        return (0.0, 0.0, 0.0)
    return values


class TeleopSetpoint:
    def __init__(self, leash_m: float = 1.0, clearance_m: float = 0.5) -> None:
        # The setpoint, and a stop point, never more than this from the
        # drone, horizontally and vertically.
        self.leash_m = leash_m
        self.clearance_m = clearance_m
        self._ref: tuple[float, float, float] | None = None
        self._vel = (0.0, 0.0, 0.0)
        self._yaw = 0.0
        self._yaw_rate = 0.0
        self._last: float = 0.0

    @property
    def active(self) -> bool:
        return self._ref is not None

    def start(self, pose, now: float, velocity=None) -> None:
        """From the drone's `pose`, at its `velocity` (world frame; None:
        at rest): a drive resumed while the drone still moves goes on from
        its speed, not from a standstill."""
        x, y, z, yaw = (float(v) for v in pose)
        self._ref = (x, y, z)
        # At most the speed whose lead fits the leash.
        self._vel = _limited(_velocity(velocity), self.leash_m / TELEOP_LEAD_S)
        self._yaw = yaw
        self._yaw_rate = 0.0
        self._last = now

    def stop(self) -> None:
        self._ref = None

    def _stop_point(self, pose, velocity, lead_s: float, ground_z):
        px, py, pz, _yaw = (float(v) for v in pose)
        vx, vy, vz = _velocity(velocity)
        dx, dy = _limited((vx * lead_s, vy * lead_s), self.leash_m)
        dz = min(self.leash_m, max(-self.leash_m, vz * lead_s))
        z = pz + dz
        if ground_z is not None and ground_z < pz:
            z = max(z, min(pz, ground_z + self.clearance_m))
        return px + dx, py + dy, z

    def release(self, pose, velocity, lead_s: float, ground_z=None) -> Hold:
        """End teleop: the hover a drone at `pose`, moving at `velocity`,
        decelerates to without reversing, `lead_s` of its velocity ahead
        (at most `leash_m`); facing where the setpoint faced."""
        yaw = self._yaw if self._ref is not None else float(pose[3])
        x, y, z = self._stop_point(pose, velocity, lead_s, ground_z)
        self.stop()
        return Hold(x, y, z, yaw)

    def reanchor(
        self,
        pose,
        *,
        horizontal: bool = False,
        vertical: bool = False,
        velocity=None,
        lead_s: float = TELEOP_RELEASE_S,
    ):
        """Stop the axes whose key the operator released, horizontally
        and/or vertically, at the drone's stop point on them (its `pose`
        when it does not move)."""
        if self._ref is None:
            return
        x, y, z = self._ref
        vx, vy, vz = self._vel
        sx, sy, sz = self._stop_point(pose, velocity, lead_s, None)
        if horizontal:
            x, y, vx, vy = sx, sy, 0.0, 0.0
        if vertical:
            z, vz = sz, 0.0
        self._ref = (x, y, z)
        self._vel = (vx, vy, vz)

    def step(self, now: float, pose, command: TeleopCommand, ground_z) -> Hold:
        """Advance the reference by `command` since the last step; the
        setpoint leads it by its velocity's worth."""
        if self._ref is None:
            self.start(pose, now)
        dt = min(MAX_STEP_S, max(0.0, now - self._last))
        self._last = now
        turn = command.yaw_rate_rps - self._yaw_rate
        step = TELEOP_YAW_ACCEL_RPS2 * dt
        self._yaw_rate += min(step, max(-step, turn))
        yaw = math.remainder(self._yaw + self._yaw_rate * dt, math.tau)
        wanted = (
            command.forward_mps * math.cos(yaw),
            command.forward_mps * math.sin(yaw),
            command.climb_mps,
        )
        change = _limited(
            [w - v for w, v in zip(wanted, self._vel)], TELEOP_ACCEL_MPS2 * dt
        )
        vx, vy, vz = (v + c for v, c in zip(self._vel, change))
        x, y, z = self._ref
        x, y, z = x + vx * dt, y + vy * dt, z + vz * dt
        px, py, pz, _yaw = (float(v) for v in pose)
        # A drone held back: the reference waits for it.
        dx, dy = x - px, y - py
        reach = math.hypot(dx, dy)
        if reach > TELEOP_TRACKING_M:
            x = px + dx * TELEOP_TRACKING_M / reach
            y = py + dy * TELEOP_TRACKING_M / reach
        z = min(pz + TELEOP_TRACKING_M, max(pz - TELEOP_TRACKING_M, z))
        floor = None
        if ground_z is not None and ground_z < pz:
            floor = ground_z + self.clearance_m
            if z < floor:
                z, vz = floor, max(vz, 0.0)
        self._ref, self._vel, self._yaw = (x, y, z), (vx, vy, vz), yaw
        sx, sy, sz = (r + v * TELEOP_LEAD_S for r, v in zip(self._ref, self._vel))
        dx, dy = sx - px, sy - py
        reach = math.hypot(dx, dy)
        if reach > self.leash_m:
            sx, sy = px + dx * self.leash_m / reach, py + dy * self.leash_m / reach
        if floor is not None:
            sz = max(sz, floor)
        sz = min(pz + self.leash_m, max(pz - self.leash_m, sz))
        return Hold(sx, sy, sz, yaw)
