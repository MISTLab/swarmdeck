"""Drone teleoperation (drone scout design §5): velocity commands become a
moving position setpoint.

The flight system takes positions (the PX4 offboard shape), so a held drive
key moves the adapter setpoint at the commanded velocity: forward along the
heading, a yaw rate, and a climb or descent (Move up / Move down). The
setpoint is kept on a leash to the drone, so a drone held back by a wall or
its controller's lag never has a setpoint running away from it, and above
observed ground by a clearance, so Move down stops short of the floor; over
unobserved ground (a shaft) it keeps descending. Landing is the Land
button's job. Releasing the keys, the drive deadman and the link watchdog
all end in a hover where the drone is (the bridge's `drive(0, 0)`);
releasing one key while holding another brings that axis back to the drone
(`reanchor`).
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


class TeleopSetpoint:
    def __init__(self, leash_m: float = 1.0, clearance_m: float = 0.5) -> None:
        self.leash_m = leash_m
        self.clearance_m = clearance_m
        self._target: tuple[float, float, float, float] | None = None
        self._last: float = 0.0

    @property
    def active(self) -> bool:
        return self._target is not None

    def start(self, pose, now: float) -> None:
        x, y, z, yaw = (float(v) for v in pose)
        self._target = (x, y, z, yaw)
        self._last = now

    def stop(self) -> None:
        self._target = None

    def reanchor(self, pose, *, horizontal: bool = False, vertical: bool = False):
        """Bring the setpoint back to the drone's `pose` horizontally and/or
        vertically: the axes whose key the operator released."""
        if self._target is None:
            return
        x, y, z, yaw = self._target
        px, py, pz, _yaw = (float(v) for v in pose)
        if horizontal:
            x, y = px, py
        if vertical:
            z = pz
        self._target = (x, y, z, yaw)

    def step(self, now: float, pose, command: TeleopCommand, ground_z) -> Hold:
        """Advance the setpoint by `command` since the last step."""
        if self._target is None:
            self.start(pose, now)
        dt = min(MAX_STEP_S, max(0.0, now - self._last))
        self._last = now
        x, y, z, yaw = self._target
        yaw = math.remainder(yaw + command.yaw_rate_rps * dt, math.tau)
        x += command.forward_mps * math.cos(yaw) * dt
        y += command.forward_mps * math.sin(yaw) * dt
        z += command.climb_mps * dt
        px, py, pz, _yaw = pose
        dx, dy = x - px, y - py
        reach = math.hypot(dx, dy)
        if reach > self.leash_m:
            x, y = px + dx * self.leash_m / reach, py + dy * self.leash_m / reach
        if ground_z is not None and ground_z < pz:
            z = max(z, ground_z + self.clearance_m)
        z = min(pz + self.leash_m, max(pz - self.leash_m, z))
        self._target = (x, y, z, yaw)
        return Hold(x, y, z, yaw)
