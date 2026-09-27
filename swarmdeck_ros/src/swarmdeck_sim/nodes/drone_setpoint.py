"""Which setpoint the simulated drone flies to, and what happens when it stops.

The drone has two sources. The adapter flies it directly while it takes off,
lands or hovers; EGO-Planner flies it along a trajectory, through traj_server's
PositionCommand at about 100 Hz. The relay forwards one of them:

- adapter: its latest setpoint, as sent;
- ego: the latest PositionCommand, led along its velocity by `lead_s` so the
  simulated position controller (proportional on position) does not trail at
  speed. Switching to ego waits for a trajectory newer than any seen before
  the switch, because traj_server keeps repeating its last trajectory's end,
  which can be anywhere the drone flew before. A restarted EGO numbers its
  trajectories from the start again: an id below the newest seen marks the
  restart, and the gate follows the new numbering, so the restarted EGO's
  trajectories are flown while a repeated end from before the switch still
  is not. If commands stop for `timeout_s`, the drone holds the last
  commanded position (hover) and the status says `lost`.

Non-finite values are never forwarded. No ROS in this module.
"""

from __future__ import annotations

from dataclasses import astuple, dataclass
import math

SOURCE_ADAPTER = "adapter"
SOURCE_EGO = "ego"
STATUS_ADAPTER = "adapter"
STATUS_EGO = "ego"
STATUS_WAITING = "waiting"
STATUS_LOST = "lost"


@dataclass(frozen=True)
class Setpoint:
    x: float
    y: float
    z: float
    yaw: float

    def finite(self) -> bool:
        return all(math.isfinite(value) for value in astuple(self))


@dataclass(frozen=True)
class EgoCommand:
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    yaw: float
    trajectory_id: int

    def finite(self) -> bool:
        return all(math.isfinite(value) for value in astuple(self)[:7])


class SetpointRelay:
    def __init__(self, lead_s: float = 0.0, timeout_s: float = 0.5) -> None:
        self._lead_s = max(0.0, float(lead_s))
        self._timeout_s = max(0.05, float(timeout_s))
        self._source = SOURCE_ADAPTER
        self._adapter: Setpoint | None = None
        self._held: Setpoint | None = None
        self._ego: tuple[EgoCommand, float] | None = None
        self._newest_trajectory = -1
        self._gate = -1

    @property
    def source(self) -> str:
        return self._source

    def set_source(self, source: str, now: float) -> None:
        if source not in (SOURCE_ADAPTER, SOURCE_EGO):
            raise ValueError(f"unknown setpoint source {source!r}")
        if source == SOURCE_EGO and self._source != SOURCE_EGO:
            # Until a new trajectory arrives, hold where the adapter left it.
            self._held = self._adapter
            self._gate = self._newest_trajectory
            self._ego = None
        self._source = source

    def adapter_setpoint(self, setpoint: Setpoint, now: float) -> None:
        if setpoint.finite():
            self._adapter = setpoint

    def ego_command(self, command: EgoCommand, now: float) -> None:
        if not command.finite():
            return
        if command.trajectory_id < self._newest_trajectory:
            # EGO restarted (its ids only grow within one process): this
            # trajectory was planned after the restart, so it is new.
            self._newest_trajectory = command.trajectory_id
            self._gate = min(self._gate, command.trajectory_id - 1)
        self._newest_trajectory = max(self._newest_trajectory, command.trajectory_id)
        if self._source != SOURCE_EGO or command.trajectory_id <= self._gate:
            return
        self._ego = (command, now)

    def output(self, now: float) -> tuple[Setpoint | None, str]:
        if self._source == SOURCE_ADAPTER:
            return self._adapter, STATUS_ADAPTER
        if self._ego is None:
            return self._held, STATUS_WAITING
        command, received = self._ego
        position = Setpoint(command.x, command.y, command.z, command.yaw)
        self._held = position
        if now - received > self._timeout_s:
            return position, STATUS_LOST
        lead = self._lead_s
        return (
            Setpoint(
                command.x + command.vx * lead,
                command.y + command.vy * lead,
                command.z + command.vz * lead,
                command.yaw,
            ),
            STATUS_EGO,
        )
