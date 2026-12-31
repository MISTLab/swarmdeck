"""Which setpoint the simulated drone flies to, and what happens when it stops.

The drone has three sources. The adapter flies it directly while it takes
off, lands or hovers; EGO-Planner flies it along a trajectory, through
traj_server's PositionCommand at about 100 Hz; drone_path_follower.py flies
MGG's local paths (fleet.drone.planner: mgg) through its own PositionCommand.
The relay forwards one of them:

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
- follower: its latest PositionCommand, as sent (it leads along the path
  itself), from a goal newer than any seen before the switch, and held as
  ego's when it stops.

Non-finite values are never forwarded. No ROS in this module.
"""

from __future__ import annotations

from dataclasses import astuple, dataclass
from bisect import bisect_right
import math

SOURCE_ADAPTER = "adapter"
SOURCE_EGO = "ego"
SOURCE_FOLLOWER = "follower"
STATUS_ADAPTER = "adapter"
STATUS_EGO = "ego"
STATUS_FOLLOWER = "follower"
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
    stamp: float | None = None  # EGO's wall-clock command time, not receipt time

    def finite(self) -> bool:
        return all(math.isfinite(value) for value in astuple(self)[:7])


@dataclass(frozen=True)
class EgoTrajectory:
    """The actual EGO B-spline, sampled rather than tangent-extrapolated."""

    trajectory_id: int
    start: float
    degree: int
    knots: tuple[float, ...]
    points: tuple[tuple[float, float, float], ...]

    def __post_init__(self):
        if (
            self.degree != 3
            or len(self.points) < 4
            or len(self.knots) != len(self.points) + self.degree + 1
            or not math.isfinite(self.start)
            or not all(math.isfinite(k) for k in self.knots)
            or any(
                len(p) != 3 or not all(math.isfinite(v) for v in p) for p in self.points
            )
            or any(b < a for a, b in zip(self.knots, self.knots[1:]))
            or self.knots[self.degree] >= self.knots[-self.degree - 1]
        ):
            raise ValueError("invalid EGO cubic B-spline")

    def sample(self, stamp: float) -> tuple[float, float, float]:
        lo, hi = self.knots[self.degree], self.knots[-self.degree - 1]
        t = min(hi, max(lo, stamp - self.start + lo))
        k = min(len(self.points) - 1, bisect_right(self.knots, t) - 1)
        d = [list(self.points[j + k - self.degree]) for j in range(self.degree + 1)]
        for r in range(1, self.degree + 1):
            for j in range(self.degree, r - 1, -1):
                left = self.knots[j + k - self.degree]
                width = self.knots[j + 1 + k - r] - left
                a = (t - left) / width if width > 0.0 else 0.0
                d[j] = [(1 - a) * x + a * y for x, y in zip(d[j - 1], d[j])]
        return tuple(d[self.degree])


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
        self._trajectory: EgoTrajectory | None = None
        self._band: tuple[float, float, float] | None = None
        self._follower: tuple[EgoCommand, float] | None = None
        self._newest_follower = -1
        self._follower_gate = -1

    def trajectory(self, trajectory: EgoTrajectory) -> None:
        self._trajectory = trajectory

    def flight_band(self, low: float, high: float, now: float) -> None:
        if math.isfinite(low) and math.isfinite(high) and low < high:
            self._band = (low, high, now)

    @property
    def source(self) -> str:
        return self._source

    def set_source(self, source: str, now: float) -> None:
        if source not in (SOURCE_ADAPTER, SOURCE_EGO, SOURCE_FOLLOWER):
            raise ValueError(f"unknown setpoint source {source!r}")
        if source == SOURCE_FOLLOWER and self._source != SOURCE_FOLLOWER:
            self._held = self._adapter
            self._follower_gate = self._newest_follower
            self._follower = None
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

    def follower_command(self, command: EgoCommand, now: float) -> None:
        if not command.finite():
            return
        self._newest_follower = max(self._newest_follower, command.trajectory_id)
        if (
            self._source == SOURCE_FOLLOWER
            and command.trajectory_id > self._follower_gate
        ):
            self._follower = (command, now)

    def output(self, now: float) -> tuple[Setpoint | None, str]:
        if self._source == SOURCE_ADAPTER:
            return self._adapter, STATUS_ADAPTER
        if self._source == SOURCE_FOLLOWER:
            if self._follower is None:
                return self._held, STATUS_WAITING
            command, received = self._follower
            self._held = Setpoint(command.x, command.y, command.z, command.yaw)
            stale = now - received > self._timeout_s
            return self._held, STATUS_LOST if stale else STATUS_FOLLOWER
        if self._ego is None:
            return self._held, STATUS_WAITING
        command, received = self._ego
        position = Setpoint(command.x, command.y, command.z, command.yaw)
        self._held = position
        if now - received > self._timeout_s:
            return position, STATUS_LOST
        lead = self._lead_s
        trajectory = self._trajectory
        if (
            trajectory is not None
            and trajectory.trajectory_id == command.trajectory_id
            and command.stamp is not None
            and math.isfinite(command.stamp)
            and trajectory.start
            <= command.stamp
            <= trajectory.start
            + trajectory.knots[-4]
            - trajectory.knots[3]
            + self._timeout_s
        ):
            x, y, z = trajectory.sample(command.stamp + lead)
            return Setpoint(x, y, z, command.yaw), STATUS_EGO
        # Missing spline (including DDS arrival order): never launch vertically
        # along an unchecked 1 s tangent. Fresh EGO map bounds follow levels.
        z = command.z + min(0.3, max(-0.3, command.vz * lead))
        if self._band is not None and now - self._band[2] <= 1.0:
            low = min(command.z, self._band[0])
            high = max(command.z, self._band[1])
            z = min(high, max(low, z))
        return (
            Setpoint(
                command.x + command.vx * lead,
                command.y + command.vy * lead,
                z,
                command.yaw,
            ),
            STATUS_EGO,
        )
