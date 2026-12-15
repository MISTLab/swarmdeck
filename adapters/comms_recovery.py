"""Robot-side disconnect/reconnect exploration recovery state machine.

When a robot exploring under realistic multi-hop mesh communications loses its
route to the ground station (``base_station``):

1. It records the last connected pose (continuously updated while connected)
   and keeps exploring for ``disconnect_explore_s``.
2. If still disconnected after ``disconnect_explore_s``, it pauses exploration
   and navigates back to ``last_connected_pose``.
3. Upon arriving at ``last_connected_pose``, it waits up to ``reconnect_wait_s``
   for a direct or multi-hop connection to the ground station.
4. If still disconnected after ``reconnect_wait_s``, it starts returning home
   until it regains a connection.
5. Whenever a connection is re-established during recovery (or with buffered
   data pending), it holds position until buffered telemetry, detections, and
   C-SLAM map updates have transferred, then resumes exploring.

Pure Python with injected timestamps (no ROS imports) for deterministic testing.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

STATE_IDLE = "idle"
STATE_DISCONNECTED_EXPLORING = "disconnected_exploring"
STATE_IDLE_WAITING_FOR_LINK = "idle_waiting_for_link"
STATE_RETURNING_TO_LAST_LINK = "returning_to_last_link"
STATE_WAITING_FOR_LINK = "waiting_for_link"
STATE_RETURNING_HOME = "returning_home"
STATE_TRANSFERRING_DATA = "transferring_data"

_PAUSED_EXPLORATION_STATES = frozenset(
    {
        STATE_RETURNING_TO_LAST_LINK,
        STATE_WAITING_FOR_LINK,
        STATE_RETURNING_HOME,
        STATE_TRANSFERRING_DATA,
    }
)


@dataclass(frozen=True)
class NavigateToPose:
    pose: dict[str, Any]


@dataclass(frozen=True)
class HoldForLink:
    pass


@dataclass(frozen=True)
class ReturnHome:
    pass


@dataclass(frozen=True)
class HoldForTransfer:
    pass


@dataclass(frozen=True)
class ResumeExplore:
    pass


CommsRecoveryAction = (
    NavigateToPose | HoldForLink | ReturnHome | HoldForTransfer | ResumeExplore
)


def _valid_pose(pose: Any) -> dict[str, Any] | None:
    if not isinstance(pose, dict):
        return None
    try:
        x = float(pose["x"])
        y = float(pose["y"])
        z = float(pose.get("z", 0.0))
        yaw = float(pose.get("yaw", 0.0))
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (x, y, z, yaw)):
        return None
    result: dict[str, Any] = {"x": x, "y": y, "z": z, "yaw": yaw}
    frame_id = pose.get("frame_id")
    if isinstance(frame_id, str) and frame_id.strip():
        result["frame_id"] = frame_id.strip().lstrip("/")
    return result


def _pose_distance_m(a: dict[str, Any] | None, b: dict[str, Any] | None) -> float:
    if a is None or b is None:
        return math.inf
    return math.hypot(
        float(a["x"]) - float(b["x"]),
        float(a["y"]) - float(b["y"]),
        float(a.get("z", 0.0)) - float(b.get("z", 0.0)),
    )


class CommsRecoveryMachine:
    """Deterministic disconnect/reconnect exploration recovery controller."""

    def __init__(
        self,
        *,
        disconnect_explore_s: float = 30.0,
        reconnect_wait_s: float = 20.0,
        arrival_tolerance_m: float = 1.5,
        close_enough_on_fail_m: float = 3.0,
        last_link_retry_backoff_s: float = 2.0,
        nav_retry_backoff_s: float = 5.0,
        min_transfer_s: float = 1.0,
        max_transfer_s: float = 15.0,
    ) -> None:
        self.disconnect_explore_s = max(0.0, float(disconnect_explore_s))
        self.reconnect_wait_s = max(0.0, float(reconnect_wait_s))
        self.arrival_tolerance_m = max(0.1, float(arrival_tolerance_m))
        self.close_enough_on_fail_m = max(
            self.arrival_tolerance_m, float(close_enough_on_fail_m)
        )
        self.last_link_retry_backoff_s = max(0.0, float(last_link_retry_backoff_s))
        self.nav_retry_backoff_s = max(0.5, float(nav_retry_backoff_s))
        self.min_transfer_s = max(0.0, float(min_transfer_s))
        self.max_transfer_s = max(self.min_transfer_s, float(max_transfer_s))

        self.perfect_comms: bool = False
        self.state: str = STATE_IDLE
        self.last_connected_pose: dict[str, Any] | None = None

        self._phase_started_at: float | None = None
        self._deadline: float | None = None
        self._transfer_started_at: float | None = None
        self._nav_retry_at: float | None = None
        self._last_link_retries: int = 0
        self._resume_explore_after_transfer: bool = False

    def configure(
        self,
        *,
        disconnect_explore_s: float | None = None,
        reconnect_wait_s: float | None = None,
        perfect_comms: bool | None = None,
    ) -> list[CommsRecoveryAction]:
        """Update timers and debug override live; returns any immediate actions."""
        if disconnect_explore_s is not None:
            self.disconnect_explore_s = max(0.0, float(disconnect_explore_s))
            if (
                self.state == STATE_DISCONNECTED_EXPLORING
                and self._phase_started_at is not None
            ):
                self._deadline = self._phase_started_at + self.disconnect_explore_s
        if reconnect_wait_s is not None:
            self.reconnect_wait_s = max(0.0, float(reconnect_wait_s))
            if (
                self.state in (STATE_WAITING_FOR_LINK, STATE_IDLE_WAITING_FOR_LINK)
                and self._phase_started_at is not None
            ):
                self._deadline = self._phase_started_at + self.reconnect_wait_s
        if perfect_comms is not None:
            perfect = bool(perfect_comms)
            if perfect and not self.perfect_comms:
                self.perfect_comms = True
                prev_state = self.state
                resume = self._resume_explore_after_transfer
                self._reset_to_idle()
                if prev_state in _PAUSED_EXPLORATION_STATES and resume:
                    return [ResumeExplore()]
                if prev_state == STATE_RETURNING_HOME and not resume:
                    return [HoldForLink()]
                return []
            self.perfect_comms = perfect
        return []

    def cancel_for_operator(self) -> None:
        """Yield immediately to an explicit operator command while keeping last pose."""
        self._reset_to_idle()

    def _reset_to_idle(self) -> None:
        self.state = STATE_IDLE
        self._phase_started_at = None
        self._deadline = None
        self._transfer_started_at = None
        self._nav_retry_at = None
        self._last_link_retries = 0
        self._resume_explore_after_transfer = False

    def _enter_idle_waiting_for_link(self, now: float) -> list[CommsRecoveryAction]:
        self._resume_explore_after_transfer = False
        if self.reconnect_wait_s <= 0.0:
            return self._enter_returning_home(now)
        self.state = STATE_IDLE_WAITING_FOR_LINK
        self._phase_started_at = now
        self._deadline = now + self.reconnect_wait_s
        self._nav_retry_at = None
        return []

    def _enter_waiting_for_link(self, now: float) -> list[CommsRecoveryAction]:
        if self.reconnect_wait_s <= 0.0:
            return self._enter_returning_home(now)
        self.state = STATE_WAITING_FOR_LINK
        self._phase_started_at = now
        self._deadline = now + self.reconnect_wait_s
        self._nav_retry_at = None
        return [HoldForLink()]

    def _enter_returning_to_last_link(self, now: float) -> list[CommsRecoveryAction]:
        if self.last_connected_pose is None:
            return self._enter_returning_home(now)
        self.state = STATE_RETURNING_TO_LAST_LINK
        self._phase_started_at = now
        self._deadline = None
        self._nav_retry_at = None
        self._last_link_retries = 0
        return [NavigateToPose(dict(self.last_connected_pose))]

    def _enter_returning_home(self, now: float) -> list[CommsRecoveryAction]:
        self.state = STATE_RETURNING_HOME
        self._phase_started_at = now
        self._deadline = None
        self._nav_retry_at = None
        return [ReturnHome()]

    def _enter_transferring_data(self, now: float) -> list[CommsRecoveryAction]:
        self.state = STATE_TRANSFERRING_DATA
        self._phase_started_at = now
        self._transfer_started_at = now
        self._deadline = now + self.max_transfer_s
        self._nav_retry_at = None
        return [HoldForTransfer()]

    def tick(
        self,
        now: float,
        *,
        connected: bool,
        exploring: bool,
        pose: dict[str, Any] | None,
        nav_status: str,
        data_synced: bool,
        can_record_pose: bool = True,
        can_act: bool = True,
        is_idle: bool = False,
    ) -> list[CommsRecoveryAction]:
        """Advance the recovery machine by one tick and return actions to execute."""
        clean_pose = _valid_pose(pose)
        if connected and can_record_pose and clean_pose is not None:
            self.last_connected_pose = clean_pose

        if self.perfect_comms or not can_act:
            if not can_act and self.state != STATE_IDLE:
                self._reset_to_idle()
            return []

        if self.state == STATE_IDLE:
            if not connected and exploring:
                self._resume_explore_after_transfer = True
                if self.disconnect_explore_s <= 0.0:
                    return self._enter_returning_to_last_link(now)
                self.state = STATE_DISCONNECTED_EXPLORING
                self._phase_started_at = now
                self._deadline = now + self.disconnect_explore_s
            elif not connected and is_idle:
                return self._enter_idle_waiting_for_link(now)
            return []

        if self.state == STATE_DISCONNECTED_EXPLORING:
            if connected:
                if data_synced:
                    self._reset_to_idle()
                    return []
                return self._enter_transferring_data(now)
            if not exploring:
                if is_idle:
                    return self._enter_idle_waiting_for_link(now)
                self._reset_to_idle()
                return []
            if self._deadline is not None and now >= self._deadline:
                return self._enter_returning_to_last_link(now)
            return []

        if self.state == STATE_IDLE_WAITING_FOR_LINK:
            if connected:
                if data_synced:
                    self._reset_to_idle()
                    return []
                self.state = STATE_TRANSFERRING_DATA
                self._phase_started_at = now
                self._transfer_started_at = now
                self._deadline = now + self.max_transfer_s
                self._nav_retry_at = None
                return []
            if exploring:
                self._resume_explore_after_transfer = True
                if self.disconnect_explore_s <= 0.0:
                    return self._enter_returning_to_last_link(now)
                self.state = STATE_DISCONNECTED_EXPLORING
                self._phase_started_at = now
                self._deadline = now + self.disconnect_explore_s
                return []
            if not is_idle:
                self._reset_to_idle()
                return []
            if self._deadline is not None and now >= self._deadline:
                return self._enter_returning_home(now)
            return []

        if self.state == STATE_RETURNING_TO_LAST_LINK:
            if connected:
                return self._enter_transferring_data(now)
            dist = _pose_distance_m(clean_pose, self.last_connected_pose)
            if nav_status == "succeeded" or dist <= self.arrival_tolerance_m:
                return self._enter_waiting_for_link(now)
            if self._nav_retry_at is not None:
                if now >= self._nav_retry_at and self.last_connected_pose is not None:
                    self._nav_retry_at = None
                    return [NavigateToPose(dict(self.last_connected_pose))]
                return []
            if nav_status in ("failed", "cancelled"):
                if dist <= self.close_enough_on_fail_m:
                    return self._enter_waiting_for_link(now)
                if self._last_link_retries < 1 and self.last_connected_pose is not None:
                    self._last_link_retries += 1
                    self._nav_retry_at = now + self.last_link_retry_backoff_s
                    return []
                return self._enter_waiting_for_link(now)
            return []

        if self.state == STATE_WAITING_FOR_LINK:
            if connected:
                return self._enter_transferring_data(now)
            if self._deadline is not None and now >= self._deadline:
                return self._enter_returning_home(now)
            return []

        if self.state == STATE_RETURNING_HOME:
            if connected:
                return self._enter_transferring_data(now)
            if nav_status == "succeeded":
                self._nav_retry_at = None
                return []
            if self._nav_retry_at is not None:
                if now >= self._nav_retry_at:
                    self._nav_retry_at = None
                    return [ReturnHome()]
                return []
            if nav_status in ("failed", "cancelled"):
                self._nav_retry_at = now + self.nav_retry_backoff_s
            return []

        if self.state == STATE_TRANSFERRING_DATA:
            if not connected:
                if self._resume_explore_after_transfer:
                    return self._enter_waiting_for_link(now)
                return self._enter_idle_waiting_for_link(now)
            elapsed = (
                now - self._transfer_started_at
                if self._transfer_started_at is not None
                else self.max_transfer_s
            )
            if (elapsed >= self.min_transfer_s and data_synced) or (
                elapsed >= self.max_transfer_s
            ):
                should_resume = self._resume_explore_after_transfer
                self._reset_to_idle()
                return [ResumeExplore()] if should_resume else []
            return []

        return []

    def status(self, now: float) -> dict[str, Any]:
        remaining: float | None = None
        if self._deadline is not None:
            remaining = round(max(0.0, self._deadline - now), 1)
        return {
            "state": self.state,
            "remaining_s": remaining,
        }
