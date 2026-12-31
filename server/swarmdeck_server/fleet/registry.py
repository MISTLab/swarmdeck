"""Adapter registry: identity, capabilities, liveness, command routing.

The backend never knows what a robot runs underneath — only what its adapter
declared at `hello`.
"""

from __future__ import annotations

import asyncio
import math
import os
import time
from dataclasses import dataclass, field
from typing import Any

from autonomy.live_mapping import display_path, validate_live_mapping
from autonomy.slam_status import peer_status

from ..bus import stamps

OFFLINE_AFTER_S = 4.0
# Explorer states in which a robot is still exploring, so not yet stopped.
EXPLORING_STATUSES = frozenset({"starting", "exploring", "waiting", "paused_teleop"})
MAX_NAV_FAILURE_REASON_LENGTH = 512


def parse_footprint(value: Any) -> list[list[float]] | None:
    """Accept a finite 2D base-frame polygon from an adapter hello."""
    if not isinstance(value, list) or len(value) < 3:
        return None
    points: list[list[float]] = []
    for point in value:
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            return None
        try:
            x, y = float(point[0]), float(point[1])
        except (TypeError, ValueError):
            return None
        if not math.isfinite(x) or not math.isfinite(y):
            return None
        points.append([x, y])
    return points


@dataclass
class Robot:
    robot_id: str
    robot_type: str = "unknown"
    adapter: str = ""
    ros: str = ""
    # Where the adapter dialled in from. Observed, never configured: the
    # backend is always the listener, so the only truthful source for this is
    # the socket itself.
    peer: str = ""
    coordinate_frame: str = "local"
    capabilities: list[str] = field(default_factory=list)
    footprint_radius: float = 0.3
    # Optional polygon in the robot's reported base_frame, x forward / y left.
    footprint: list[list[float]] | None = None

    pose: dict[str, float] = field(
        default_factory=lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
    )
    exploration_status: str = "idle"
    exploration_reason: str | None = None
    # The waypoint the robot is exploring toward, while it cannot be routed to.
    exploration_goal: dict | None = None
    fleet_exploration_status: str = "unknown"
    exploration_coordination: dict | None = None
    home_pose: dict[str, float] | None = None
    pad_exclusions: list[dict] = field(default_factory=list)
    pad_command: dict | None = None
    # A reconnecting adapter may retain pads unknown to this server process.
    pad_hello_pending: bool = False
    # Pad placement outlives telemetry freshness, but never an explicit reset.
    pad_mapping: dict | None = None
    pad_suspended_marks: list[dict] = field(default_factory=list)
    pad_sync_warned: bool = False
    pad_retrying: bool = False
    battery: float | None = None
    flight: dict[str, Any] | None = None
    home_connectivity: dict[str, Any] | None = None
    coverage_attempts: dict[str, Any] | None = None
    mode: str = "idle"
    nav_status: str = "idle"
    nav_failure_reason: str | None = None
    navigation_ready: bool | None = None
    goal: dict[str, float] | None = None
    planned_path: list[dict[str, float]] = field(default_factory=list)
    global_planned_path: list[dict[str, float]] = field(default_factory=list)
    local_planned_path: list[dict[str, float]] = field(default_factory=list)
    network: dict[str, Any] | None = None
    comms_recovery: dict[str, Any] | None = None
    live_mapping: dict[str, Any] | None = None
    peer_slam: dict[str, Any] | None = None
    live_mapping_received_at: float = 0.0
    # The adapter's ROS node clock (simulation time under use_sim_time) and
    # when it was received (monotonic): the clock keyframe observed_at_ns is
    # in, for the fleet raster's observation-lag log.
    clock_ns: int | None = None
    clock_received_at: float = 0.0
    command_generation: int = 0
    # When a stop was last sent that the robot has not yet confirmed by
    # reporting itself stopped; None once confirmed or superseded by a motion
    # command. A robot out of contact keeps its autonomous work going, so an
    # unconfirmed stop may not have reached it.
    stop_sent_at: float | None = None

    last_seen: float = field(default_factory=time.monotonic)
    last_attended: float = field(default_factory=time.monotonic)

    @property
    def online(self) -> bool:
        return (time.monotonic() - self.last_seen) < OFFLINE_AFTER_S

    @property
    def clock_s(self) -> float | None:
        """The robot's own clock in seconds (simulated time in simulation),
        or None when it has not reported one within the offline limit."""
        if (
            self.clock_ns is None
            or time.monotonic() - self.clock_received_at >= OFFLINE_AFTER_S
        ):
            return None
        return self.clock_ns * 1e-9

    @property
    def reports_stopped(self) -> bool:
        """Whether the last reported state is what a robot reports after a stop."""
        return (
            self.mode in ("estop", "idle")
            and self.nav_status not in ("active", "nav")
            and self.exploration_status not in EXPLORING_STATUSES
        )

    @property
    def unattended_s(self) -> float:
        return time.monotonic() - self.last_attended

    def to_state(self) -> dict[str, Any]:
        live_mapping = self.live_mapping if self.online else None
        if live_mapping is not None:
            live_mapping = {
                key: value
                for key, value in live_mapping.items()
                if key
                not in {"planned_path", "global_planned_path", "local_planned_path"}
            }
        return {
            "type": "robot_state",
            "robot_id": self.robot_id,
            "robot_type": self.robot_type,
            # What this robot says it is, and where it said it from. The
            # settings dialog used to ask an operator to type these in, which
            # created a second source of truth that could disagree with the
            # robot. Bringing up a new platform needs to SHOW what it reported,
            # not require it to be declared in advance.
            "adapter": self.adapter,
            "ros": self.ros,
            "peer": self.peer,
            "pose": self.pose,
            "home_pose": self.home_pose,
            "pad_exclusions": self.pad_exclusions,
            "exploration_status": self.exploration_status,
            "exploration_reason": self.exploration_reason,
            "exploration_goal": self.exploration_goal,
            "peer_slam": self.peer_slam if self.online else None,
            "live_mapping": live_mapping,
            "fleet_exploration_status": (
                self.fleet_exploration_status if self.online else "unknown"
            ),
            "exploration_coordination": (
                self.exploration_coordination if self.online else None
            ),
            "battery": self.battery,
            "flight": self.flight if self.online else None,
            "home_connectivity": self.home_connectivity if self.online else None,
            "coverage_attempts": self.coverage_attempts if self.online else None,
            "mode": self.mode,
            "nav_status": self.nav_status,
            "nav_failure_reason": self.nav_failure_reason,
            "navigation_ready": self.navigation_ready,
            "goal": self.goal,
            "planned_path": self.planned_path,
            "global_planned_path": self.global_planned_path,
            "local_planned_path": self.local_planned_path,
            "network": self.network,
            "comms_recovery": self.comms_recovery if self.online else None,
            "capabilities": self.capabilities,
            # Forwarded to the GUI because the fleet is mixed: an AgileX Bunker
            # is 0.64 m circumscribed and a Scout Mini 0.42 m, and an operator
            # judging whether a robot fits through a gap needs it drawn at the
            # size it actually is. The adapter declares this at `hello`.
            "footprint_radius": self.footprint_radius,
            "footprint": self.footprint,
            "unattended_s": round(self.unattended_s, 2),
            "online": self.online,
            **stamps(),
        }


def supersedes_stop(msg: dict[str, Any]) -> bool:
    """Whether a command sets the robot moving again, retiring a pending stop.

    Body commands (sit, damping, claim, release...) do not: a robot that
    accepted one may still be out of contact and moving.
    """
    kind = msg.get("type")
    return (
        kind == "plan_objective"
        or (
            kind == "drive"
            and bool(msg.get("linear") or msg.get("angular") or msg.get("vertical"))
        )
        or (kind == "explore" and msg.get("enabled") is True)
    )


class Registry:
    def __init__(self, *, epoch_store=None, command_guard=None) -> None:
        self.robots: dict[str, Robot] = {}
        self._sinks: dict[str, Any] = {}  # robot_id -> adapter websocket
        self.epoch_store = epoch_store
        self.command_guard = command_guard
        self._command_acks = {}
        self._drive_active = set()

    def hello(self, msg: dict[str, Any], sink: Any, peer: str = "") -> Robot:
        rid = msg["robot_id"]
        self._drive_active.discard(rid)
        r = self.robots.get(rid) or Robot(robot_id=rid)
        r.robot_type = msg.get("robot_type", "unknown")
        r.adapter = msg.get("adapter", "")
        r.ros = msg.get("ros", "")
        # Only overwrite on a socket that knows its peer, so a reconnect
        # through a proxy cannot blank a previously good address.
        if peer:
            r.peer = peer
        r.coordinate_frame = (
            "merged" if msg.get("coordinate_frame") == "merged" else "local"
        )
        r.capabilities = list(msg.get("capabilities", []))
        r.footprint_radius = float(msg.get("footprint_radius", 0.3))
        if "footprint" in msg:
            r.footprint = parse_footprint(msg.get("footprint"))
        r.last_seen = time.monotonic()
        r.live_mapping = None
        r.pad_command = None
        r.pad_hello_pending = "pad_exclusions" in r.capabilities
        r.pad_exclusions = []
        r.pad_retrying = False
        r.peer_slam = None
        r.nav_failure_reason = None
        r.navigation_ready = None
        self.robots[rid] = r
        self._sinks[rid] = sink
        return r

    def update_state(self, msg: dict[str, Any]) -> Robot | None:
        r = self.robots.get(msg.get("robot_id", ""))
        if not r:
            return None
        mission = os.environ.get("SWARMDECK_MISSION_ID")
        floor = (
            self.epoch_store().map_epoch(r.robot_id, mission)
            if self.epoch_store and mission
            else None
        )
        if floor is not None:
            from autonomy.map_epochs import robot_run_id

            live = msg.get("live_mapping")
            peer = msg.get("peer_slam")
            authority = live if isinstance(live, dict) else peer
            if (
                not isinstance(authority, dict)
                or authority.get("mission_id") != mission
                or authority.get("robot_map_epoch") != floor
                or authority.get("run_id") != robot_run_id(mission, r.robot_id, floor)
            ):
                # An old socket can remain alive throughout the restart. Do
                # not let any of its goals, paths, home or authority reappear.
                return None
        r.last_seen = time.monotonic()
        try:
            r.peer_slam = (
                peer_status(msg.get("peer_slam"), r.robot_id, mission)
                if mission
                else None
            )
        except (KeyError, TypeError, ValueError, OverflowError):
            r.peer_slam = None
        try:
            r.live_mapping = (
                validate_live_mapping(msg.get("live_mapping"), r.robot_id)
                if mission
                else None
            )
            r.live_mapping_received_at = r.last_seen
            if r.live_mapping is not None:
                from .drone_pads import retain_pad_mapping

                retain_pad_mapping(r)
        except (KeyError, TypeError, ValueError, OverflowError):
            r.live_mapping = None
        if "pose" in msg:
            r.pose = msg["pose"]
        clock = msg.get("clock_ns")
        if type(clock) is int and 0 <= clock < 2**63:
            r.clock_ns, r.clock_received_at = clock, r.last_seen
        if r.home_pose is None and floor is not None and r.live_mapping:
            home = r.live_mapping.get("home")
            if home:
                pose = home["T_navigation_home"]
                r.home_pose = {
                    "x": pose[0][3],
                    "y": pose[1][3],
                    "yaw": math.atan2(pose[1][0], pose[0][0]),
                }
        if "battery" in msg:
            r.battery = msg["battery"]
        if "home_connectivity" in msg:
            r.home_connectivity = (
                msg["home_connectivity"]
                if isinstance(msg["home_connectivity"], dict)
                else None
            )
        if "coverage_attempts" in msg:
            r.coverage_attempts = (
                msg["coverage_attempts"]
                if isinstance(msg["coverage_attempts"], dict)
                else None
            )
        if "flight" in msg:
            r.flight = msg["flight"] if isinstance(msg["flight"], dict) else None
        if "mode" in msg:
            r.mode = msg["mode"]
        if msg.get("exploration_status") in {
            "idle",
            "starting",
            "exploring",
            "waiting",
            "locally_exhausted",
            "complete",
            "blocked",
            "stopped",
        }:
            r.exploration_status = msg["exploration_status"]
            reason = msg.get("exploration_reason")
            r.exploration_reason = (
                reason.strip()[:512] or None if isinstance(reason, str) else None
            )
        r.pad_retrying = msg.get("pad_retrying") is True
        if "exploration_goal" in msg:
            goal = msg["exploration_goal"]
            r.exploration_goal = goal if isinstance(goal, dict) else None
        if msg.get("fleet_exploration_status") in {"unknown", "incomplete", "complete"}:
            r.fleet_exploration_status = msg["fleet_exploration_status"]
        coordination = msg.get("exploration_coordination")
        r.exploration_coordination = (
            coordination if isinstance(coordination, dict) else None
        )
        if "nav_status" in msg:
            r.nav_status = msg["nav_status"]
            if r.nav_status == "failed" and isinstance(
                msg.get("nav_failure_reason"), str
            ):
                reason = msg["nav_failure_reason"].strip()
                r.nav_failure_reason = reason[:MAX_NAV_FAILURE_REASON_LENGTH] or None
            else:
                # A new objective, stop, success, or a generic controller
                # state retires the prior planner diagnostic.
                r.nav_failure_reason = None
        elif "nav_failure_reason" in msg:
            if r.nav_status == "failed" and isinstance(
                msg.get("nav_failure_reason"), str
            ):
                reason = msg["nav_failure_reason"].strip()
                r.nav_failure_reason = reason[:MAX_NAV_FAILURE_REASON_LENGTH] or None
            else:
                r.nav_failure_reason = None
        if isinstance(msg.get("navigation_ready"), bool):
            r.navigation_ready = msg["navigation_ready"]
        if "goal" in msg:
            r.goal = msg["goal"]
        is_nav_active = r.nav_status in ("active", "nav") or bool(r.goal)
        split_paths = "global_planned_path" in msg or "local_planned_path" in msg
        if is_nav_active:
            if "global_planned_path" in msg:
                r.global_planned_path = display_path(
                    list(msg["global_planned_path"] or [])
                )
            if "local_planned_path" in msg:
                r.local_planned_path = display_path(
                    list(msg["local_planned_path"] or [])
                )
            if not split_paths and "planned_path" in msg:
                r.global_planned_path = display_path(list(msg["planned_path"] or []))
                r.local_planned_path = []
            r.planned_path = r.local_planned_path or r.global_planned_path
        else:
            r.global_planned_path = []
            r.local_planned_path = []
            r.planned_path = []
        if "network" in msg:
            r.network = msg["network"] if isinstance(msg["network"], dict) else None
        if "comms_recovery" in msg:
            r.comms_recovery = (
                msg["comms_recovery"]
                if isinstance(msg["comms_recovery"], dict)
                else None
            )
        if r.stop_sent_at is not None and r.reports_stopped:
            r.stop_sent_at = None
        return r

    def expect_stop(self, robot_id: str) -> None:
        """Hold a sent stop as unconfirmed until the robot reports it stopped.

        The earliest unconfirmed stop keeps its time, so repeated Stops cannot
        keep postponing the warning.
        """
        r = self.robots.get(robot_id)
        if r is not None and r.stop_sent_at is None:
            r.stop_sent_at = time.monotonic()

    def attend(self, robot_id: str) -> None:
        """Any operator interaction resets the neglect timer."""
        r = self.robots.get(robot_id)
        if r:
            r.last_attended = time.monotonic()

    def can(self, robot_id: str, cap: str) -> bool:
        r = self.robots.get(robot_id)
        return bool(r and cap in r.capabilities)

    def has_sink(self, robot_id: str) -> bool:
        """Is there currently a socket commands for this robot would reach?"""
        return robot_id in self._sinks

    def disconnect(self, robot_id: str, sink: Any = None) -> None:
        """Retire a socket, but only if it is still the one commands go to.

        `robot_id` is stable across reconnects (protocol rule 5), so a robot
        whose link drops and comes back has TWO sockets alive for as long as it
        takes the server to notice the first one died — and the old socket's
        cleanup runs last. Popping unconditionally therefore unbinds the NEW
        socket, and the robot goes on reporting state over it while every
        command silently goes nowhere: `send` returns False and the dashboard
        still draws the robot as online, because `last_seen` keeps advancing.
        That includes `stop`.

        Passing the socket makes cleanup idempotent per-connection. `None` keeps
        the old unconditional behaviour for callers that genuinely mean "this
        robot is gone".
        """
        if sink is not None and self._sinks.get(robot_id) is not sink:
            return
        self._sinks.pop(robot_id, None)
        robot = self.robots.get(robot_id)
        if robot is not None:
            robot.live_mapping = None
            robot.peer_slam = None

    def remove(self, robot_id: str) -> bool:
        """Remove a robot from the registry."""
        self._sinks.pop(robot_id, None)
        return self.robots.pop(robot_id, None) is not None

    async def command_result(self, robot_id, msg):
        from ..api.command_outcomes import report

        if msg.get("command") == "drive" and msg.get("outcome") == "refused":
            self._drive_active.discard(robot_id)
        pending = self._command_acks.pop((robot_id, msg.get("command_id")), None)
        if pending is None:
            # Steady teleop packets deliberately have no acknowledgement timer.
            # Their failures must still be visible; the socket authenticates rid.
            if msg.get("command") == "drive" and msg.get("outcome") == "refused":
                await report(
                    robot_id,
                    msg["command_id"],
                    "drive",
                    "refused",
                    msg.get("reason", "drive refused"),
                    request_id=msg.get("request_id"),
                )
            return
        timer, metadata = pending
        timer.cancel()
        await report(
            robot_id,
            msg["command_id"],
            metadata["command"],
            msg.get("outcome", "refused"),
            msg.get("reason", "no reason supplied"),
            request_id=metadata["request_id"],
            drive_stream=metadata.get("drive_stream"),
            operator_epoch=msg.get("operator_epoch"),
            operator_generation=msg.get("operator_generation"),
        )

    async def send(self, robot_id: str, msg: dict[str, Any]) -> bool:
        from uuid import uuid4
        from ..api.command_outcomes import (
            OPERATOR_COMMANDS,
            begin,
            command_name,
            current_command,
            report,
        )

        command = command_name(msg)
        observed = msg.get("type") in OPERATOR_COMMANDS
        request_id = msg.get("command_id") or current_command.get()
        command_id = str(uuid4())
        drive = msg.get("type") == "drive"
        drive_moving = bool(
            msg.get("linear") or msg.get("angular") or msg.get("vertical")
        )
        drive_boundary = drive and drive_moving != (robot_id in self._drive_active)
        summary = observed and (not drive or drive_boundary)
        metadata = {"command": command, "request_id": request_id}
        if drive_boundary:
            metadata["drive_stream"] = "start" if drive_moving else "stop"
        elif not drive and robot_id in self._drive_active and observed:
            metadata["drive_stream"] = "stop"
        if observed:
            msg = {**msg, "command_id": command_id, "request_id": request_id}
            if drive_boundary:
                msg["drive_stream"] = metadata["drive_stream"]
            if summary:
                begin({**msg, "robot_id": robot_id, **metadata}, record_drive=True)

        async def refused(reason, outcome="not_delivered"):
            if drive:
                self._drive_active.discard(robot_id)
            if observed:
                await report(
                    robot_id,
                    command_id,
                    command,
                    outcome,
                    reason,
                    request_id=request_id,
                )
            return False

        moving = (
            msg.get("type") in {"plan_objective", "body_command", "flight_command"}
            or (
                msg.get("type") == "drive"
                and (msg.get("linear") or msg.get("angular") or msg.get("vertical"))
            )
            or (msg.get("type") == "explore" and msg.get("enabled"))
        )
        reason = self.command_guard(robot_id) if moving and self.command_guard else None
        if reason:
            return await refused(reason, "refused")
        sink = self._sinks.get(robot_id)
        if sink is None:
            return await refused("adapter is disconnected (no command sink)")
        robot = self.robots.get(robot_id)
        generation = robot.command_generation if robot else None
        if moving and robot and robot.live_mapping:
            live = robot.live_mapping
            msg = {
                **msg,
                "mission_id": live["mission_id"],
                "robot_map_epoch": live["robot_map_epoch"],
                "map_run_id": live["run_id"],
            }
        key = (robot_id, command_id)
        acknowledges = self.can(robot_id, "command_ack")
        if summary and acknowledges:

            async def unconfirmed():
                if self._command_acks.pop(key, None) is not None:
                    await refused(
                        "adapter did not acknowledge within 10 s; delivery unconfirmed"
                    )

            timer = asyncio.get_running_loop().call_later(
                10.0, lambda: asyncio.create_task(unconfirmed())
            )
            self._command_acks[key] = (timer, metadata)
        if observed:
            if drive and drive_moving:
                self._drive_active.add(robot_id)
            else:
                self._drive_active.discard(robot_id)
        try:
            await sink.send_json(msg)
            if moving and robot and robot.command_generation != generation:
                pending = self._command_acks.pop(key, None)
                if pending:
                    pending[0].cancel()
                return await refused(
                    "robot connection or map generation changed during send"
                )
            if summary and not acknowledges:
                await report(
                    robot_id,
                    command_id,
                    command,
                    "sent",
                    "sent to adapter (admission acknowledgements unsupported)",
                    request_id=request_id,
                    drive_stream=metadata.get("drive_stream"),
                )
            if robot and supersedes_stop(msg):
                # A newer operator motion command supersedes an earlier stop.
                robot.stop_sent_at = None
            return True
        except asyncio.CancelledError:
            pending = self._command_acks.pop(key, None)
            if pending:
                pending[0].cancel()
            await refused("command superseded; delivery unconfirmed")
            raise
        except Exception as exc:
            pending = self._command_acks.pop(key, None)
            if pending:
                pending[0].cancel()
            # The adapter may have reconnected while this send was waiting.
            # Retire only the socket that actually failed; removing the
            # replacement would leave telemetry online while all controls
            # silently route nowhere.
            self.disconnect(robot_id, sink)
            return await refused(f"adapter send failed: {exc}")

    async def broadcast_control(self, msg: dict[str, Any]) -> None:
        """Push an out-of-band control message (e.g. comms_settings) to all adapters."""
        for robot_id, sink in list(self._sinks.items()):
            try:
                await sink.send_json(msg)
            except Exception:
                pass


registry = Registry()
