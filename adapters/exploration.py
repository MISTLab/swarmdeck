"""MGG ROS 2 PCI control shared by simulation and hardware adapters.

MGG selects exploration goals; the robot's existing navigation stack executes
and collision-checks them. No planner output is accepted outside an explicit
operator exploration session.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import re
import threading
import time
from typing import TYPE_CHECKING
import uuid

from adapters.exploration_telemetry import emit_event
from adapters.navigation_result import is_recoverable_controller_failure
from adapters.wedge_sites import (
    AERIAL_ROBOT_TYPES,
    WEDGE_EXCLUSION_MAX,
    WEDGE_EXCLUSION_REACH_M,
    WEDGE_EXCLUSION_TTL_S,
    WedgeSites,
    wedge_exclusion_centre,
)
from adapters.peer_separation import (
    DEFAULT_PRIORITY_WAIT_MAX_S,
    DEFAULT_YIELD_HOLD_S,
    is_peer_stop,
    is_priority_wait,
    peer_yield_hold_s,
    yielded_peer,
)

if TYPE_CHECKING:
    from mgg_msgs.srv import PciIdentifiedTrigger

# Ordinary ground sessions only; controller recovery and pad retry batches
# own their separate deadlines. Drones use fleet.drone.no_plan_return_s.
FIRST_PATH_WAIT_S = 60.0


def is_physical_no_progress_failure(reason) -> bool:
    """Recognize a terminal result proving execution was physically blocked.

    Either the controller's explicit progress-checker result, the adapter's
    own route progress watchdog (``adapters.route_progress``), which catches a
    robot rocking on an obstacle without ever leaving Nav2's movement radius,
    the local executor's report of a robot that did not move as commanded
    (``adapters.local_execution`` CommandedMotion),
    or the tilt guard's recoverable forms (``adapters.tilt_guard``): a robot starting
    to climb what it pushes against. The guard's terminal-limit form is
    deliberately not matched, so it stays terminal. Or the drone's EGO-Planner finding no trajectory (``adapters.ego_route``), which
    replans as MGG's route choice may be at fault.
    """

    return bool(
        isinstance(reason, str)
        and re.search(
            r"\bfailed to make progress\b|\bno progress along the route\b"
            r"|\bdid not move as commanded\b"
            r"|\btilt rising\b[^;]*\bwithout progress\b"
            r"|\btilt \d+° past the \d+° limit \([^;]*\); replanning\b"
            r"|\btrajectory failed\b[^;]*; replanning\b",
            reason,
            re.IGNORECASE,
        )
    )


def is_unflown_route_refusal(reason) -> bool:
    """The drone refused MGG's route before flying any of it: its planned
    path runs into a wall the drone has seen (adapters/drone_clearance.py,
    diag-drone3 §1.1). No movement failed; MGG's route choice did."""
    return isinstance(reason, str) and reason.startswith("route refused before flight")


# MGG PCI's status while it retries a plan that found nothing, e.g. "planner
# returned no path; retrying automatically in 1.0 s".
NO_PATH_REASON = re.compile(r"\bno path\b.*\bretrying\b", re.IGNORECASE)

# A session that ends locally exhausted or blocked within reach of one of the
# robot's own zones explores again this long after that zone expires, once
# the zone set without it has reached MGG (drone-r3 robot_1), seconds.
ZONE_EXPIRY_RESTART_MARGIN_S = 1.0

# XY displacement driven on recovery replacement paths that counts as
# progress: it resets the peer stops. Movement attempts reset only on a controller success, so this
# can never re-admit a tilt retreat (recovery_remaining).
RECOVERY_PROGRESS_M = 1.0

# How long a drone's lookahead pci_replan may stay unanswered before it is
# dropped (lane drone-smooth); MGG answered in 0.2-0.5 s in the SubT session.
LOOKAHEAD_REPLY_S = 10.0
# PCI's refusal of a pci_replan while its own retry cycle plans (a lookahead
# that found no path leaves PCI retrying by itself): that cycle's path or
# status is awaited rather than the session blocked.
PLANNING_ALREADY_RUNNING = "a planning cycle is already running"
# The viewpoint selector's status reason (C2a, exploration v2) while the goal
# it handed out is invalid; repeated with the invalidation's own stamp until
# a plan request answers it.
SELECTOR_INVALIDATED = "commitment_invalidated"


@dataclass
class Lookahead:
    """The next route asked for while a drone's scouting route is flown
    (lane drone-smooth): `route` is the bridge's route it would continue
    (opaque here, handed back as follow_path(continues=)), under controller
    goal generation `goal_generation`. `stale`: that route ended while the
    request was still unanswered; its path is never flown."""

    route: object
    goal_generation: int
    stale: bool = False
    future: object = None
    deadline: float = 0.0
    reply_ok: bool | None = None
    path_received: bool = False
    path_empty: bool = False
    # The selector invalidation (session_id, stamp_ns) this request answers.
    invalidation: tuple | None = None


@dataclass(frozen=True)
class PlannerPose:
    """One MGG pose, retained in full for the controller boundary."""

    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float


@dataclass(frozen=True)
class PlannerPath:
    """A validated path whose source timestamp is its execution revision."""

    frame_id: str
    revision_ns: int
    poses: tuple[PlannerPose, ...]
    # Atomic selector identity retained through reservation and lookahead waits.
    goal_id: int | None = None
    session_id: str = ""
    request_id: str = ""
    # Explicit objective leg semantics; an energy estimate is never a motion certificate.
    objective_continuation: bool = False
    estimated_home_route_length_m: float | None = None


def planner_path(
    path,
    expected_frame: str,
    planar_tolerance_m: float = 0.0,
    max_inclination_rad: float = math.radians(30.0),
) -> PlannerPath:
    """Validate a ROS-like MGG path without importing ROS.

    MGG is the terrain authority. Preserve XYZ and validate only the message
    contract here. Legacy tolerance arguments remain accepted for callers;
    they never veto planner-certified terrain.
    """
    frame = str(path.header.frame_id).lstrip("/")
    if frame != str(expected_frame).lstrip("/"):
        raise ValueError(
            f"path frame {path.header.frame_id!r} differs from {expected_frame!r}"
        )
    stamp = path.header.stamp
    sec, nanosec = int(stamp.sec), int(stamp.nanosec)
    if sec < 0 or not 0 <= nanosec < 1_000_000_000:
        raise ValueError("path has an invalid timestamp")
    revision_ns = sec * 1_000_000_000 + nanosec
    poses: list[PlannerPose] = []
    for index, stamped in enumerate(path.poses):
        pose_frame = str(getattr(getattr(stamped, "header", None), "frame_id", ""))
        if pose_frame and pose_frame.lstrip("/") != frame:
            raise ValueError(
                f"path pose {index} frame {pose_frame!r} differs from {frame!r}"
            )
        pose = stamped.pose
        p, q = pose.position, pose.orientation
        values = (
            float(p.x),
            float(p.y),
            float(getattr(p, "z", 0.0)),
            float(q.x),
            float(q.y),
            float(q.z),
            float(q.w),
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"path pose {index} contains a nonfinite value")
        norm = math.sqrt(sum(value * value for value in values[3:]))
        if norm < 1e-9:
            raise ValueError(f"path pose {index} has an invalid orientation")
        qx, qy, qz, qw = (value / norm for value in values[3:])
        # A planar quaternion can have yaw, but no roll or pitch. These two
        # rotation-matrix terms are zero for every yaw-only orientation.
        tilt_x = 2.0 * (qx * qz - qw * qy)
        tilt_y = 2.0 * (qy * qz + qw * qx)
        z_alignment = 1.0 - 2.0 * (qx * qx + qy * qy)
        if math.atan2(math.hypot(tilt_x, tilt_y), z_alignment) > 1e-4:
            raise ValueError(f"path pose {index} is not planar")
        poses.append(PlannerPose(*values[:3], qx, qy, qz, qw))
    if not poses:
        raise ValueError("path is empty")
    return PlannerPath(
        frame,
        revision_ns,
        tuple(poses),
        getattr(path, "goal_id", None),
        getattr(path, "session_id", ""),
        getattr(path, "request_id", ""),
    )


def follow_path_goal(plan: PlannerPath, reverse: bool = False):
    """Convert the transport-free path to a Nav2 FollowPath goal.

    Only a path MGG marks reverse goes to the controller that may reverse
    (swarmdeck_nav nav2_params_v2.yaml FollowReversePath); every other path
    goes to FollowPath, which never does.
    """
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from nav2_msgs.action import FollowPath

    if not plan.poses:
        raise ValueError("path is empty")
    goal = FollowPath.Goal()
    goal.controller_id = "FollowReversePath" if reverse else "FollowPath"
    goal.path = Path()
    goal.path.poses = []
    goal.path.header.frame_id = plan.frame_id
    goal.path.header.stamp.sec = plan.revision_ns // 1_000_000_000
    goal.path.header.stamp.nanosec = plan.revision_ns % 1_000_000_000
    for source in plan.poses:
        pose = PoseStamped()
        pose.header = goal.path.header
        pose.pose.position.x = source.x
        pose.pose.position.y = source.y
        pose.pose.position.z = source.z
        pose.pose.orientation.x = source.qx
        pose.pose.orientation.y = source.qy
        pose.pose.orientation.z = source.qz
        pose.pose.orientation.w = source.qw
        goal.path.poses.append(pose)
    return goal


class PlanTiming:
    """Monotonic stage times of one MGG path, summarised in one log line.

    The stages are the replan request that asked for the path, its arrival,
    the end of its validation, the peer reservation grant, its submission to the controller, the
    controller's acceptance (when the bridge reports it) and the first
    ``MOTION_M`` of displacement from where the robot stood at submission.
    Displacement is sampled on the exploration tick, so it is a bound, not an
    exact time. At most one line per path, and at most one per
    ``MIN_INTERVAL_S``; suppressed lines are counted in the next.
    """

    MOTION_M = 0.10
    MIN_INTERVAL_S = 1.0

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.stages = None
        self.revision_ns = None
        self.age_s = None
        self.origin = None
        self.requested_at = None
        self.terminal_at = None
        self.request_after_terminal = None
        self.granted_at = None
        self.logged_at = -math.inf
        self.suppressed = 0

    def requested(self):
        now = self.clock()
        self.requested_at = now
        self.request_after_terminal = (
            now - self.terminal_at if self.terminal_at is not None else None
        )
        self.terminal_at = None

    def controller_finished(self):
        self.terminal_at = self.clock()

    def received(self, revision_ns, age_s, received_at=None):
        """Start a new path; return the unlogged summary of the previous one.

        ``received_at`` is when the path arrived, taken before validation, so
        validation time shows as the ``validated`` stage and never as planner
        round trip.
        """
        previous = self.finish("superseded")
        now = self.clock() if received_at is None else received_at
        self.stages = {"received": now}
        if self.requested_at is not None:
            self.stages["requested"] = self.requested_at
        self.revision_ns, self.age_s = revision_ns, age_s
        self.origin = self.granted_at = None
        return previous

    def mark(self, stage):
        if self.stages is not None and stage not in self.stages:
            self.stages[stage] = self.clock()
            if stage == "granted":
                self.granted_at = self.stages[stage]

    def sent(self, pose):
        self.mark("sent")
        self.origin = _planar_xy(pose)

    def observe(self, pose):
        """Record first motion; return the summary line once it is seen."""
        if self.stages is None or self.origin is None or "moved" in self.stages:
            return None
        here = _planar_xy(pose)
        if here is None or math.dist(here, self.origin) < self.MOTION_M:
            return None
        self.mark("moved")
        return self.finish("moving")

    def finish(self, outcome):
        """Return the path's summary line (rate-limited) and forget it."""
        stages, self.stages = self.stages, None
        if stages is None:
            return None
        now = self.clock()
        if now - self.logged_at < self.MIN_INTERVAL_S:
            self.suppressed += 1
            return None
        self.logged_at = now
        received = stages["received"]
        parts = [f"path {self.revision_ns} at t={received:.3f}"]
        if self.age_s is not None:
            parts.append(f"age {self.age_s:.3f} s")
        if self.request_after_terminal is not None:
            parts.append(f"terminal->replan {self.request_after_terminal:.3f} s")
        if "requested" in stages:
            parts.append(f"replan->path {received - stages['requested']:.3f} s")
        for stage in ("validated", "granted", "sent", "accepted", "moved"):
            if stage in stages:
                parts.append(f"->{stage} {stages[stage] - received:.3f} s")
        parts.append(outcome)
        if self.suppressed:
            parts.append(f"{self.suppressed} earlier line(s) suppressed")
            self.suppressed = 0
        return "exploration timing: " + "; ".join(parts)

    def since_grant(self):
        return None if self.granted_at is None else self.clock() - self.granted_at


def _planar_xy(pose):
    try:
        if isinstance(pose, dict):
            x, y = float(pose["x"]), float(pose["y"])
        else:
            x, y = float(pose.x), float(pose.y)
    except (AttributeError, KeyError, TypeError, ValueError):
        return None
    return (x, y) if math.isfinite(x) and math.isfinite(y) else None


# `stop(end=AWAIT_PLANNER_END)`: MGG's empty path stopped the session; its
# end is MGG's terminal status, still to come.
AWAIT_PLANNER_END = object()


@dataclass(frozen=True)
class ExplorationEnds:
    """How exploration's sessions ended, read in one step (end_state)."""

    active: bool
    awaiting_terminal: bool
    ended: int
    end: tuple | None
    # The planner's end was published after the session it ended started
    # (PCI's status is latched: one stamped at or before the start may be
    # an older answer's).
    end_fresh: bool = True


class MggExploration:
    # How sessions end (see __init__), also for instances built without it.
    ended = 0
    end = None
    end_fresh = True
    awaiting_terminal = False
    _end_lock = threading.Lock()
    # A drone's route continuity (lane drone-smooth; _lookahead_tick): the
    # outstanding Lookahead; its path awaiting the peer reservation grant,
    # (plan, session generation, Lookahead); the executing route's
    # reservation given up for that path; a lookahead asked for during the
    # executing route; MGG's end (its empty path, its terminal status)
    # received while that route was flown, applied when it ends; and a
    # lookahead asked for in this session.
    lookahead = None
    continuation = None
    executing_released = False
    asked_ahead = False
    planner_ended_ahead = False
    terminal_status_ahead = None
    lookahead_session = False
    continuity_cancel = None
    continuity_drain_until = None
    continuity_fence_error = None
    lookahead_drain_s = 1.0
    # Exploration v2 (on_selector_status): the latest selector invalidation
    # accepted, (session_id, stamp_ns), retained to drop its heartbeats; the
    # same while the selector still reports it (open_invalidation); while
    # no plan request has been sent since (pending_invalidation); and the
    # early request MGG refused, (route, invalidation), asked again once the
    # cancel/drain fence is done (invalidation_retry).
    invalidation_key = None
    open_invalidation = None
    pending_invalidation = None
    invalidation_retry = None

    def __init__(self, bridge, config):
        from std_srvs.srv import Trigger
        from nav_msgs.msg import Path
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from adapters.mapping_authority import planning_frame

        self.bridge = bridge
        self.identified = getattr(bridge, "robot_type", None) in AERIAL_ROBOT_TYPES
        self.session_id = ""
        self._request_counter = 0
        self._issued_requests = set()
        self._last_path_identity = None
        self.awaiting_terminal = False
        # How sessions end, recorded as they do: `ended` counts the ends,
        # `end` is the latest (status, the planner's reason, reported by the
        # planner rather than stopped by the adapter). With `active` and
        # `awaiting_terminal` they change together under _end_lock, and are
        # read together through end_state(): a reader on another thread (the
        # drone's region task) never sees half an end.
        self._end_lock = threading.Lock()
        self.ended = 0
        self.end = None
        self.status = "idle"
        self.reason = None
        self.active = False
        self.generation = 0
        self.started_ns = 0
        self.last_path_revision_ns = 0
        self.pending_plan = None
        self.pending_authority_replan = None
        self.executing_plan = None
        self.executing_goal_generation = None
        self.completed_goal_generation = None
        self.replan_requested_generation = -1
        self.replan_requested_recovery = False
        self.controller_replan_generation = -1
        self.controller_goal_generation = None
        self.controller_replan_attempts = 0
        self.controller_replan_deadline = 0.0
        self.controller_replan_due = 0.0
        self.controller_replan_uncounted = False
        self.controller_replan_peer_stop = False
        self.peer_priority_waited_s = 0.0
        self.consecutive_peer_stops = 0
        self.peer_stops_since_success = 0
        self.recovery_progress_xy = (0.0, 0.0)
        self.recovery_stint_start = None
        self.recovery_stint_last = None
        self.awaiting_replan_path = False
        self.no_go_retry_windows = 0
        self.pad_retry_batches = 0
        self.pad_retry_pause_until = None
        self.pending = None
        self.pending_kind = None
        self.pending_recovery = False
        self.pending_stop = None
        self.deadline = 0.0
        self.first_path_deadline: float | None = None
        self.stop_deadline = 0.0
        self.timing = PlanTiming()
        self.request_type = Trigger.Request
        self.frame = planning_frame(bridge)
        configured_frame = str(config.get("frame") or "").lstrip("/")
        if configured_frame and configured_frame != self.frame:
            raise ValueError(
                "exploration.frame must match the configured MGG planning frame"
            )
        self.planar_tolerance_m = max(
            0.0, float(config.get("planar_tolerance_m", 0.10))
        )
        self.teleop_resume_quiet_s = max(
            0.0, float(config.get("teleop_resume_quiet_s", 3.0))
        )
        self.teleop_paused = False
        self.max_inclination_rad = max(
            0.0, float(config.get("max_inclination_rad", math.radians(30.0)))
        )
        self.controller_replan_max_attempts = self._bounded_int(
            # Two replacement paths allow three failed movement attempts total.
            config.get("controller_replan_max_attempts", 2),
            0,
            20,
            2,
        )
        self.controller_replan_deadline_s = self._bounded_float(
            config.get("controller_replan_deadline_s", 15.0), 0.1, 300.0, 15.0
        )
        self.controller_replan_backoff_s = self._bounded_float(
            config.get("controller_replan_backoff_s", 0.25), 0.0, 10.0, 0.25
        )
        # How many further recovery windows a robot stopped for a peer or
        # inside a no-go zone waits
        # for MGG's own retry of a "no path" before exploration is blocked:
        # 8 windows of controller_replan_deadline_s, about 2 minutes. Run 13
        # (diag-run13 §2): without a bound, two robots waited 214 and 527 s.
        self.no_go_retry_max_windows = self._bounded_int(
            config.get("no_go_retry_max_windows", 8), 0, 100, 8
        )
        # How long a robot that stopped for a peer stands before it asks for
        # a fresh plan (adapters/peer_separation.py).
        self.peer_yield_hold_s = self._bounded_float(
            config.get("peer_yield_hold_s", DEFAULT_YIELD_HOLD_S),
            0.0,
            10.0,
            DEFAULT_YIELD_HOLD_S,
        )
        # Holds while this robot waits its turn to depart beside a higher id
        # (adapters/peer_separation.py) are not movement failures; at most
        # this much of them per goal, after which a wait counts as one.
        self.peer_priority_wait_max_s = self._bounded_float(
            config.get("peer_priority_wait_max_s", DEFAULT_PRIORITY_WAIT_MAX_S),
            0.0,
            600.0,
            DEFAULT_PRIORITY_WAIT_MAX_S,
        )
        # A stop for a peer robot (a yield, or a turn wait beyond that cap)
        # is no physical failure, so it never spends the movement attempts
        # above. It has its own bound instead: more than this many peer stops
        # without progress block exploration (diag-run15 §2: three robots,
        # 23.4 robot-min, were retired after 2-3 ordinary yields).
        self.peer_yield_max_consecutive = self._bounded_int(
            config.get("peer_yield_max_consecutive", 6), 0, 100, 6
        )
        # Progress resets the count above, not this ceiling on all the peer
        # stops of one recovery (since the last goal success): a robot that
        # yields, drives 1 m, yields and drives back cannot recover forever.
        self.peer_yield_max_total = self._bounded_int(
            config.get("peer_yield_max_total", 18), 0, 1000, 18
        )
        # Routes the drone refused unflown (is_unflown_route_refusal) spend
        # no movement attempt; more than this many since the last success
        # block exploration, so MGG cannot repeat one forever.
        self.unflown_refusal_max = self._bounded_int(
            config.get("unflown_refusal_max", 3), 0, 100, 3
        )
        self.unflown_refusals = 0
        from adapters.terrain_exclusions import shared_terrain_exclusions

        self.terrain_exclusions = shared_terrain_exclusions(bridge, config)
        from adapters.scouting_exclusions import shared_scouting_exclusions

        # This robot's own geometry-wedged sites (adapters/wedge_sites.py),
        # excluded from its exploration alone.
        self.scouting_exclusions = shared_scouting_exclusions(bridge)
        self.wedge_sites = WedgeSites()
        self.coordinator = None
        if config.get("peer_coordination", False):
            from adapters.peer_coordination import PeerCoordinator

            self.coordinator = PeerCoordinator(bridge, config)
        namespace = str(config.get("namespace") or f"/{bridge.id}/mgg").rstrip("/")
        plan_service, path_type = Trigger, Path
        suffix = ""
        if self.identified:
            from mgg_msgs.msg import IdentifiedPath
            from mgg_msgs.srv import PciIdentifiedTrigger

            plan_service, path_type = PciIdentifiedTrigger, IdentifiedPath
            suffix = "_identified"
        self.start_client = bridge.node.create_client(
            plan_service, f"{namespace}/pci_trigger{suffix}"
        )
        self.replan_client = bridge.node.create_client(
            plan_service, f"{namespace}/pci_replan{suffix}"
        )
        self.stop_client = bridge.node.create_client(Trigger, f"{namespace}/pci_stop")
        self.cancel_planning_client = bridge.node.create_client(
            Trigger, f"{namespace}/cancel_exploration_planning"
        )
        self.lookahead_drain_s = max(1.0, float(config.get("lookahead_drain_s", 1.0)))
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = bridge.node.create_subscription(
            path_type,
            f"{namespace}/command_path{suffix}",
            self.on_identified_path if self.identified else self.on_path,
            qos,
        )
        self.status_subscription = bridge.node.create_subscription(
            String, f"{namespace}/status", self.on_status, qos
        )
        self.selector_status_subscription = None
        if self.identified:
            from mgg_msgs.msg import LocalPlannerStatus

            self.selector_status_subscription = bridge.node.create_subscription(
                LocalPlannerStatus,
                f"{namespace}/viewpoint_selector/status",
                self.on_selector_status,
                qos,
            )
        self.timer = bridge.node.create_timer(0.2, self.tick)
        # Events that should not wait for the next 0.2 s tick (a reservation
        # settling) arm this one-shot timer instead; see wake().
        self.wake_lock = threading.Lock()
        self.wake_due = None
        self.wake_timer = self._steady_timer(bridge.node, self._on_wake)

    def warn(self, text):
        self.reason = str(text).strip()[:512] or None
        self.bridge.node.get_logger().warning(f"[{self.bridge.id}] exploration: {text}")

    def _log_timing(self, line):
        if line:
            self.bridge.node.get_logger().info(f"[{self.bridge.id}] {line}")

    def _robot_pose(self, plan):
        """The robot's pose in the plan's frame, or None; only for timing."""
        read = getattr(self.bridge, "_route_progress_pose", None)
        try:
            return read(plan.frame_id) if callable(read) else None
        except Exception:
            return None

    WAKE_FALLBACK_PERIOD_S = 0.02

    @classmethod
    def _steady_timer(cls, node, callback):
        """A cancelled timer on the monotonic clock, armed by wake().

        The steady clock matches the coordinator's monotonic settle deadline
        even when the node runs on simulation time.
        """
        try:
            from rclpy.clock import Clock, ClockType

            timer = node.create_timer(
                cls.WAKE_FALLBACK_PERIOD_S,
                callback,
                clock=Clock(clock_type=ClockType.STEADY_TIME),
            )
        except (ImportError, TypeError):
            timer = node.create_timer(cls.WAKE_FALLBACK_PERIOD_S, callback)
        timer.cancel()
        return timer

    def wake(self, delay_s=0.0):
        """Run tick() ``delay_s`` monotonic seconds from now, once.

        An earlier pending wake is kept. tick() is idempotent, so an extra
        run only moves work that the periodic tick would do anyway earlier.
        """
        timer = getattr(self, "wake_timer", None)
        if timer is None:
            return
        delay = max(0.001, float(delay_s))
        due = time.monotonic() + delay
        with self.wake_lock:
            if self.wake_due is not None and self.wake_due <= due:
                return
            self.wake_due = due
            try:
                timer.timer_period_ns = int(delay * 1e9)
            except Exception:
                pass  # An older rclpy fires at the fallback period instead.
            timer.reset()

    def _on_wake(self):
        with self.wake_lock:
            due = self.wake_due
            if due is not None and time.monotonic() < due - 5e-4:
                return
            self.wake_due = None
            self.wake_timer.cancel()
        self.tick()

    def _wake_at_reservation_settle(self):
        """Dispatch as soon as the coordinator's settle interval ends."""
        remaining = getattr(self.coordinator, "settle_remaining_s", None)
        remaining = remaining() if callable(remaining) else None
        if remaining is not None:
            self.wake(remaining)

    def controller_accepted(self, goal_generation):
        """Bridge hook: the controller accepted the goal of this generation."""
        if goal_generation == self.executing_goal_generation:
            self.timing.mark("accepted")

    def controller_finished(self):
        """Bridge hook: the controller goal reached a terminal state.

        The next tick releases the reservation and asks MGG for the next path;
        run it now rather than up to 0.2 s later while the robot stands.
        """
        self.timing.controller_finished()
        self.wake()

    @staticmethod
    def _bounded_float(value, lower, upper, default):
        try:
            parsed = float(value)
        except (TypeError, ValueError, OverflowError):
            return default
        return min(upper, max(lower, parsed)) if math.isfinite(parsed) else default

    @staticmethod
    def _bounded_int(value, lower, upper, default):
        try:
            parsed = int(value)
        except (TypeError, ValueError, OverflowError):
            return default
        return min(upper, max(lower, parsed))

    def end_state(self) -> ExplorationEnds:
        with self._end_lock:
            return ExplorationEnds(
                self.active,
                self.awaiting_terminal,
                self.ended,
                self.end,
                self.end_fresh,
            )

    def drop_awaited_terminal(self) -> bool:
        """Give up on MGG's terminal status after an empty path (it did not
        come); True if one was awaited."""
        with self._end_lock:
            awaited = self.awaiting_terminal
            self.awaiting_terminal = False
            return awaited

    def start(self):
        """None if admitted (including already active), otherwise a plain refusal."""
        if self.active:
            self.bridge.node.get_logger().info("Explore accepted: already active")
            return
        self.teleop_paused = False
        self.zone_restart = None
        self.reason = None
        if any(
            future is not None and not future.done()
            for future in (self.pending, self.pending_stop)
        ):
            reason = "previous MGG request is still finishing; retry Explore shortly"
            self.warn(reason)
            return reason
        if (
            not self.start_client.service_is_ready()
            or not self.stop_client.service_is_ready()
        ):
            reason = "MGG start/stop services are unavailable"
            self.warn(reason)
            self.status = "blocked"
            return reason
        self.bridge.cancel_goal()
        self.generation += 1
        generation = self.generation
        self.session_id = uuid.uuid4().hex
        self._request_counter = 0
        self._issued_requests = set()
        self._last_path_identity = None
        self.invalidation_key = self.open_invalidation = None
        self.pending_invalidation = self.invalidation_retry = None
        self.started_ns = self.bridge.node.get_clock().now().nanoseconds
        self.last_path_revision_ns = 0
        self.pending_plan = None
        self.pending_authority_replan = None
        self.executing_plan = None
        self.executing_goal_generation = None
        self.completed_goal_generation = None
        self.replan_requested_generation = -1
        self.replan_requested_recovery = False
        self._clear_route_continuity()
        supervisor = getattr(self.bridge, "supervisor", None)
        if supervisor is not None:
            supervisor._clear("planning_cancel_failed")
        self._clear_controller_replan()
        with self._end_lock:
            self.awaiting_terminal = False
            self.status = "starting"
            self.active = True
        now = time.monotonic()
        self.deadline = now + 30.0
        # A successful Start and PCI's repeated "waiting" statuses do not
        # promise a path. Every fresh session has a first-path deadline;
        # the drone's flight watchdog spans restarts as well.
        from adapters.drone_config import DroneConfig

        flight_config = getattr(self.bridge, "flight_config", None)
        first_path_s = (
            flight_config.no_plan_return_s
            if isinstance(flight_config, DroneConfig)
            else FIRST_PATH_WAIT_S
        )
        self._start_plan_wait(now)
        self.first_path_deadline = now + first_path_s
        try:
            self.pending = self._send_plan_request(self.start_client)
            self.pending_kind = "start"
            self.pending_recovery = False
            self.timing.requested()
        except Exception as exc:
            reason = f"start request failed: {exc}"
            self.warn(reason)
            self.stop()
            return reason
        epoch = getattr(self, "_plan_request_epoch", 0)
        self.pending.add_done_callback(
            lambda future: self.started(future, generation, "start", False, epoch)
        )

    def started(
        self,
        future,
        generation,
        request_kind="start",
        recovery=False,
        request_epoch=None,
    ):
        if self.pending is future:
            self.pending = None
            self.pending_kind = None
            self.pending_recovery = False
        if (
            generation != self.generation
            or getattr(self, "teleop_paused", False)
            or (
                request_epoch is not None
                and request_epoch != getattr(self, "_plan_request_epoch", 0)
            )
        ):
            return
        if self._completed_goal_superseded():
            return
        try:
            if recovery and self.controller_replan_generation != generation:
                return
            if (
                recovery
                and self.controller_goal_generation != self.bridge._goal_generation
            ):
                self.warn("controller goal ownership changed before replan reply")
                self._stop_without_motion(status="stopped")
                return
            if request_kind == "lookahead":
                self._lookahead_answered(future)
                return
            if request_kind == "replan":
                # Path delivery and its peer decision can precede the Trigger
                # reply. Preserve that newer work even if the reply fails.
                if self.executing_plan is not None or self.pending_plan is not None:
                    return
                if self.replan_requested_generation == generation:
                    requested_recovery = self.replan_requested_recovery
                    self.replan_requested_generation = -1
                    self.replan_requested_recovery = False
                    self._request_replan(generation, recovery=requested_recovery)
                    return
            response = future.result()
            if (
                not response.success
                and request_kind == "replan"
                and self.lookahead_session
                and PLANNING_ALREADY_RUNNING in str(response.message or "")
            ):
                # PCI is retrying by itself since a lookahead (lane
                # drone-smooth): its path or its status is coming.
                self.status = "waiting"
                self.bridge.node.get_logger().info(
                    f"[{self.bridge.id}] exploration: MGG is already planning; "
                    "its path is awaited"
                )
                return
            if not response.success:
                self.warn(response.message or f"MGG rejected {request_kind}")
                self.stop(status="blocked" if request_kind == "replan" else "stopped")
                return
            if (
                recovery
                and self.executing_plan is None
                and self.controller_replan_due == math.inf
            ):
                # A rejected segment or blocked status can precede this Trigger
                # acknowledgement. Preserve its already-scheduled next attempt.
                self.awaiting_replan_path = True
            if self.replan_requested_generation == generation:
                requested_recovery = self.replan_requested_recovery
                self.replan_requested_generation = -1
                self.replan_requested_recovery = False
                self._request_replan(generation, recovery=requested_recovery)
        except Exception as exc:
            self.warn(f"{request_kind} failed: {exc}")
            self.stop(status="blocked" if request_kind == "replan" else "stopped")

    def stop(
        self,
        *,
        notify_planner=True,
        status="stopped",
        cancel_navigation=True,
        end=None,
        fresh=True,
    ):
        """Stop the session. `end`: None, the adapter's own stop, recorded
        as such; AWAIT_PLANNER_END, MGG's empty path (the end is its status,
        to come); or MGG's whole end (status, reason, True), recorded even
        after an empty path. The record, the end count and the flags change
        in one step, before anything that can block.

        The whole ending transition (whether the session ended, the cancel,
        the ownership snapshot) runs under the bridge goal lock, outermost,
        as an operator takeover does (goal lock, then this stop, then
        _end_lock): an operator command lands before it, and the session has
        no end to restart from, or after it, and cancels the restart
        (ground-escape re-review r2). Only the zone-expiry lookup of a
        restart runs after it; publishing and starting the restart
        revalidate under the goal lock."""
        with self.bridge._goal_lock:
            restart = self._end_session(
                notify_planner=notify_planner,
                status=status,
                cancel_navigation=cancel_navigation,
                end=end,
                fresh=fresh,
            )
        if restart is not None:
            self._schedule_zone_restart(*restart)

    def _end_session(self, *, notify_planner, status, cancel_navigation, end, fresh):
        """stop()'s transition, under the goal lock; returns the restart to
        schedule as (status, session generation, goal generation), or None."""
        self.teleop_paused = False
        if self.active:
            # A tilt retreat serves this session's recovery; it stops, with
            # a zero Twist, before the session reports its outcome.
            owned = {
                owned
                for owned in (
                    self.executing_goal_generation,
                    self.controller_goal_generation,
                    self.completed_goal_generation,
                )
                if type(owned) is int
            }
            stop_retreat = getattr(self.bridge, "stop_tilt_retreat", None)
            if owned and callable(stop_retreat):
                stop_retreat(owned, f"exploration {status}")
        if status in ("complete", "locally_exhausted"):
            self.reason = None
        # Disable intake before touching ROS: a late service response or path
        # cannot re-arm exploration after Stop All or manual control.
        with self._end_lock:
            self.status = status
            was_active = self.active
            awaited = self.awaiting_terminal
            if end is AWAIT_PLANNER_END:
                self.awaiting_terminal = was_active
            else:
                self.awaiting_terminal = False
                if end is not None:
                    if was_active or awaited:
                        self.ended += 1
                        self.end = end
                        self.end_fresh = fresh
                elif was_active:
                    self.ended += 1
                    self.end = (status, None, False)
                    self.end_fresh = True
            self.active = False
        self.generation += 1
        self._finish_event_timing(status)
        self.pending_plan = None
        self.pending_authority_replan = None
        self.executing_plan = None
        self.executing_goal_generation = None
        self.completed_goal_generation = None
        self.replan_requested_generation = -1
        self.replan_requested_recovery = False
        self._clear_route_continuity()
        self._clear_controller_replan()
        if self.coordinator is not None:
            self.coordinator.release(self.generation)
        if was_active:
            try:
                if not notify_planner:
                    pass
                elif self.stop_client.service_is_ready():
                    self.pending_stop = self.stop_client.call_async(self.request_type())
                    self.stop_deadline = time.monotonic() + 30.0
                else:
                    self.warn(
                        "MGG stop service unavailable; navigation stopped locally"
                    )
            except Exception as exc:
                self.warn(f"stop request failed; navigation stopped locally: {exc}")
            if cancel_navigation:
                self.bridge.cancel_goal()
                self.bridge.drive(0.0, 0.0)
        self.zone_restart = None
        if (was_active or awaited) and status in ("locally_exhausted", "blocked"):
            # Snapshotted inside the transition: a later stop or start (an
            # operator takeover) moves the session generation, a later goal
            # the bridge's, and any operator command at all the operator
            # generation (session.note_operator_generation).
            return (
                status,
                self.generation,
                self.bridge._goal_generation,
                self._operator_generation(),
            )
        return None

    def _operator_generation(self):
        """The bridge's operator-command count (session.note_operator_generation);
        0 for a bridge no operator command has reached."""
        return getattr(self.bridge, "operator_generation", 0)

    def _schedule_zone_restart(
        self, status, ended_generation, goal_generation, operator_generation
    ):
        """Explore again when the robot's own zone it ended beside expires.

        drone-r3 robot_1 (M:1962): stopped 2.1 m from its own tilt-trip zone
        and facing it, MGG's grid kept 3 vertices and the session ended
        locally exhausted; the zone expired 7 min later and nothing
        re-planned. Supervisor ruling: a ground robot whose session ends
        locally exhausted or blocked within reach of one of its own zones in
        force (a trip zone or a wedge exclusion) starts exploring again
        ZONE_EXPIRY_RESTART_MARGIN_S after the first of them expires, once,
        unless anything else (an operator command, a goal, a start or stop)
        happens first.

        ``ended_generation``, ``goal_generation`` and ``operator_generation``
        are the session, goal and operator-command generations this end left
        behind. The restart is published, under the goal lock operator
        commands take, only while all three are still current, and starts
        only while the goal and operator generations still are: any operator
        command (set_mode and a refused Explore included) landing while the
        expiries are read or before the expiry cancels it (ground-escape
        re-reviews), never becomes its owner.
        """
        if getattr(self.bridge, "robot_type", None) in AERIAL_ROBOT_TYPES:
            return
        here = self._robot_xy()
        if here is None:
            return
        expiries = []
        for source, name in (
            (self.terrain_exclusions, "own_zone_expiries"),
            (getattr(self, "scouting_exclusions", None), "expiries_near"),
        ):
            read = getattr(source, name, None)
            try:
                values = [float(v) for v in read(*here)] if callable(read) else []
            except (TypeError, ValueError):
                continue
            expiries.extend(v for v in values if math.isfinite(v) and v > 0.0)
        if not expiries:
            return
        delay = min(expiries) + ZONE_EXPIRY_RESTART_MARGIN_S
        with self.bridge._goal_lock:
            if (
                self.active
                or self.generation != ended_generation
                or self.bridge._goal_generation != goal_generation
                or self._operator_generation() != operator_generation
            ):
                return  # Something else has the robot now.
            # On the trip zones' own clock (seen simulated seconds); a wedge
            # exclusion's monotonic seconds then restart no earlier than due.
            self.zone_restart = (
                self.terrain_exclusions.now() + delay,
                goal_generation,
                operator_generation,
            )
            self.bridge.node.get_logger().info(
                f"[{self.bridge.id}] exploration: {status} within reach of its "
                f"own no-go zone; exploring again when it expires, in {delay:.0f} s"
            )

    def _zone_restart_tick(self, now):
        """Start the restart _schedule_zone_restart scheduled, when due."""
        restart = getattr(self, "zone_restart", None)
        if restart is None or self.active:
            return
        due, generation, operator_generation = restart
        if (
            generation != self.bridge._goal_generation
            or operator_generation != self._operator_generation()
        ):
            self.zone_restart = None  # Something else has the robot now.
            return
        if self.terrain_exclusions.now() < due or any(
            future is not None and not future.done()
            for future in (self.pending, self.pending_stop)
        ):
            return
        # An operator Stop or goal (dispatched under the goal lock) may have
        # landed since the check above: revalidate the restart and start in
        # one goal-lock critical section, so start() never cancels it.
        with self.bridge._goal_lock:
            if (
                self.zone_restart is not restart
                or self.active
                or generation != self.bridge._goal_generation
                or operator_generation != self._operator_generation()
            ):
                return
            self.zone_restart = None
            self.bridge.node.get_logger().info(
                f"[{self.bridge.id}] exploration: its own no-go zone expired; "
                "exploring again"
            )
            self.start()

    def pause_for_teleop(self):
        """Stop the controller, not the exploration session or its reservation."""
        with self.bridge._goal_lock:
            if not self.active or getattr(self, "teleop_paused", False):
                return
            self.teleop_paused = True
            self._clear_route_continuity()
            self._plan_request_epoch = getattr(self, "_plan_request_epoch", 0) + 1
            self._teleop_paused_at = time.monotonic()
            self._teleop_last_packet_at = self._teleop_paused_at
            self.status = "paused_teleop"
            self.reason = "exploration paused (teleop)"
            stop_retreat = getattr(self.bridge, "stop_tilt_retreat", None)
            if callable(stop_retreat):
                stop_retreat(
                    {self.bridge._goal_generation}, "exploration paused (teleop)"
                )
            self.bridge.cancel_goal()
            self._finish_goal_event("exploration paused (teleop)")
            self._teleop_goal_generation = self.bridge._goal_generation
            self._teleop_operator_generation = self._operator_generation()
            self.executing_plan = None
            self.executing_goal_generation = None
            self.completed_goal_generation = None
            self.pending_plan = None
            self.pending_authority_replan = None
            self._plan_wait_since = None
            self.replan_requested_generation = -1
            self.replan_requested_recovery = False
            # Quiesce PCI publication without ending our session/reservations.
            # PCI's generation fence prevents a pre-nudge path arriving later.
            try:
                if not self.stop_client.service_is_ready():
                    raise RuntimeError("MGG stop service unavailable")
                self.pending_stop = self.stop_client.call_async(self.request_type())
                self.stop_deadline = time.monotonic() + 30.0
            except Exception as exc:
                self.warn(f"cannot pause planner: {exc}")
                self._stop_without_motion(status="blocked")

    def note_teleop_packet(self):
        if getattr(self, "teleop_paused", False):
            self._teleop_last_packet_at = time.monotonic()
            self._teleop_goal_generation = self.bridge._goal_generation
            self._teleop_operator_generation = self._operator_generation()

    def _tick_teleop_pause(self, now):
        with self.bridge._goal_lock:
            if not self.active or not getattr(self, "teleop_paused", False):
                return
            if self.coordinator is not None:
                self.coordinator.tick()
            if self.pending_stop is not None:
                if not self.pending_stop.done():
                    if now >= self.stop_deadline:
                        self.warn("timed out pausing MGG")
                        self._stop_without_motion(status="blocked")
                    return
                try:
                    stopped = self.pending_stop.result().success is True
                except Exception:
                    stopped = False
                self.pending_stop = None
                if not stopped:
                    self.warn("MGG refused teleop pause")
                    self._stop_without_motion(status="blocked")
                    return
            # Planner callbacks clear completed requests but cannot end a pause.
            if self.pending is not None:
                if now < self.deadline:
                    return
                pending, self.pending = self.pending, None
                pending.cancel()
            teleop = getattr(self.bridge, "_teleop_in_progress", None)
            if callable(teleop) and teleop() is True:
                return
            if now - self._teleop_last_packet_at < getattr(
                self, "teleop_resume_quiet_s", 3.0
            ):
                return
            # A deadman drive(0) can advance goal generation without a new
            # operator command. Permit that idle transition, never a new goal.
            if self._operator_generation() != self._teleop_operator_generation or (
                self.bridge._goal_generation != self._teleop_goal_generation
                and self.bridge.nav_status not in ("idle", "cancelled")
            ):
                self._stop_without_motion(status="stopped")
                return
            refusal = getattr(self.bridge, "exploration_refusal", None)
            reason = refusal() if callable(refusal) else None
            if isinstance(reason, str):
                self.warn(f"cannot resume exploration after teleop: {reason}")
                self._stop_without_motion(status="blocked")
                return
            paused_for = now - self._teleop_paused_at
            self.teleop_paused = False
            self.status = "waiting"
            self.reason = "Teleop ended; requesting a fresh exploration plan"
            self.started_ns = self.bridge.node.get_clock().now().nanoseconds
            self.last_path_revision_ns = 0
            self.first_path_deadline = now + FIRST_PATH_WAIT_S
            if self.controller_replan_generation == self.generation:
                self.controller_goal_generation = self.bridge._goal_generation
                self.controller_replan_deadline += paused_for
                self.controller_replan_due = math.inf
                self.awaiting_replan_path = True
            # An explicit fresh plan, not a failed-movement recovery attempt.
            self._request_replan(self.generation, restart=True)

    def tick(self):
        if getattr(self, "teleop_paused", False):
            self._tick_teleop_pause(time.monotonic())
            return
        # A planner restart can orphan a DDS request forever. Retire expired
        # futures even after Stop, so a later operator start can recover.
        now = time.monotonic()
        self.terrain_exclusions.tick()
        self._completed_goal_superseded()
        self._check_controller_result(now)
        self._continuity_fence_tick(now)
        self._scouting_exclusions_tick()
        self._plan_wait_watchdog(now)
        first_path_deadline = getattr(self, "first_path_deadline", None)
        if (
            self.active
            and self.last_path_revision_ns == 0
            and self.pending_plan is None
            and self.executing_plan is None
            and self.controller_replan_generation != self.generation
            and getattr(self, "pad_retry_pause_until", None) is None
            and first_path_deadline is not None
            and now >= first_path_deadline
        ):
            reason = "Timed out waiting for the first path from MGG"
            self.warn(reason)
            self.stop(status="blocked", end=("blocked", reason, False))
        # Initial exploration can start inside a pad without ever executing a
        # controller path. Give that no-path wait the same recovery watchdog.
        if (
            self.active
            and self.executing_plan is None
            and self.controller_replan_generation != self.generation
            and self.terrain_exclusions.robot_inside_pad() is True
            and isinstance(self.reason, str)
            and NO_PATH_REASON.search(self.reason)
        ):
            self.controller_replan_generation = self.generation
            self.controller_goal_generation = self.bridge._goal_generation
            self.controller_replan_deadline = now + self.controller_replan_deadline_s
            self.controller_replan_due = math.inf
            self.awaiting_replan_path = True
        self._drive_controller_replan(now)
        if self.executing_plan is not None:
            pose = self._robot_pose(self.executing_plan[0])
            self._log_timing(self.timing.observe(pose))
        self._observe_recovery_progress()
        if self.coordinator is not None:
            self.coordinator.tick()
            # The executing route's reservation given up for its continuation
            # is not claimed again (one claim at a time): that route ends as
            # it was going, its claim proposed anew would read as lost.
            candidate = (
                None if self.executing_released else self.executing_plan
            ) or self.pending_plan
            if self.continuation is not None:
                self._reserve_continuation()
            elif self.active and candidate is not None:
                plan, generation = candidate
                decision = self.coordinator.reserve(plan, generation)
                if decision == "pending" and self.pending_plan == candidate:
                    self._wake_at_reservation_settle()
                if decision == "granted" and self.pending_plan == candidate:
                    self.pending_plan = None
                    if self.pending_authority_replan is candidate:
                        # The robot may have advanced before this executing
                        # path lost authority. Use the retained plan only to
                        # finish the reservation decision, then replan from
                        # the current pose so Nav2 never receives a stale,
                        # fully-pruned path.
                        self.pending_authority_replan = None
                        self.coordinator.release(generation)
                        self._request_replan(
                            generation,
                            recovery=(self.controller_replan_generation == generation),
                        )
                    else:
                        self._execute(plan, generation)
                elif decision == "rejected" and self.pending_plan == candidate:
                    self.pending_plan = None
                    self.pending_authority_replan = None
                    self._finish_event_timing("reservation rejected")
                    self.status = "waiting"
                    self.reason = getattr(
                        self.coordinator,
                        "last_decision_reason",
                        "Waiting for another exploration route",
                    )
                    self.coordinator.release(generation)
                    self._request_replan(
                        generation,
                        recovery=self.controller_replan_generation == generation,
                    )
                elif decision != "granted" and self.executing_plan == candidate:
                    reason = getattr(self.coordinator, "last_decision_reason", decision)
                    held = self.timing.since_grant()
                    if held is not None:
                        # How soon after its grant a reservation is lost says
                        # whether the settle interval is long enough.
                        reason = f"{reason}, {held:.2f} s after its grant"
                    self.warn(f"peer reservation lost ({reason}); stopping path")
                    owner = self.executing_goal_generation
                    cancel_if_current = getattr(
                        self.bridge, "cancel_goal_if_current", None
                    )
                    cancelled_generation = (
                        cancel_if_current(owner)
                        if callable(cancel_if_current) and type(owner) is int
                        else None
                    )
                    if cancelled_generation is None:
                        self.warn(
                            "controller goal ownership changed during peer "
                            "authority loss"
                        )
                        self._stop_without_motion(status="stopped")
                        return
                    # A non-recovery path has no controller recovery owner.
                    # Retain the generation created by this cancellation so a
                    # later reservation grant cannot overwrite an operator
                    # command issued while peer authority was pending.
                    self._finish_goal_event("peer reservation lost")
                    self.completed_goal_generation = cancelled_generation
                    self.executing_plan = None
                    self.executing_goal_generation = None
                    self._end_lookahead()
                    self.status = "waiting"
                    recovering = self.controller_replan_generation == generation
                    if recovering:
                        # This replacement already survived planning and began
                        # physical execution. Losing its peer authority starts
                        # a distinct bounded wait; an expired planner deadline
                        # from the preceding controller failure must not retire
                        # it on the next tick. Cancellation changes controller
                        # ownership, while the physical-attempt count remains.
                        self.controller_goal_generation = cancelled_generation
                        self.controller_replan_deadline = (
                            now + self.controller_replan_deadline_s
                        )
                        self.controller_replan_due = math.inf
                        self.awaiting_replan_path = True
                    if decision == "pending":
                        self.pending_plan = candidate
                        self.pending_authority_replan = candidate
                    else:
                        self.coordinator.release(generation)
                        self._request_replan(generation, recovery=recovering)
        self._lookahead_tick(early=self.pending_invalidation is not None)
        if self.pending is not None and now > self.deadline:
            future, self.pending = self.pending, None
            request_kind, self.pending_kind = self.pending_kind or "start", None
            recovery, self.pending_recovery = self.pending_recovery, False
            if request_kind == "lookahead":
                if self.active and self.lookahead is not None:
                    self._fence_lookahead()
                self.replan_client.remove_pending_request(future)
                future.cancel()
            elif self.active:
                self.warn(f"MGG {request_kind} timed out")
                timeout_status = (
                    "blocked" if request_kind == "replan" or recovery else "stopped"
                )
                if (
                    request_kind == "replan" or recovery
                ) and self.executing_plan is None:
                    self._stop_without_motion(status=timeout_status)
                else:
                    self.stop(status=timeout_status)
            if request_kind != "lookahead":
                client = (
                    self.replan_client
                    if request_kind == "replan"
                    else self.start_client
                )
                client.remove_pending_request(future)
                future.cancel()
        if self.pending_stop is not None and now > self.stop_deadline:
            future, self.pending_stop = self.pending_stop, None
            self.stop_client.remove_pending_request(future)
            future.cancel()
        self._zone_restart_tick(now)

    def _scouting_exclusions_tick(self):
        if getattr(self, "teleop_paused", False):
            return
        """Bypass PCI's no-path backoff when this robot's failed-site set changes.

        Polled with the exploration tick (0.2 s), not called under the
        exclusion producer's lock. A set change never resumes a stopped
        session or replaces a controller-owned path.
        """
        if getattr(self.bridge, "robot_type", None) not in ("drone", "iridia_drone"):
            return
        exclusions = vars(self.bridge).get("_scouting_exclusions")
        if exclusions is None:
            return
        revision, until = exclusions.replan_state()
        changed = revision != getattr(self, "_scouting_revision", None)
        self._scouting_revision = revision
        if not self.active or self.executing_plan is not None:
            return
        recovering = self.controller_replan_generation == self.generation
        if recovering:
            self.controller_replan_deadline = max(
                self.controller_replan_deadline, until
            )
        elif getattr(self, "first_path_deadline", None) is not None:
            self.first_path_deadline = max(self.first_path_deadline, until)
        if not changed:
            return
        self.bridge.node.get_logger().info(
            f"[{self.bridge.id}] scouting exclusions revision {revision}: "
            f"requesting replacement now, recovery deadline {until:.3f}"
        )
        if recovering:
            self.awaiting_replan_path = False
            self.controller_replan_due = time.monotonic()
            self.controller_replan_uncounted = False
            self._drive_controller_replan(time.monotonic())
        elif getattr(self, "pad_retry_pause_until", None) is None:
            self._request_replan(self.generation)

    def _check_controller_result(self, now):
        if getattr(self, "teleop_paused", False):
            return
        if not self.active or self.executing_plan is None:
            return
        session_generation = self.executing_plan[1]
        goal_generation = self.executing_goal_generation
        if session_generation != self.generation:
            return
        if (
            type(goal_generation) is not int
            or goal_generation != self.bridge._goal_generation
        ):
            self.warn("controller goal ownership changed; stopping MGG session")
            self._stop_without_motion(status="stopped")
            return
        nav_status = self.bridge.nav_status
        if nav_status in ("succeeded", "failed"):
            self._finish_event_timing(f"controller {nav_status}")
            self._end_lookahead()
            if self._planner_ended_during_route(goal_generation):
                return
        if nav_status == "succeeded":
            self.executing_plan = None
            self.executing_goal_generation = None
            self.completed_goal_generation = goal_generation
            self._clear_controller_replan()
            if self.coordinator is not None:
                self.coordinator.release(self.generation)
            # PCI's external-execution mode leaves arrival to FollowPath. A
            # waypoint proximity check must never replace an unfinished path.
            self.status = "waiting"
            self._request_replan(self.generation)
            return
        if nav_status != "failed":
            return
        failure_reason = getattr(self.bridge, "_nav_failure_reason", None)
        tilted = isinstance(failure_reason, str) and "tilt" in failure_reason.lower()
        quiet_generation = getattr(self.bridge, "_nav_quiet_unknown_generation", None)
        quiet_for_goal = getattr(self.bridge, "_nav_quiet_unknown", False) is True and (
            type(quiet_generation) is not int or quiet_generation == goal_generation
        )
        # The bridge stopped this route for a peer robot: a recoverable wait.
        yielding = is_peer_stop(failure_reason) and not quiet_for_goal
        refused = is_unflown_route_refusal(failure_reason)
        if not (
            refused
            or is_physical_no_progress_failure(failure_reason)
            or (
                is_recoverable_controller_failure(failure_reason) and not quiet_for_goal
            )
            or yielding
        ):
            detail = (
                str(failure_reason).strip()
                if isinstance(failure_reason, str) and failure_reason.strip()
                else "reason unavailable"
            )
            if tilted:
                # The tilt guard's terminal limit: the worst spots, recorded
                # before the session stops. Run 9's robot_2 re-tripped 1.1 m
                # from an unrecorded terminal trip 103 s later.
                self._record_trip()
            self.warn(f"controller failed without no-progress evidence: {detail}")
            # The controller is already terminal. Retain its exact failure
            # reason in robot telemetry while stopping the planner session.
            self._stop_without_motion(status="blocked")
            return
        if tilted:
            self._record_trip()
        elif not yielding and is_physical_no_progress_failure(failure_reason):
            self._remember_wedge(now)
        self.executing_plan = None
        self.executing_goal_generation = None
        if self.coordinator is not None:
            self.coordinator.release(self.generation)
        if self.controller_replan_generation != self.generation:
            self.controller_replan_generation = self.generation
            self.controller_goal_generation = goal_generation
            self.controller_replan_attempts = 0
            self.consecutive_peer_stops = 0
            self.peer_stops_since_success = 0
            self.peer_priority_waited_s = 0.0
        self.controller_replan_peer_stop = yielding
        # This deadline bounds production of the next replacement path. Time
        # spent physically attempting the current path does not consume the
        # next recovery window.
        self.controller_replan_deadline = now + self.controller_replan_deadline_s
        hold = self.controller_replan_backoff_s
        if yielding:
            hold = max(
                hold,
                peer_yield_hold_s(
                    self.bridge.id,
                    yielded_peer(failure_reason),
                    self.peer_yield_hold_s,
                ),
            )
        # Waiting for a higher-id peer to depart first is not a failure,
        # within its own cap, which is charged the wait actually held. A wait
        # of nothing (no hold, no backoff) is an ordinary counted peer stop.
        waiting_turn = (
            yielding
            and is_priority_wait(failure_reason)
            and hold > 0.0
            and self.peer_priority_waited_s < self.peer_priority_wait_max_s
        )
        # Every other peer stop counts against the peer-stop bound only.
        peer_stop = yielding and not waiting_turn
        if peer_stop and self.consecutive_peer_stops >= self.peer_yield_max_consecutive:
            self.warn(
                f"controller recovery blocked after "
                f"{self.consecutive_peer_stops + 1} peer stops without progress; "
                f"exploration is blocked: {failure_reason}"
            )
            self._stop_without_motion(status="blocked")
            return
        if peer_stop and self.peer_stops_since_success >= self.peer_yield_max_total:
            self.warn(
                f"controller recovery blocked after "
                f"{self.peer_stops_since_success + 1} peer stops since the last "
                f"goal success; exploration is blocked: {failure_reason}"
            )
            self._stop_without_motion(status="blocked")
            return
        if refused and self.unflown_refusals >= self.unflown_refusal_max:
            self.warn(
                f"controller recovery blocked after {self.unflown_refusals + 1} "
                f"routes refused before flight; exploration is blocked: "
                f"{failure_reason}"
            )
            self._stop_without_motion(status="blocked")
            return
        if (
            not yielding
            and not refused
            and self.controller_replan_attempts >= self.controller_replan_max_attempts
        ):
            self.warn(
                f"controller recovery exhausted after "
                f"{self.controller_replan_attempts + 1} failed movement attempts; "
                f"exploration is blocked: {failure_reason}"
            )
            self._stop_without_motion(status="blocked")
            return
        if yielding or refused:
            self.controller_replan_uncounted = True
        if refused:
            self.unflown_refusals += 1
            self.warn(
                f"{failure_reason}; requesting a fresh MGG plan, refused route "
                f"{self.unflown_refusals} of {self.unflown_refusal_max} "
                "(not a movement attempt)"
            )
        elif waiting_turn:
            self.peer_priority_waited_s += hold
            self.warn(
                f"{failure_reason}; holding {hold:.1f} s before a fresh MGG "
                "plan, not counted against the movement budget "
                f"({self.peer_priority_waited_s:.1f} of "
                f"{self.peer_priority_wait_max_s:.0f} s of waiting)"
            )
        elif peer_stop:
            if not self.consecutive_peer_stops:
                # The streak starts here; so does its progress.
                self._restart_recovery_progress()
            self.consecutive_peer_stops += 1
            self.peer_stops_since_success += 1
            self.warn(
                f"{failure_reason}; holding {hold:.1f} s before a fresh MGG plan, "
                f"peer stop {self.consecutive_peer_stops} of "
                f"{self.peer_yield_max_consecutive} (not a movement attempt)"
            )
        else:
            self.warn(
                f"controller failed; requesting a fresh MGG plan: {failure_reason}"
            )
        self.status = "waiting"
        self.awaiting_replan_path = False
        self.controller_replan_due = now + hold
        self.wake(hold)

    def _schedule_ground_replan(self, now, reason):
        """A refused segment or stalled planner consumes the movement budget."""
        if self.controller_replan_generation != self.generation:
            if getattr(self, "_plan_wait_goal", None) != self.bridge._goal_generation:
                self._stop_without_motion(status="stopped")
                return False
            self.controller_replan_generation = self.generation
            self.controller_goal_generation = self.bridge._goal_generation
            self.controller_replan_attempts = 0
        if self.controller_goal_generation != self.bridge._goal_generation:
            self._stop_without_motion(status="stopped")
            return False
        if self.controller_replan_attempts >= self.controller_replan_max_attempts:
            self.warn(
                f"controller recovery exhausted after "
                f"{self.controller_replan_attempts + 1} failed movement attempts; "
                f"exploration is blocked: {reason}"
            )
            self._stop_without_motion(status="blocked")
            return False
        self.warn(reason)
        self.pending_plan = None
        self.pending_authority_replan = None
        if self.coordinator is not None:
            self.coordinator.release(self.generation)
        self.controller_replan_uncounted = False
        self.controller_replan_peer_stop = False
        self.controller_replan_deadline = now + self.controller_replan_deadline_s
        self.controller_replan_due = now + self.controller_replan_backoff_s
        self.awaiting_replan_path = False
        self.status = "waiting"
        self._plan_wait_since = None
        self.wake(self.controller_replan_backoff_s)
        return True

    def _start_plan_wait(self, now):
        self._plan_wait_since = now
        self._plan_wait_xy = self._robot_xy()
        self._plan_wait_goal = self.bridge._goal_generation

    def _plan_wait_watchdog(self, now):
        if getattr(self, "teleop_paused", False):
            return
        if (
            not self.active
            or self.executing_plan is not None
            or self.pending_plan is not None
            or getattr(self.bridge, "robot_type", None) in AERIAL_ROBOT_TYPES
        ):
            return
        since = getattr(self, "_plan_wait_since", None)
        if since is not None and self._plan_wait_goal != self.bridge._goal_generation:
            self._stop_without_motion(status="stopped")
            return
        here = self._robot_xy()
        previous = getattr(self, "_plan_wait_xy", None)
        if since is None or here is None:
            return
        if previous is None or math.dist(here, previous) > 0.1:
            self._plan_wait_since, self._plan_wait_xy = now, here
            return
        if now - since >= 60.0:
            self._recover_blocked_planner(now)

    def _recover_blocked_planner(self, now):
        with self.bridge._goal_lock:
            pose = self._robot_pose(PlannerPath(self.frame, 0, ()))
            here = _planar_xy(pose)
            if (
                not self.active
                or self.executing_plan is not None
                or self.pending_plan is not None
                or getattr(self.bridge, "robot_type", None) in AERIAL_ROBOT_TYPES
                or getattr(self, "_plan_wait_since", None) is None
                or getattr(self, "_plan_wait_goal", None)
                != self.bridge._goal_generation
                or here is None
                or getattr(self, "_plan_wait_xy", None) is None
                or math.dist(here, self._plan_wait_xy) > 0.1
                or self._tilt_retreat_status() == "active"
            ):
                return
            reason = "Planner blocked at the current frontier; recovery requested"
            # Alert even when the movement budget refuses another recovery.
            self.bridge.nav_status = "failed"
            self.bridge._nav_failure_reason = reason
            if not self._schedule_ground_replan(now, reason):
                return
            exclusions = getattr(self, "scouting_exclusions", None)
            centre = wedge_exclusion_centre(pose)
            if exclusions is not None and centre is not None:
                exclusions.record_failed_site(
                    centre,
                    WEDGE_EXCLUSION_REACH_M,
                    self.frame,
                    WEDGE_EXCLUSION_TTL_S,
                    limit=WEDGE_EXCLUSION_MAX,
                )
            # Uses the existing bounded straight track/tilt retreat, with all its
            # terrain/ownership guards. A missing safe track never invents motion.
            self._begin_zone_escape()

    def _drive_controller_replan(self, now):
        if getattr(self, "teleop_paused", False):
            return
        if (
            not self.active
            or self.controller_replan_generation != self.generation
            or self.executing_plan is not None
        ):
            return
        pause = getattr(self, "pad_retry_pause_until", None)
        if (
            self.terrain_exclusions.robot_inside_pad() is True or pause is not None
        ) and self.controller_goal_generation != self.bridge._goal_generation:
            self._stop_without_motion(status="stopped")
            return
        if pause is not None:
            # Consume an acknowledgement promptly, before the normal service
            # watchdog retires it during a 40/60-second pause.
            if self.pending_stop is not None and self.pending_stop.done():
                try:
                    self.pad_retry_stop_acknowledged = (
                        self.pending_stop.result().success is True
                    )
                except Exception:
                    self.pad_retry_stop_acknowledged = False
                self.pending_stop = None
            if now < pause or self.pending_stop is not None:
                return
            if not self.pad_retry_stop_acknowledged:
                self.warn("MGG pad retry pause was not acknowledged")
                self._stop_without_motion(status="blocked")
                return
            self.pad_retry_pause_until = None
            self.started_ns = self.bridge.node.get_clock().now().nanoseconds
            self.controller_replan_deadline = now + self.controller_replan_deadline_s
            self.deadline = now + 30.0
            self.pending = self._send_plan_request(self.start_client)
            self.pending_kind, self.pending_recovery = "start", True
            generation = self.generation
            self.pending.add_done_callback(
                lambda future: self.started(future, generation, "start", True)
            )
            return
        retreat = self._tilt_retreat_status()
        if retreat == "active":
            # The bridge is backing the robot out along its own track
            # (adapters/tilt_retreat.py). The replacement is planned from
            # where that ends, in a fresh window, as one counted attempt.
            self.controller_replan_deadline = now + self.controller_replan_deadline_s
            self.controller_replan_due = max(
                self.controller_replan_due, now + self.controller_replan_backoff_s
            )
            return
        if retreat == "terminal":
            detail = getattr(self.bridge, "_nav_failure_reason", None)
            self.warn(f"tilt retreat reached the terminal tilt: {detail}")
            self._stop_without_motion(status="blocked")
            return
        if now >= self.controller_replan_deadline and self._retrying_without_path():
            if not self.controller_replan_peer_stop and self._begin_zone_escape():
                # The bridge backs the robot out of its own zone along its
                # own track (drone-r3 robot_0); MGG's retry plans from where
                # that ends, in a fresh window.
                self.controller_replan_deadline = (
                    now + self.controller_replan_deadline_s
                )
                return
            # Run 9 (robot_0, 11:21): standing inside a tilt-trip zone on a
            # slope, MGG found no path and PCI retried after 1, 4 and 8 s;
            # this deadline stopped the session in between. So the recovery
            # waits for MGG's retry in fresh windows; an operator command
            # still ends it below. MGG never says "blocked" there (run 13:
            # 214 and 527 s), so at most no_go_retry_max_windows of them.
            context = (
                "after a peer stop"
                if self.controller_replan_peer_stop
                else "inside a no-go zone"
            )
            if self.no_go_retry_windows >= self.no_go_retry_max_windows:
                if self.terrain_exclusions.robot_inside_pad() is True:
                    self.pad_retry_batches = min(
                        getattr(self, "pad_retry_batches", 0) + 1, 4
                    )
                    hold = min(60.0, 10.0 * 2 ** (self.pad_retry_batches - 1))
                    self.pad_retry_pause_until = now + hold
                    self.pad_retry_stop_acknowledged = False
                    self.no_go_retry_windows = 0
                    self.warn(
                        f"{self.bridge.id} is inside the drone pad zone and has no way out yet; retrying after {hold:g} s"
                    )
                    self.pending_stop = self.stop_client.call_async(self.request_type())
                    self.stop_deadline = now + 30.0
                    self.wake(hold)
                    return
                self.warn(
                    f"controller recovery blocked: no replacement path {context} "
                    f"after {self.no_go_retry_windows} planner "
                    f"retries ({self.no_go_retry_windows + 1} windows of "
                    f"{self.controller_replan_deadline_s:.0f} s); exploration "
                    "is blocked"
                )
                self._stop_without_motion(status="blocked")
                return
            self.no_go_retry_windows += 1
            self.controller_replan_deadline = now + self.controller_replan_deadline_s
            self.bridge.node.get_logger().info(
                f"[{self.bridge.id}] exploration: no replacement path {context}; "
                "waiting for the planner's retry "
                f"({self.no_go_retry_windows} of {self.no_go_retry_max_windows})"
            )
        if now >= self.controller_replan_deadline:
            self.warn("controller recovery timed out waiting for a replacement path")
            # The failed/cancelled controller path no longer owns motion here.
            # Retire recovery state without risking cancellation of a newer
            # operator goal that raced this watchdog tick.
            self._stop_without_motion(status="blocked")
            return
        if self.controller_goal_generation != self.bridge._goal_generation:
            self.warn("controller goal ownership changed during recovery")
            self._stop_without_motion(status="stopped")
            return
        if self.awaiting_replan_path or now < self.controller_replan_due:
            return
        if self.controller_replan_uncounted:
            self.controller_replan_uncounted = False
        else:
            self.controller_replan_attempts += 1
        self.controller_replan_due = math.inf
        self._request_replan(self.generation, recovery=True)

    def _robot_xy(self):
        """The robot's XY in the planning frame, or None."""
        read = getattr(self.bridge, "_route_progress_pose", None)
        try:
            return _planar_xy(read(self.frame)) if callable(read) else None
        except Exception:
            return None

    def _restart_recovery_progress(self):
        """Measure recovery progress from zero."""
        self.recovery_progress_xy = (0.0, 0.0)
        self.recovery_stint_start = self.recovery_stint_last = None

    def _begin_recovery_stint(self):
        """A recovery replacement path starts executing where the robot is."""
        self._end_recovery_stint()
        self.recovery_stint_start = self.recovery_stint_last = self._robot_xy()

    def _end_recovery_stint(self):
        """Add the stint's displacement, first to last executing sample."""
        start, last = self.recovery_stint_start, self.recovery_stint_last
        if start is not None and last is not None:
            x, y = self.recovery_progress_xy
            self.recovery_progress_xy = (
                x + last[0] - start[0],
                y + last[1] - start[1],
            )
        self.recovery_stint_start = self.recovery_stint_last = None

    def _observe_recovery_progress(self):
        """Reset the consecutive peer stops once replacement paths have
        carried the robot RECOVERY_PROGRESS_M since its peer-stop streak began.

        Progress is executed motion only: the sum, over each stint of ticks
        with a recovery replacement path executing, of the pose at its last
        sample less the pose at its start. Displacement between stints
        (holds, tilt retreats, waiting for a path, a pose that jumps while
        the robot stands) never counts.
        """
        if not (
            self.active
            and self.controller_replan_generation == self.generation
            and self.executing_plan is not None
            and self.executing_plan[1] == self.generation
        ):
            self._end_recovery_stint()
            return
        here = self._robot_xy()
        if here is None:
            return
        if self.recovery_stint_start is None:
            self.recovery_stint_start = here
        self.recovery_stint_last = here
        if not self.consecutive_peer_stops:
            return
        x, y = self.recovery_progress_xy
        driven = math.hypot(
            x + here[0] - self.recovery_stint_start[0],
            y + here[1] - self.recovery_stint_start[1],
        )
        if driven < RECOVERY_PROGRESS_M:
            return
        self.bridge.node.get_logger().info(
            f"[{self.bridge.id}] exploration: recovery progress, {driven:.1f} m "
            "driven on replacement paths since the peer stops began; resetting "
            f"{self.consecutive_peer_stops} peer stop(s), movement attempts "
            "unchanged"
        )
        self.consecutive_peer_stops = 0
        self._restart_recovery_progress()
        self.recovery_stint_start = self.recovery_stint_last = here

    def _remember_wedge(self, now):
        """A level physical no-progress failure of a ground robot; the
        second at one site excludes it from this robot's own exploration
        (adapters/wedge_sites.py, drone-r3 robot_2)."""
        exclusions = getattr(self, "scouting_exclusions", None)
        if (
            exclusions is None
            or getattr(self.bridge, "robot_type", None) in AERIAL_ROBOT_TYPES
        ):
            return
        read = getattr(self.bridge, "_route_progress_pose", None)
        try:
            pose = read(self.frame) if callable(read) else None
        except Exception:
            pose = None
        here = _planar_xy(pose)
        if here is None:
            return
        sites = getattr(self, "wedge_sites", None)
        if sites is None:
            sites = self.wedge_sites = WedgeSites()
        if not sites.failed(now, *here):
            return
        centre = wedge_exclusion_centre(pose)
        if centre is None:
            return
        if (
            exclusions.record_failed_site(
                centre,
                WEDGE_EXCLUSION_REACH_M,
                self.frame,
                WEDGE_EXCLUSION_TTL_S,
                limit=WEDGE_EXCLUSION_MAX,
            )
            is True
        ):
            self.bridge.node.get_logger().warning(
                f"[{self.bridge.id}] exploration: wedged twice at "
                f"({here[0]:.2f}, {here[1]:.2f}); its exploration avoids "
                f"({centre[0]:.2f}, {centre[1]:.2f}) within "
                f"{WEDGE_EXCLUSION_REACH_M:.1f} m for "
                f"{WEDGE_EXCLUSION_TTL_S:.0f} s"
            )

    def _record_trip(self):
        """Record the terrain trip, unless the bridge already has.

        The simulation bridge records every goal's trip itself, from the
        pose captured at the failure, before a tilt retreat moves the robot.
        """
        if getattr(self.bridge, "records_tilt_trips", False) is True:
            return
        self.terrain_exclusions.record_trip()

    def recovery_remaining(self, goal_generation):
        """Whether this session owns ``goal_generation`` and can replan it.

        None when it does not own that controller goal; otherwise whether a
        failure now would still get a replacement path (the bridge asks this
        before it starts a tilt retreat).
        """
        if (
            not self.active
            or self.executing_plan is None
            or self.executing_plan[1] != self.generation
            or self.executing_goal_generation != goal_generation
        ):
            return None
        attempts = (
            self.controller_replan_attempts
            if self.controller_replan_generation == self.generation
            else 0
        )
        return attempts < self.controller_replan_max_attempts

    def _tilt_retreat_status(self):
        """The bridge's tilt retreat for the failed controller goal, if any."""
        read = getattr(self.bridge, "tilt_retreat_status", None)
        status = read(self.controller_goal_generation) if callable(read) else None
        return status if isinstance(status, str) else None

    @property
    def pad_retrying(self):
        return (
            self.active
            and getattr(self, "pad_retry_batches", 0) > 0
            and self.terrain_exclusions.robot_inside_pad() is True
        )

    def _retrying_without_path(self):
        """MGG retries no path after a peer stop or inside a no-go zone
        (a terrain zone, a pad, or one of this robot's wedge exclusions)."""
        return bool(
            self.awaiting_replan_path
            and self.status == "waiting"
            and isinstance(self.reason, str)
            and (NO_PATH_REASON.search(self.reason) or self.pad_retrying)
            and (
                self.controller_replan_peer_stop
                or self.terrain_exclusions.robot_inside_zone() is True
                or self._inside_own_exclusion()
            )
        )

    def _inside_own_exclusion(self):
        """Whether the robot stands inside one of its own wedge exclusions."""
        live = getattr(getattr(self, "scouting_exclusions", None), "live_sites", None)
        here = self._robot_xy()
        if not callable(live) or here is None:
            return False
        try:
            return any(
                math.dist(here, (float(d[0]), float(d[1]))) <= float(d[3])
                for d in live()
            )
        except (IndexError, TypeError, ValueError):
            return False

    def _begin_zone_escape(self):
        """Ask the bridge to back the robot out of its own zone (outward
        only, along its own track); True when that started."""
        begin = getattr(self.bridge, "begin_zone_escape", None)
        generation = self.controller_goal_generation
        if (
            not callable(begin)
            or type(generation) is not int
            or generation != self.bridge._goal_generation
        ):
            return False
        return begin(generation) is True

    def _clear_controller_replan(self):
        self.controller_replan_generation = -1
        self.controller_goal_generation = None
        self.controller_replan_attempts = 0
        self.controller_replan_deadline = 0.0
        self.controller_replan_due = 0.0
        self.controller_replan_uncounted = False
        self.controller_replan_peer_stop = False
        self.consecutive_peer_stops = 0
        self.peer_stops_since_success = 0
        self._restart_recovery_progress()
        self.peer_priority_waited_s = 0.0
        self.awaiting_replan_path = False
        self.no_go_retry_windows = 0
        self.unflown_refusals = 0
        self.pad_retry_batches = 0
        self.pad_retry_pause_until = None

    def _stop_without_motion(self, *, status):
        """Retire MGG after another command has taken bridge goal ownership."""
        self.stop(status=status, cancel_navigation=False)

    def _completed_goal_superseded(self):
        """A manual command also wins while the next plan is being computed."""
        expected = self.completed_goal_generation
        if expected is None or expected == self.bridge._goal_generation:
            return False
        self._stop_without_motion(status="stopped")
        return True

    def _identified_request(self, continuation: bool) -> PciIdentifiedTrigger.Request:
        from mgg_msgs.srv import PciIdentifiedTrigger

        request = PciIdentifiedTrigger.Request()
        request.session_id = self.session_id
        self._request_counter += 1
        request.request_id = str(self._request_counter)
        request.continuation = continuation
        self._issued_requests.add(request.request_id)
        return request

    def _plan_request(self, continuation=False):
        if getattr(self, "identified", False):
            return self._identified_request(continuation)
        return self.request_type()

    def _send_plan_request(self, client, continuation=False):
        """A plan request (start, replan or lookahead), sent. The selector
        answers every invalidation it reported before a request, so the
        pending one is cleared, and only once the call has been made."""
        future = client.call_async(self._plan_request(continuation))
        self.pending_invalidation = None
        return future

    def on_identified_path(self, msg) -> None:
        if (
            msg.session_id != self.session_id
            or msg.request_id not in self._issued_requests
        ):
            return
        self.on_path(msg)

    def on_selector_status(self, message) -> None:
        """The viewpoint selector's status (mgg_msgs/LocalPlannerStatus,
        exploration v2). A goal it invalidated asks for the next route at
        once (an early handover, _lookahead_tick(early=True)). The
        invalidation is keyed (session_id, stamp): its heartbeats repeat
        the original stamp and ask nothing more. It stays pending through
        stale odometry, EGO not executing and a service outage, and is
        cleared only by a plan request sent or by a later status of the
        session that is no longer invalidated (a request answered it)."""
        if not self.active or getattr(self, "teleop_paused", False):
            return
        session = getattr(self, "session_id", "")
        if not session or message.session_id != session:
            return
        if message.reason != SELECTOR_INVALIDATED:
            self.open_invalidation = self.pending_invalidation = None
            self.invalidation_retry = None
            return
        stamp_ns = int(message.stamp.sec) * 1_000_000_000 + int(message.stamp.nanosec)
        retained = self.invalidation_key
        if retained is not None and retained[0] == session and stamp_ns <= retained[1]:
            return  # Its heartbeat, or an older one.
        key = (session, stamp_ns)
        self.invalidation_key = self.open_invalidation = key
        self.pending_invalidation = key
        self.invalidation_retry = None
        self._lookahead_tick(early=True)

    def on_status(self, message):
        if getattr(self, "teleop_paused", False):
            return
        if getattr(self, "pad_retry_pause_until", None) is not None:
            return
        if self._completed_goal_superseded():
            return
        try:
            report = json.loads(message.data)
            stamp = int(report["stamp_ns"])
            state = report["state"]
        except (ValueError, TypeError, KeyError):
            return
        if report.get("session_id") and report["session_id"] != getattr(
            self, "session_id", ""
        ):
            return
        if stamp < self.started_ns or not self.started_ns:
            return
        if self._continuity_fenced():
            if state in ("complete", "blocked"):
                # A cancellation fences paths, not PCI's terminal answer.
                # Apply it after draining and after the current route ends.
                self.terminal_status_ahead = message
            return
        if state == "planning_blocked":
            self._recover_blocked_planner(time.monotonic())
            return
        if state in ("complete", "blocked"):
            if self.lookahead is not None or (
                self.executing_plan is not None and self.asked_ahead
            ):
                # An answer to the lookahead (lane drone-smooth): the route
                # under way is flown to its end, then this status applies.
                self.terminal_status_ahead = message
                return
            if self.executing_plan is not None:
                self.warn(
                    f"ignoring terminal planner status {state!r} while "
                    "controller goal is active"
                )
                return
            # Empty path and status are separate DDS topics and may arrive in
            # either order. A manual stop increments generation and must win.
            if self.active or getattr(self, "awaiting_terminal", False):
                if state == "complete":
                    emit_event(
                        "done",
                        self.bridge.id,
                        {"declared": True, "state": "complete"},
                        None,
                    )
                terminal = (
                    "locally_exhausted"
                    if state == "complete" and self.coordinator is not None
                    else state
                )
                detail = report.get("reason")
                self.stop(
                    notify_planner=False,
                    status=terminal,
                    end=(terminal, detail if isinstance(detail, str) else None, True),
                    fresh=stamp > self.started_ns,
                )
        elif (
            state in ("starting", "exploring", "waiting")
            and self.active
            and self.pending_plan is None
            and self.executing_plan is None
        ):
            self.status = state
            detail = report.get("reason")
            self.reason = (
                detail.strip()[:512]
                if isinstance(detail, str) and detail.strip()
                else (
                    "MGG is searching for a traversable exploration route"
                    if state == "waiting"
                    else None
                )
            )

    def on_path(self, path):
        if getattr(self, "teleop_paused", False):
            return
        if getattr(self, "pad_retry_pause_until", None) is not None:
            return
        if not self.active:
            return
        if self._completed_goal_superseded():
            return
        if self._continuity_fenced():
            # Every delivery, including duplicates/malformed paths, restarts
            # the quiet window. Consume valid revisions so a replay cannot
            # become admissible once the drain ends.
            if self.continuity_drain_until is not None:
                self.continuity_drain_until = time.monotonic() + self.lookahead_drain_s
            try:
                sec, ns = int(path.header.stamp.sec), int(path.header.stamp.nanosec)
                if sec >= 0 and 0 <= ns < 1_000_000_000:
                    received_stamp = sec * 1_000_000_000 + ns
                    if received_stamp >= self.last_path_revision_ns:
                        self._last_path_identity = (
                            getattr(path, "session_id", None),
                            getattr(path, "request_id", None),
                        )
                    self.last_path_revision_ns = max(
                        self.last_path_revision_ns, received_stamp
                    )
            except (AttributeError, TypeError, ValueError):
                pass  # Nothing received while fenced is admissible.
            return
        sec = int(path.header.stamp.sec)
        nanosec = int(path.header.stamp.nanosec)
        if sec < 0 or not 0 <= nanosec < 1_000_000_000:
            self.warn("unsupported planner path: invalid timestamp")
            self.stop()
            return
        stamp = sec * 1_000_000_000 + nanosec
        if stamp < self.started_ns:
            return  # Discard the latched path from a previous session.
        identity = (
            getattr(path, "session_id", None),
            getattr(path, "request_id", None),
        )
        # A discarded lookahead can trigger a fresh request within one ROS
        # clock tick. Its identified answer is new despite an equal stamp.
        # Only the current issued request gets this exception; duplicates,
        # older stamps, untagged paths and cancellation drains stay fenced.
        fresh_current_reply = (
            getattr(self, "identified", False)
            and identity == (self.session_id, str(self._request_counter))
            and identity[1] in self._issued_requests
            and identity != getattr(self, "_last_path_identity", None)
        )
        if stamp < self.last_path_revision_ns or (
            stamp == self.last_path_revision_ns and not fresh_current_reply
        ):
            return  # Duplicate or reordered path within this operator session.
        self._last_path_identity = identity
        if self.lookahead is not None:
            self._on_lookahead_path(self.lookahead, path, stamp)
            return
        if self.executing_plan is not None and self.asked_ahead and not path.poses:
            # MGG ended exploration after a lookahead (its own retry): the
            # route under way is flown to its end first.
            self.last_path_revision_ns = stamp
            self.planner_ended_ahead = True
            return
        if self.executing_plan is not None:
            # PCI external-execution mode must wait for an explicit replan
            # request after FollowPath reaches a terminal result. Treat any
            # newer topic value received while the controller still owns the
            # current path as unsolicited: submitting it would preempt the
            # active FollowPath goal before the robot reached its endpoint.
            # Consume its revision as well, so a duplicate cannot become
            # executable after the current controller goal finishes.
            self.last_path_revision_ns = stamp
            self.warn("ignoring replacement path while controller goal is active")
            return
        if not path.poses:
            # Stop immediately without sending pci_stop back: the accompanying
            # status topic distinguishes exhaustion from blocked planning, and
            # is the session's end.
            self.stop(notify_planner=False, status="stopped", end=AWAIT_PLANNER_END)
            return
        received_at = self.timing.clock()
        try:
            now_ns = int(self.bridge.node.get_clock().now().nanoseconds)
            age_s = (now_ns - stamp) / 1e9
        except Exception:
            age_s = None
        try:
            plan = planner_path(
                path,
                self.frame,
                self.planar_tolerance_m,
                self.max_inclination_rad,
            )
        except (AttributeError, TypeError, ValueError) as exc:
            self.warn(f"unsupported planner path: {exc}")
            self.stop()
            return
        if (
            self.controller_replan_generation == self.generation
            and self._tilt_retreat_status() == "active"
        ):
            # PCI may finish an in-flight retry after the wait watchdog starts
            # backing out. That path starts at the pre-retreat pose: consume it,
            # then ask for a fresh route only after the guarded retreat ends.
            self.last_path_revision_ns = stamp
            return
        self._plan_wait_since = None
        self.last_path_revision_ns = plan.revision_ns
        self._log_timing(self.timing.received(plan.revision_ns, age_s, received_at))
        self.timing.mark("validated")
        generation = self.generation
        # A newer planner route supersedes any cancelled path retained only as
        # a peer-reservation token. Its same-session generation must not make
        # the fresh route inherit the old route's mandatory-replan marker.
        self.pending_plan = None
        self.pending_authority_replan = None
        if (
            self.controller_replan_generation == generation
            and self.controller_goal_generation != self.bridge._goal_generation
        ):
            self.warn("controller goal ownership changed before replacement path")
            self._stop_without_motion(status="stopped")
            return
        self.awaiting_replan_path = False
        self.no_go_retry_windows = 0
        self.controller_replan_due = math.inf
        if not self.active:
            return
        if self.coordinator is not None:
            if self.executing_plan is not None:
                owner = self.executing_goal_generation
                cancel_if_current = getattr(self.bridge, "cancel_goal_if_current", None)
                cancelled_generation = (
                    cancel_if_current(owner)
                    if callable(cancel_if_current) and type(owner) is int
                    else None
                )
                if cancelled_generation is None:
                    self.warn(
                        "controller goal ownership changed before path reservation"
                    )
                    self._stop_without_motion(status="stopped")
                    return
                self._finish_goal_event("path superseded before reservation")
                self.completed_goal_generation = cancelled_generation
                self.executing_plan = None
                self.executing_goal_generation = None
            decision = self.coordinator.reserve(plan, generation)
            if decision == "pending":
                self.pending_plan = (plan, generation)
                self._wake_at_reservation_settle()
                self.status = "waiting"
                self.reason = getattr(
                    self.coordinator,
                    "last_decision_reason",
                    "Waiting for peer coordination",
                )
                return
            if decision == "rejected":
                # Any previous executing path was cancelled above. Cancelling
                # again also changes ownership of an already-completed goal.
                self._finish_event_timing("reservation rejected")
                self.status = "waiting"
                self.coordinator.release(generation)
                self._request_replan(
                    generation,
                    recovery=self.controller_replan_generation == generation,
                )
                return
        self._execute(plan, generation)

    def _finish_event_timing(self, outcome):
        self._log_timing(self.timing.finish(outcome))
        self._finish_goal_event(outcome)

    def _finish_goal_event(self, outcome):
        goal_id = getattr(self, "_event_goal_id", None)
        if goal_id is None:
            return
        self._event_goal_id = None
        phase = {"controller succeeded": "reached", "controller failed": "failed"}.get(
            outcome, "cancelled"
        )
        handover = getattr(self, "_event_handover", None)
        self._event_handover = None
        emit_event(
            "handover" if handover is not None else "goal",
            self.bridge.id,
            {**(handover or {"goal_id": goal_id}), "phase": phase, "reason": outcome},
            self._event_stamp() if handover is not None else None,
        )

    def _event_stamp(self):
        return self.bridge.node.get_clock().now().nanoseconds / 1e9

    def _start_goal_event(self, goal_id, plan):
        self._finish_goal_event("superseded")
        handover = None
        if getattr(self, "identified", False):
            goal_id = plan.goal_id
            handover = {
                "goal_id": goal_id,
                "session_id": plan.session_id,
                "incoming_request_id": plan.request_id,
                "route_length_m": sum(
                    math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
                    for a, b in zip(plan.poses, plan.poses[1:])
                ),
            }
        self._event_goal_id = goal_id
        self._event_handover = handover
        emit_event(
            "handover" if handover is not None else "goal",
            self.bridge.id,
            {
                **(handover or {"goal_id": goal_id}),
                "phase": "started",
                "reason": "accepted",
            },
            self._event_stamp() if handover is not None else None,
        )

    def _execute(self, plan, generation):
        with self.bridge._goal_lock:
            if getattr(self, "teleop_paused", False):
                return
            if not self.active or generation != self.generation:
                return
            admission_generation = self.bridge._goal_generation
        self.pending_authority_replan = None
        if self.coordinator is not None:
            self.timing.mark("granted")
        try:
            self.status = "exploring"
            self.reason = None
            recovering = self.controller_replan_generation == generation
            expected = (
                self.controller_goal_generation
                if recovering
                else self.completed_goal_generation
            )
            if expected is None:
                expected = admission_generation
            accepted = (
                self.bridge.follow_path(plan, expected_generation=expected)
                if expected is not None
                else self.bridge.follow_path(plan)
            )
            if getattr(self, "teleop_paused", False):
                return
            if type(accepted) is not int:
                self.warn("full-path controller unavailable")
                if expected is not None and accepted is None:
                    self._stop_without_motion(status="stopped")
                else:
                    self.stop(status="blocked" if recovering else "stopped")
                return
        except Exception as exc:
            if getattr(self, "teleop_paused", False):
                return
            self.warn(f"path execution failed: {exc}")
            self.stop()
            return
        # Some hardware service calls block briefly. Stop still wins if it
        # arrives while the navigation request is being prepared, but must
        # not cancel a newer objective. Keep the zero drive under the same
        # goal lock so it cannot interrupt a replacement after the cancel.
        if not self.active or generation != self.generation:
            with self.bridge._goal_lock:
                if self.bridge.cancel_goal_if_current(accepted) is not None:
                    self.bridge.drive(0.0, 0.0)
            return
        if accepted != self.bridge._goal_generation:
            self.warn("controller goal ownership changed during path submission")
            self._stop_without_motion(status="stopped")
            return
        self.executing_plan = (plan, generation)
        self.executing_goal_generation = accepted
        self._start_goal_event(accepted, plan)
        self.completed_goal_generation = None
        self.awaiting_replan_path = False
        self.timing.sent(self._robot_pose(plan))
        if self.controller_replan_generation == generation:
            self._begin_recovery_stint()

    def _request_replan(self, generation, *, recovery=False, restart=False):
        if getattr(self, "teleop_paused", False):
            return
        if not self.active or generation != self.generation:
            return
        if recovery and self.controller_goal_generation != self.bridge._goal_generation:
            self.warn("controller goal ownership changed before replan")
            self._stop_without_motion(status="stopped")
            return
        if (
            self.pending is not None
            or self.lookahead is not None
            or self._continuity_fenced()
        ):
            self.replan_requested_generation = generation
            self.replan_requested_recovery = self.replan_requested_recovery or recovery
            return
        self.replan_requested_generation = -1
        client = self.start_client if restart else self.replan_client
        request_kind = "start" if restart else "replan"
        if not client.service_is_ready():
            self.warn(f"MGG {request_kind} service is unavailable")
            self.stop(status="blocked")
            return
        try:
            self.pending = self._send_plan_request(client)
            self.pending_kind = request_kind
            self.pending_recovery = recovery
            self.timing.requested()
            self._start_plan_wait(time.monotonic())
            request_deadline = time.monotonic() + 30.0
            self.deadline = (
                min(request_deadline, self.controller_replan_deadline)
                if recovery
                else request_deadline
            )
        except Exception as exc:
            self.warn(f"replan request failed: {exc}")
            self.stop(status="blocked")
            return
        epoch = getattr(self, "_plan_request_epoch", 0)
        self.pending.add_done_callback(
            lambda future: self.started(
                future, generation, request_kind, recovery, epoch
            )
        )

    # ------------------------------------------------ drone route continuity
    #
    # Lane drone-smooth: a drone's next route is asked for while the current
    # one is flown (the bridge's lookahead_route) and, validated and its peer
    # reservation granted, replaces it without a stop (follow_path(
    # continues=)). Anything else -- refused, invalid, settling past the
    # route's end, stale, unanswered -- leaves the current route to end
    # normally, and its arrival asks MGG as before.

    def _clear_route_continuity(self):
        self.lookahead = None
        self.continuation = None
        self.executing_released = False
        self.asked_ahead = False
        self.planner_ended_ahead = False
        self.terminal_status_ahead = None
        self.lookahead_session = False
        future, self.continuity_cancel = self.continuity_cancel, None
        if future is not None:
            self.cancel_planning_client.remove_pending_request(future)
            future.cancel()
        self.continuity_drain_until = None
        self.continuity_fence_error = None
        self.invalidation_retry = None

    def _complete_lookahead(self, lookahead):
        """Retain identity until BOTH channels have delivered successfully."""
        if lookahead.reply_ok is not True or not lookahead.path_received:
            return
        if self.lookahead is lookahead:
            self.lookahead = None
        if lookahead.path_empty:
            self.planner_ended_ahead = True
        if self.executing_plan is None and self._planner_ended_during_route(
            self.completed_goal_generation
        ):
            return
        if not lookahead.stale and self.continuation is not None:
            self._reserve_continuation()
        self._issue_deferred_replan()

    def _continuity_fenced(self):
        return (
            self.continuity_cancel is not None
            or self.continuity_drain_until is not None
            or self.continuity_fence_error is not None
        )

    def _fence_lookahead(self):
        """Identified requests carry session/request identity on the wire.
        Still cancel at the producer to stop stale planning work, then drain
        previously published DDS traffic before issuing a fresh request.
        Legacy Trigger/Path callers also require this publication fence.
        """
        if self._continuity_fenced():
            return
        lookahead = self.lookahead
        if lookahead is not None:
            lookahead.stale = True
        self.lookahead = None
        if self.pending_kind == "lookahead":
            future, self.pending = self.pending, None
            self.pending_kind = None
            self.replan_client.remove_pending_request(future)
            future.cancel()
        if self.continuation is not None:
            self.continuation = None
            self._drop_continuation(self.generation, "lookahead request retired")
        client = getattr(self, "cancel_planning_client", None)
        try:
            if client is None or not client.service_is_ready():
                raise RuntimeError("service unavailable")
            future = client.call_async(self.request_type())
            self.continuity_cancel = future
            self.continuity_cancel_deadline = time.monotonic() + LOOKAHEAD_REPLY_S
            generation = self.generation
            future.add_done_callback(
                lambda done: self._continuity_cancelled(done, generation)
            )
        except Exception as exc:
            self._continuity_fence_failed(str(exc))

    def _continuity_cancelled(self, future, generation):
        if self.continuity_cancel is not future or generation != self.generation:
            return
        self.continuity_cancel = None
        try:
            response = future.result()
            if response.success is not True:
                raise RuntimeError(response.message or "cancel refused")
        except Exception as exc:
            self._continuity_fence_failed(str(exc))
            return
        self.continuity_drain_until = time.monotonic() + self.lookahead_drain_s

    def _continuity_fence_failed(self, detail):
        self.invalidation_retry = None
        self.continuity_fence_error = (
            "MGG cancel_exploration_planning failed (" + detail + "); "
            "unsafe late paths rejected; exploration stops at this route's end. "
            "Restart exploration after planner recovery."
        )
        self.warn(self.continuity_fence_error)
        supervisor = getattr(self.bridge, "supervisor", None)
        if supervisor is not None:
            supervisor._alert(
                "planning_cancel_failed", "warn", self.continuity_fence_error
            )

    def _continuity_fence_tick(self, now):
        lookahead = self.lookahead
        if lookahead is not None and now > lookahead.deadline:
            self._fence_lookahead()
        if self.continuity_cancel is not None and now > self.continuity_cancel_deadline:
            future, self.continuity_cancel = self.continuity_cancel, None
            self.cancel_planning_client.remove_pending_request(future)
            future.cancel()
            self._continuity_fence_failed("cancel timed out")
        if self.continuity_fence_error is not None:
            if self.active and self.executing_plan is None:
                reason = self.continuity_fence_error
                self.stop(
                    status="blocked",
                    cancel_navigation=False,
                    end=("blocked", reason, False),
                )
            return
        if (
            self.continuity_drain_until is not None
            and now >= self.continuity_drain_until
        ):
            self.continuity_drain_until = None
            self._rearm_invalidation()
            if self.executing_plan is None and self._planner_ended_during_route(
                self.completed_goal_generation
            ):
                return
            self._issue_deferred_replan()

    def _lookahead_tick(self, early=False):
        """Ask for the next route while this one is flown: when the bridge
        has it due (lookahead_route), or `early`, for a selector
        invalidation still pending, as soon as it may be asked at all."""
        if (
            not self.active
            or self.executing_plan is None
            or self.lookahead is not None
            or self.continuation is not None
            or self.pending is not None
            or self.pending_plan is not None
            or self._continuity_fenced()
            or self.controller_replan_generation == self.generation
            or getattr(self.bridge, "robot_type", None) not in AERIAL_ROBOT_TYPES
        ):
            return
        invalidation = self.pending_invalidation if early else None
        # The service first: a route's one lookahead is not spent on an
        # outage.
        if not self.replan_client.service_is_ready():
            return
        due = getattr(self.bridge, "lookahead_route", None)
        route = (
            (due(early=True) if invalidation is not None else due())
            if callable(due)
            else None
        )
        if route is None:
            return
        try:
            future = self._send_plan_request(self.replan_client, continuation=True)
        except Exception as exc:
            # Not asked: the route may ask again, the invalidation still pends.
            route.lookahead_requested = False
            self.bridge.node.get_logger().warning(
                f"[{self.bridge.id}] exploration: next route not asked for: {exc}"
            )
            return
        self.lookahead = Lookahead(
            route,
            self.executing_goal_generation,
            future=future,
            deadline=time.monotonic() + LOOKAHEAD_REPLY_S,
            invalidation=invalidation,
        )
        self.asked_ahead = self.lookahead_session = True
        self.pending, self.pending_kind, self.pending_recovery = (
            future,
            "lookahead",
            False,
        )
        self.deadline = time.monotonic() + LOOKAHEAD_REPLY_S
        self.timing.requested()
        generation = self.generation
        future.add_done_callback(
            lambda done: self.started(done, generation, "lookahead")
        )

    def _lookahead_answered(self, future):
        """The lookahead's pci_replan reply. Its path may come before or
        after it; a refusal or a stale request leaves no next route."""
        try:
            response = future.result()
            ok, message = response.success is True, response.message
        except Exception as exc:
            ok, message = False, str(exc) or type(exc).__name__
        lookahead = self.lookahead
        if lookahead is None or lookahead.future is not future:
            return  # Retired requests can never revive their paths.
        lookahead.reply_ok = ok
        if not ok:
            self.bridge.node.get_logger().info(
                f"[{self.bridge.id}] exploration: next route not planned "
                f"({message}); fencing its deliveries"
            )
            self._fence_lookahead()
            if (
                lookahead.invalidation is not None
                and lookahead.invalidation == self.open_invalidation
                and self.pending_invalidation is None
                and self.continuity_fence_error is None
            ):
                # Asked again once the fence is done (_rearm_invalidation).
                self.invalidation_retry = (lookahead.route, lookahead.invalidation)
            return
        self._complete_lookahead(lookahead)

    def _rearm_invalidation(self):
        """The cancel/drain fence after MGG refused an early request is done:
        unless superseded meanwhile, its invalidation pends again and its
        route, still flown, may ask once more."""
        retry, self.invalidation_retry = self.invalidation_retry, None
        if retry is None:
            return
        route, invalidation = retry
        if (
            invalidation != self.open_invalidation
            or self.pending_invalidation is not None
        ):
            return
        route.lookahead_requested = False
        self.pending_invalidation = invalidation

    def _issue_deferred_replan(self):
        """The replan an arrival asked for while the lookahead was pending."""
        if (
            self.replan_requested_generation == self.generation
            and self.pending is None
            and self.lookahead is None
            and not self._continuity_fenced()
            and self.executing_plan is None
            and self.pending_plan is None
        ):
            recovery = self.replan_requested_recovery
            self.replan_requested_generation = -1
            self.replan_requested_recovery = False
            self._request_replan(self.generation, recovery=recovery)

    def _end_lookahead(self):
        """The executing route ended: whatever was asked for it is stale."""
        self.continuation = None
        self.executing_released = False
        lookahead = self.lookahead
        if lookahead is not None:
            lookahead.stale = True
            self._complete_lookahead(lookahead)

    def _planner_ended_during_route(self, goal_generation):
        """MGG ended exploration while the route that just ended was flown
        (its empty path, its terminal status, answering a lookahead): the
        session ends as MGG said, not by a replan MGG would refuse."""
        if self._continuity_fenced() or self.lookahead is not None:
            return False  # Wait for cancellation drain or both deliveries.
        asked, self.asked_ahead = self.asked_ahead, False
        ended, status = self.planner_ended_ahead, self.terminal_status_ahead
        self.planner_ended_ahead, self.terminal_status_ahead = False, None
        if not asked or (not ended and status is None):
            return False
        self.executing_plan = None
        self.executing_goal_generation = None
        self.completed_goal_generation = goal_generation
        if self.coordinator is not None:
            self.coordinator.release(self.generation)
        if ended:
            self.stop(notify_planner=False, status="stopped", end=AWAIT_PLANNER_END)
        if status is not None:
            self.on_status(status)
        return True

    def _on_lookahead_path(self, lookahead, path, stamp):
        self.last_path_revision_ns = stamp
        if lookahead.path_received:
            return  # One request, one path; never substitute a later topic value.
        lookahead.path_received = True
        lookahead.path_empty = not path.poses
        log = self.bridge.node.get_logger()
        live = (
            not lookahead.stale
            and self.executing_plan is not None
            and self.executing_goal_generation == lookahead.goal_generation
            and self.continuation is None
        )
        if not live:
            log.info(
                f"[{self.bridge.id}] exploration: the next route came after the "
                "route it was asked for had ended: not flown"
            )
            self._complete_lookahead(lookahead)
            return
        if not path.poses:
            # MGG ended exploration: require its reply, then the route's end.
            self._complete_lookahead(lookahead)
            return
        received_at = self.timing.clock()
        try:
            now_ns = int(self.bridge.node.get_clock().now().nanoseconds)
            age_s = (now_ns - stamp) / 1e9
        except Exception:
            age_s = None
        try:
            plan = planner_path(
                path, self.frame, self.planar_tolerance_m, self.max_inclination_rad
            )
        except (AttributeError, TypeError, ValueError) as exc:
            log.warning(
                f"[{self.bridge.id}] exploration: next route invalid ({exc}); "
                "the route under way ends normally"
            )
            self._complete_lookahead(lookahead)
            return
        self._log_timing(self.timing.received(plan.revision_ns, age_s, received_at))
        self.timing.mark("validated")
        generation = self.generation
        if self.coordinator is not None:
            # One claim at a time: from here on, the next route's.
            self.executing_released = True
            decision = self.coordinator.reserve(plan, generation)
            if decision == "pending":
                self.continuation = (plan, generation, lookahead)
                self._wake_at_reservation_settle()
                self._complete_lookahead(lookahead)
                return
            if decision != "granted":
                self._drop_continuation(generation)
                self._complete_lookahead(lookahead)
                return
        self.continuation = (plan, generation, lookahead)
        self._complete_lookahead(lookahead)

    def _reserve_continuation(self):
        plan, generation, lookahead = self.continuation
        if lookahead.reply_ok is not True or lookahead.stale:
            return
        if (
            not self.active
            or generation != self.generation
            or self.executing_plan is None
            or self.executing_goal_generation != lookahead.goal_generation
        ):
            self.continuation = None
            return
        decision = (
            self.coordinator.reserve(plan, generation)
            if self.coordinator is not None
            else "granted"
        )
        if decision == "pending":
            self._wake_at_reservation_settle()
            return
        self.continuation = None
        if decision == "granted":
            self._hand_over(plan, generation, lookahead)
        else:
            self._drop_continuation(generation)

    def _drop_continuation(self, generation, why=None):
        reason = why or getattr(
            self.coordinator, "last_decision_reason", "reservation refused"
        )
        self.bridge.node.get_logger().info(
            f"[{self.bridge.id}] exploration: next route not flown ({reason}); "
            "the route under way ends normally"
        )
        self._log_timing(self.timing.finish("next route not flown"))
        if self.coordinator is not None:
            self.coordinator.release(generation)

    def _hand_over(self, plan, generation, lookahead):
        if self.coordinator is not None:
            self.timing.mark("granted")
        try:
            accepted = self.bridge.follow_path(
                plan,
                expected_generation=lookahead.goal_generation,
                continues=lookahead.route,
            )
        except Exception as exc:
            self.bridge.node.get_logger().warning(
                f"[{self.bridge.id}] exploration: next route failed: {exc}"
            )
            accepted = None
        if (
            type(accepted) is int
            and accepted == self.bridge._goal_generation
            and self.active
            and generation == self.generation
        ):
            self.executing_plan = (plan, generation)
            self.executing_goal_generation = accepted
            self._start_goal_event(accepted, plan)
            self.executing_released = False
            self.asked_ahead = False
            self.status = "exploring"
            self.reason = None
            self.timing.sent(self._robot_pose(plan))
            return
        self._drop_continuation(
            generation,
            "refused" if accepted is False else "the route under way has ended",
        )


def configure_exploration(bridge):
    config = (bridge.cfg or {}).get("exploration") or {}
    enabled = bool(config.get("enabled", False))
    if enabled and getattr(bridge, "path_client", None) is None:
        bridge.node.get_logger().warning(
            f"[{bridge.id}] exploration disabled: no full-path controller configured"
        )
        enabled = False
    from adapters.local_execution import flies_local_paths, ground_robot

    if enabled and (ground_robot(bridge) or flies_local_paths(bridge)):
        from adapters.continuous_exploration import ContinuousExploration

        bridge.exploration = ContinuousExploration(bridge, config)
    else:
        bridge.exploration = MggExploration(bridge, config) if enabled else None
