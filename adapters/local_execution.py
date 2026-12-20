"""Session-fenced ground local execution; ROS transport, no global cell policy."""

from __future__ import annotations

import collections
import re
import math
import time
from types import SimpleNamespace
from uuid import uuid4

from adapters.exploration import (
    RECOVERY_PROGRESS_M,
    MggExploration,
    is_physical_no_progress_failure,
)
from adapters.route_progress import AmbiguousRouteProgress

from adapters.local_events import (
    WRITER,
    local_exec_payload,
    route_length_m,
    splice_payload,
)
from adapters.peer_separation import (
    DEFAULT_PRIORITY_WAIT_MAX_S,
    DEFAULT_YIELD_HOLD_S,
    GIVE_WAY_AFTER_S,
    GIVE_WAY_AGAIN_M,
    is_peer_stop,
    is_priority_wait,
    peer_yield_hold_s,
    robot_in_front,
    robot_to_give_way_to,
    yielded_peer,
)
from adapters.navigation_result import (
    DISCARDED_GOAL,
    is_recoverable_controller_failure,
)
from adapters.wedge_sites import AERIAL_ROBOT_TYPES
from adapters.local_motion_fence import bridge_local_fence
from adapters.local_path import BREAK, START, LocalPathSplicer, local_path
from adapters.seen_clock import MAX_STEP_S, SeenClock
from adapters.tilt_guard import bridge_tilt_guard

# MGG's turns on the spot, driven here: Nav2's goal checker ignores heading
# (yaw_goal_tolerance 3.2), so it would call one reached at once. The
# tolerance exceeds half a 0.2 s tick's turn.
TURN_RATE_RADPS = 0.85
TURN_TOLERANCE_RAD = 0.15
TURN_TIMEOUT_S = 15.0
# A ground robot's route (Navigate, Return Home) has failed once its planner
# has reported no way on (blocked, or no target to plan to) for this long
# (s) with the robot standing. Blocked spells that pass last under 3 s (a
# prefix being replanned; fleet6-base-r1, 2026-11-14: 2.6 s at most); the
# two that never did stood out the 120 s idle timeout.
NO_WAY_ON_S = 10.0
# Those seconds do not run while another ground robot is within
# GIVE_WAY_RANGE_M in front (adapters/peer_separation.py robot_in_front): it
# may move, and a robot given way to must wait out the other's back-out. The
# 120 s idle limit still ends the route.
# What the robot was sent against what its odometry shows, over
# BLOCKED_WINDOW_S: with less than BLOCKED_SHARE of the turn or the travel it
# was commanded, it pushes against something. Nav2's progress checker takes
# 20 s to say so, counts no turn, and the same path was planned again: planks
# of 5 to 14 cm at the foot of SubT's ramp, under MGG's 0.2 m cells, held a
# Bunker's turn on the spot for 16 minutes (2026-11-14). A turn command is
# judged once it is what RPP sends a stalled robot over the window, 0.3 rad:
# RPP limits its turn on the spot to the measured rate + 3.2 rad/s^2 x 0.05 s,
# 0.16 rad/s for a jammed body (median of 5747 commands while a Bunker stood
# astride a rail, rc-before-railramp-r2, 2026-11-22), which a second of MGG's
# turn rate (0.6 rad) never judged. 0.3 m of travel is a command; less is not.
BLOCKED_WINDOW_S = 2.0
BLOCKED_SHARE = 0.25
BLOCKED_MIN_TURN_RAD = 0.3
BLOCKED_MIN_TRAVEL_M = 0.3
BLOCKED_REASON = "robot did not move as commanded"
# A relayed command older than this is no longer what the robot is sent.
COMMAND_STALE_S = 0.5
# The level-ground failures that mean the robot did not get on along its
# path: this executor's own, Nav2's progress checker and the route watchdog
# (adapters/route_progress.py). MGG is told BLOCKED for each, and backs the
# robot out along its track; a tilted one is the tilt retreat's.
NO_PROGRESS = re.compile(
    r"\bdid not move as commanded\b|\bfailed to make progress\b"
    r"|\bno progress along the route\b",
    re.IGNORECASE,
)


class CommandedMotion:
    """The motion the robot was sent over the last BLOCKED_WINDOW_S, against
    the motion it made. Nothing here imports ROS."""

    def __init__(self):
        self._samples = collections.deque()
        # The last judged window: metres and radians sent, metres and radians made.
        self.window = (0.0, 0.0, 0.0, 0.0)

    def clear(self):
        self._samples.clear()

    def blocked(self, now, linear, angular, x, y, yaw):
        """Record the command sent now and the pose now; whether the robot,
        still sent on, made less than BLOCKED_SHARE of the window's commanded
        turn and of its commanded travel, of whichever it was commanded at
        all."""
        samples = self._samples
        if samples and not 0.0 <= now - samples[-1][0] <= MAX_STEP_S:
            # What passed between two samples further apart was not seen (a
            # stalled tick, a clock that jumped or went back): start again.
            samples.clear()
        samples.append((now, linear, angular, x, y, yaw))
        while len(samples) > 2 and samples[1][0] <= now - BLOCKED_WINDOW_S:
            samples.popleft()
        start = samples[0]
        if now - start[0] < BLOCKED_WINDOW_S:
            return False
        travel = turn = 0.0
        previous = start
        for sample in list(samples)[1:]:
            elapsed = sample[0] - previous[0]
            travel += previous[1] * elapsed
            turn += previous[2] * elapsed
            previous = sample
        moved = math.hypot(x - start[3], y - start[4])
        yawed = abs(math.remainder(yaw - start[5], math.tau))
        self.window = (travel, turn, moved, yawed)
        travelled = (
            moved >= BLOCKED_SHARE * BLOCKED_MIN_TRAVEL_M
            and moved >= BLOCKED_SHARE * abs(travel)
        )
        turned = (
            yawed >= BLOCKED_SHARE * BLOCKED_MIN_TURN_RAD
            and yawed >= BLOCKED_SHARE * abs(turn)
        )
        commanded = (linear != 0.0 or angular != 0.0) and (
            abs(travel) >= BLOCKED_MIN_TRAVEL_M or abs(turn) >= BLOCKED_MIN_TURN_RAD
        )
        return commanded and not travelled and not turned


def _yaw(pose):
    return math.atan2(
        2 * (pose.qw * pose.qz + pose.qx * pose.qy), 1 - 2 * (pose.qy**2 + pose.qz**2)
    )


def ground_robot(bridge):
    return getattr(bridge, "robot_type", None) not in AERIAL_ROBOT_TYPES


def flies_local_paths(bridge):
    """A drone whose objectives and exploration MGG's local planner flies
    (fleet.drone.planner: mgg), through the same executor as the ground
    robots."""
    config = getattr(bridge, "flight_config", None)
    return not ground_robot(bridge) and getattr(config, "planner", "ego") == "mgg"


def local_executor(bridge):
    executor = getattr(bridge, "local_executor", None)
    if not isinstance(executor, LocalPathExecutor):
        executor = bridge.local_executor = LocalPathExecutor(bridge)
    return executor


def local_controller_result(bridge, future):
    """Consume success only; the bridge already checked handle identity.

    Dispatch may be newer than Nav2's accepted handle. Such an older success
    cannot complete the executor's new sequence, even within the same session.
    Other outcomes use the bridge's typed failure decoding and tilt/trip handling;
    the executor then observes bridge failures through _execution_available.
    """
    executor = getattr(bridge, "local_executor", None)
    if not isinstance(executor, LocalPathExecutor):
        return False
    fence = getattr(bridge, "_local_fence", None)
    path = getattr(fence, "path", None)
    if not executor._owns() or path is None:
        return True
    try:
        outcome = future.result()
        if outcome.status != 4:  # action_msgs/GoalStatus.STATUS_SUCCEEDED
            return False
    except Exception:
        return False  # The bridge owns result-monitoring failures too.
    if path == getattr(executor, "_dispatching", None):
        executor._early_result = ("succeeded", "")
    elif path == executor.path:
        executor.controller_finished("succeeded", "")
    return True


class LocalPathExecutor:
    """Both mode acknowledgements precede dispatch. The bridge owns braking.

    Every callback uses the bridge goal lock, also used by Stop/teleop and
    action acceptance. Lineage and feedback advance on acknowledged dispatch;
    the bridge independently retains the old physical fence until Nav2 accepts.

    Native events (C4a): ``splice`` for each current-session path decision,
    invalidation break and missed braking deadline; ``local_exec`` once when a
    route starts (an objective, or an EXPLORE guidance target) and once when it
    ends, never per extension. Fencing and identity changes come first; events
    are only queued to ``events`` (never blocking, never raising).
    """

    def __init__(self, bridge):
        from mgg_msgs.srv import SetLocalPlannerMode
        from mgg_msgs.msg import (
            LocalPath,
            LocalPathFeedback,
            LocalPathInvalidation,
            LocalPlannerStatus,
            GlobalGuidance,
        )
        from rclpy.qos import QoSProfile, DurabilityPolicy

        self.bridge = bridge
        self.request_type = SetLocalPlannerMode.Request
        self.feedback_type = LocalPathFeedback
        cfg = bridge.cfg or {}
        config = cfg.get("planning") or cfg.get("exploration") or {}
        namespace = str(config.get("namespace") or f"/{bridge.id}/mgg").rstrip("/")
        self.clients = [
            bridge.node.create_client(
                SetLocalPlannerMode, f"{namespace}/{suffix}/set_mode"
            )
            for suffix in ("local_planner", "guidance")
        ]
        self.feedback_publisher = bridge.node.create_publisher(
            LocalPathFeedback, f"{namespace}/local_planner/local_path_feedback", 10
        )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions = [
            bridge.node.create_subscription(msg, f"{namespace}/{topic}", callback, qos)
            for msg, topic, callback, qos in (
                (LocalPath, "local_planner/local_path", self.on_local_path, 10),
                (LocalPlannerStatus, "local_planner/status", self.on_status, latched),
                (
                    LocalPathInvalidation,
                    "local_planner/local_path_invalidation",
                    self.on_invalidation,
                    10,
                ),
                (GlobalGuidance, "global_guidance", self.on_guidance, latched),
            )
        ]
        self.active = False
        self._ambiguity_stop_after = None
        self._mode_requested_at = 0.0
        self._mode_retries = 0
        self._guidance_at = 0.0
        self._guidance_resync_at = 0.0
        self.session_id = None
        self.request_id = None
        self.last_status = None
        self.route_id = None
        self.path = None
        # (path, start yaw, angle, deadline) while that path turns on the spot.
        self._turn = None
        self._motion = CommandedMotion()
        # What the timers below that judge the robot count (seen_clock.py).
        self._seen = SeenClock()
        self.mode = None
        self.reason = ""
        self.on_route_reached = None
        self.on_status_changed = None
        self.on_guidance_changed = None
        self.on_end = None
        self.misses = self.breaks = 0
        # (session_id, route_id, route_length_m) of the started, unended route.
        self._open_route = None
        self.events = WRITER
        self.timer = bridge.node.create_timer(0.2, lambda: self.tick(time.monotonic()))

    @property
    def frame(self):
        odom = getattr(self.bridge, "_odom_frame", None)
        return odom if isinstance(odom, str) and odom else self.bridge.navigation_frame

    def _owns(self):
        return self.active and self.generation == self.bridge._goal_generation

    def _matches(self, msg, *, request=True):
        return (
            self._owns()
            and self._ready
            and msg.session_id == self.session_id
            and (not request or msg.request_id == self.request_id)
        )

    def begin(self, mode, generation, goal=None, tolerance_m=0.0, route=()):
        with self.bridge._goal_lock:
            if generation != self.bridge._goal_generation:
                return None
            if mode not in ("EXPLORE", "FOLLOW_ROUTE"):
                raise ValueError("local execution requires EXPLORE or FOLLOW_ROUTE")
            if not math.isfinite(tolerance_m) or tolerance_m < 0:
                raise ValueError("invalid goal tolerance")
            if self.active:
                self.end("superseded")
            # A ground robot standing past the terminal tilt is refused a
            # route at once, with the tilt as its reason: MGG has no path for
            # it, and Home failed 11 s later as "no way on: no_goal" (SubT,
            # h3-g15-a1 robot_2 at 35 degrees of roll, 2026-11-19).
            sample = getattr(self.bridge, "_attitude_sample", None)
            if (
                mode == "FOLLOW_ROUTE"
                and ground_robot(self.bridge)
                and callable(sample)
            ):
                refusal = bridge_tilt_guard(self.bridge).terminal_reason(sample())
                if refusal is not None:
                    self.reason = refusal
                    return None
            self.mode, self.generation = mode, generation
            config = (self.bridge.cfg or {}).get(
                "planning" if mode == "FOLLOW_ROUTE" else "exploration"
            ) or {}
            bounded = MggExploration._bounded_float
            self._retry_limit = MggExploration._bounded_int(
                config.get("controller_replan_max_attempts", 2), 0, 20, 2
            )
            self._retry_backoff_s = bounded(
                config.get("controller_replan_backoff_s", 0.25), 0.0, 10.0, 0.25
            )
            self._retry_deadline_s = bounded(
                config.get("controller_replan_deadline_s", 15.0), 0.1, 300.0, 15.0
            )
            self._peer_hold_s = bounded(
                config.get("peer_yield_hold_s", DEFAULT_YIELD_HOLD_S),
                0.0,
                10.0,
                DEFAULT_YIELD_HOLD_S,
            )
            self._peer_wait_max_s = bounded(
                config.get("peer_priority_wait_max_s", DEFAULT_PRIORITY_WAIT_MAX_S),
                0.0,
                600.0,
                DEFAULT_PRIORITY_WAIT_MAX_S,
            )
            # As v1 (MggExploration): a stop for a peer is no movement
            # attempt. Its own bounds: consecutive stops without progress,
            # and all stops of one guidance target or objective.
            self._peer_max_consecutive = MggExploration._bounded_int(
                config.get("peer_yield_max_consecutive", 6), 0, 100, 6
            )
            self._peer_max_total = MggExploration._bounded_int(
                config.get("peer_yield_max_total", 18), 0, 1000, 18
            )
            self._reset_recovery_budget()
            self._recovering = False
            self._ambiguity_stop_after = None
            self.goal = dict(goal) if goal else None
            self.tolerance_m, self.route = tolerance_m, tuple(route)
            self.session_id = str(uuid4())
            self.route_id = str(uuid4())
            self.splicer = LocalPathSplicer(self.session_id)
            self.path = self.last_status = None
            self.reason = ""
            self._status_stamp = None
            self._guidance_sequence = -1
            self._guidance_target = None
            self._guidance_at = 0.0
            self._guidance_resync_at = 0.0
            self._broken = set()
            self._epoch = 0
            self.last_activity = self._seen.seconds
            # When the planner last had a way on, and global guidance's reason.
            self._way_on_at = self.last_activity
            self._guidance_reason = ""
            self._last_xy = None
            # Since when MGG has had no way on, and where each robot this
            # one gave way to stood then (_give_way).
            self._no_way_since = None
            self._gave_way = {}
            self._feedback_at = -math.inf
            self.active = True
            self._missed_seen = bridge_local_fence(self.bridge).missed_count
            if mode == "FOLLOW_ROUTE":
                self._start_route(self._objective_length())
            self._request_mode()
            return self.session_id if self.active else None

    def retarget(self, goal):
        """Continue this FOLLOW_ROUTE session to ``goal`` (the same place,
        moved in the planning frame by a map correction); whether it was
        sent. MGG keeps the session's path and plans on to the new goal."""
        with self.bridge._goal_lock:
            if not self._owns() or self.mode != "FOLLOW_ROUTE" or not self._ready:
                return False
            self.goal = dict(goal)
            self._request_mode()
            return self.active

    def _request(self, session, request_id, mode):
        from geometry_msgs.msg import Point

        request = self.request_type()
        request.session_id, request.request_id = session, request_id
        request.mode = getattr(self.request_type, mode)
        goal = self.goal or {}
        request.frame_id = str(goal.get("frame_id") or self.bridge.navigation_frame)
        request.goal.x, request.goal.y, request.goal.z = (
            float(goal.get(axis, 0.0)) for axis in ("x", "y", "z")
        )
        request.tolerance_m = self.tolerance_m
        request.route = [
            Point(x=float(p.x), y=float(p.y), z=float(p.z)) for p in self.route
        ]
        return request

    def _send_mode_to(self, index, session, request_id):
        client = self.clients[index]
        if not client.service_is_ready():
            raise RuntimeError("local/guidance mode service unavailable")
        future = client.call_async(self._request(session, request_id, self.mode))
        future.add_done_callback(
            lambda done, i=index: self._mode_answer(done, session, request_id, i)
        )

    def _request_mode(self):
        self.request_id = str(uuid4())
        self._ready = False
        self._accepted = set()
        self._mode_requested_at = time.monotonic()
        self._mode_retries = 0
        session, request_id = self.session_id, self.request_id
        try:
            for index in range(len(self.clients)):
                self._send_mode_to(index, session, request_id)
                if not self.active:
                    break
        except Exception as exc:
            self._fail(f"mode request failed: {exc}")

    def _mode_answer(self, future, session, request_id, index):
        with self.bridge._goal_lock:
            if not self._owns() or (session, request_id) != (
                self.session_id,
                self.request_id,
            ):
                return
            try:
                response = future.result()
                if not response.accepted:
                    raise RuntimeError(response.reason)
                if index == 0:
                    self._epoch = response.epoch
                self._accepted.add(index)
                was_ready = self._ready
                self._ready = len(self._accepted) == 2
                if self._ready and not was_ready:
                    self._guidance_at = time.monotonic()
                    self._guidance_resync_at = 0.0
            except Exception as exc:
                self._fail(f"mode rejected: {exc}")

    def _emit(self, kind, payload):
        # Stamped now (sim time in simulation), so the writer's delay cannot
        # reorder it; an unset clock leaves the wall time to place it.
        try:
            nanoseconds = self.bridge.node.get_clock().now().nanoseconds
        except Exception:
            nanoseconds = None
        stamp = (
            nanoseconds / 1e9 if type(nanoseconds) is int and nanoseconds > 0 else None
        )
        self.events.submit(kind, self.bridge.id, payload, stamp)

    def _splice(self, outcome, path=None, reason=None):
        self._emit(
            "splice",
            splice_payload(
                self.session_id,
                self.route_id,
                outcome,
                sequence_id=path.sequence_id if path is not None else None,
                reason=reason,
            ),
        )

    def _objective_length(self):
        """The objective route's planar length: its route, then the goal.

        Without a route, the straight line from the robot when its pose is
        known in the goal frame, else 0.
        """
        goal = self.goal or {}
        points = list(self.route) + [goal]
        if not self.route:
            sample = self.bridge._local_motion_sample(
                goal.get("frame_id") or self.bridge.navigation_frame
            )
            if sample is None:
                return 0.0
            points.insert(0, {"x": sample[0][0], "y": sample[0][1]})
        length = route_length_m(points)
        return length if math.isfinite(length) else 0.0

    def _start_route(self, length):
        self._end_route("cancelled", "superseded")
        self._open_route = (self.session_id, self.route_id, length)
        self._emit(
            "local_exec",
            local_exec_payload(self.session_id, self.route_id, "started", length),
        )

    def _end_route(self, phase, reason):
        if self._open_route is None:
            return
        session, route, length = self._open_route
        self._open_route = None
        self._emit(
            "local_exec",
            local_exec_payload(session, route, phase, length, reason=reason),
        )

    def _clear_terminal_objective(self):
        if self.mode != "FOLLOW_ROUTE":
            return
        with self.bridge._goal_lock:
            if self.generation != self.bridge._goal_generation:
                return
            if getattr(self.bridge, "mode", None) == "nav":
                self.bridge.mode = "idle"
            self.bridge.goal = None
            self.bridge.planned_path = []
            if hasattr(self.bridge, "_local_planned_path"):
                self.bridge._local_planned_path = []
            if hasattr(self.bridge, "_global_planned_path"):
                self.bridge._global_planned_path = []

    def _fail(self, reason):
        if self._owns():
            stop_retreat = getattr(self.bridge, "stop_tilt_retreat", None)
            if callable(stop_retreat):
                stop_retreat({self.generation}, reason)
            if self.bridge.set_nav_status_if_current(self.generation, "failed"):
                self.bridge._nav_failure_reason = reason
                self._clear_terminal_objective()
        self.end(reason, route_phase="failed")

    def end(self, reason, *, route_phase="cancelled"):
        with self.bridge._goal_lock:
            if not self.active:
                return
            session = self.session_id
            owned = self._owns()
            self.active, self._ready, self.session_id = False, False, None
            self.reason = reason
            self.path = None
            self.splicer.clear(reason)
            # Identity is retired BEFORE either physical cancellation or IDLE.
            if owned:
                self.bridge.fence_local_motion(reason)
            request_id = str(uuid4())
            for client in self.clients:
                try:
                    client.call_async(self._request(session, request_id, "IDLE"))
                except Exception as exc:
                    self.bridge.node.get_logger().warning(f"local IDLE failed: {exc}")
            self._end_route(route_phase, reason)
            if self.on_end is not None:
                self.on_end(reason)

    def on_local_path(self, msg):
        with self.bridge._goal_lock:
            if not self._matches(msg):
                return
            # Every decision is reported at once and explicitly: MGG's next
            # plan extends its newest publication until this executor names
            # it EXECUTING or REFUSED (local_planning_core onFeedback).
            try:
                accepted = self._execution_available(time.monotonic()) and self._offer(
                    msg
                )
            except AmbiguousRouteProgress:
                self.progress_ambiguous()
                accepted = False
            if not (self._owns() and self._ready):
                return
            if accepted:
                self._feedback(time.monotonic())
            else:
                self._report(msg, "REFUSED")

    def _report(self, path, state):
        """Tell MGG at once what became of LocalPath ``path``: REFUSED, this
        executor will not drive it; BLOCKED, the robot did not move on it as
        commanded. Caller locks."""
        report = self.feedback_type()
        report.header.frame_id = self.frame
        report.header.stamp = self.bridge.node.get_clock().now().to_msg()
        report.session_id = self.session_id
        report.epoch, report.sequence_id = path.epoch, path.sequence_id
        report.state = getattr(self.feedback_type, state, state.lower())
        report.progress_m, report.speed_mps = 0.0, 0.0
        fence = bridge_local_fence(self.bridge)
        report.deceleration_mps2 = fence.bounds.deceleration_mps2
        report.latency_s = fence.bounds.latency_s
        report.speed_cap_mps = fence.speed_cap_mps
        self.feedback_publisher.publish(report)

    def _offer(self, msg):
        """Validate, dispatch and accept one LocalPath; whether it was
        accepted. Caller locks."""
        try:
            path = local_path(msg, self.frame)
        except ValueError as exc:
            self._splice("rejected", reason=f"malformed: {exc}")
            return False
        if path.epoch < self._epoch:
            self._splice("rejected", path, "stale epoch")
            return False
        sample = self.bridge._local_motion_sample(path.plan.frame_id)
        if sample is None:
            self._splice("rejected", path, "no local pose")
            return False
        decision = self.splicer.offer(path, sample[0])
        if not decision.accepted:
            self._splice("rejected", path, decision.reason)
            return False
        start = path.poses[0]
        stationary = all(
            (p.x, p.y, p.z) == (start.x, start.y, start.z) for p in path.poses
        )
        if stationary and len(path.poses) == 2 and not path.reaches_goal:
            # A turn on the spot, to look with the forward camera.
            self.bridge.fence_local_motion("turn on the spot")
            self.splicer.accept(path)
            self.path = path
            self._epoch = path.epoch
            angle = math.remainder(_yaw(path.poses[1]) - _yaw(path.poses[0]), math.tau)
            deadline = self._seen.seconds + TURN_TIMEOUT_S
            self._turn = (path, self.bridge.map_pose()["yaw"], angle, deadline)
            self._splice("accepted", path)
            return True
        if stationary:
            if (
                not path.reaches_goal
                or math.dist(sample[0], (path.poses[-1].x, path.poses[-1].y))
                > self.tolerance_m
            ):
                self._splice("rejected", path, "stationary terminal outside tolerance")
                return False
            self.splicer.accept(path)
            self.path = path
            self._splice("accepted", path)
            self._reached()
            return True
        if path.kind == BREAK or (path.kind == START and self.path is not None):
            self.bridge.fence_local_motion("local path break/restart")
        self._dispatching, self._early_result = path, None
        try:
            sent = self.bridge.splice_path(path, self.generation)
        finally:
            self._dispatching = None
        if type(sent) is not int or sent != self.generation:
            self._splice("rejected", path, "dispatch refused")
            return False
        self.splicer.accept(path)
        self.path = path
        self._epoch = path.epoch
        self._splice("accepted", path)
        if self._early_result is not None:
            self.controller_finished(*self._early_result)
        return True

    def on_status(self, msg):
        with self.bridge._goal_lock:
            if not self._matches(msg):
                return
            stamp = (msg.stamp.sec, msg.stamp.nanosec)
            if self._status_stamp is not None and stamp <= self._status_stamp:
                return
            self._status_stamp = stamp
            self.last_status = msg
            if self.on_status_changed is not None:
                self.on_status_changed(msg)

    def on_guidance(self, msg):
        with self.bridge._goal_lock:
            if (
                not self._matches(msg, request=False)
                or msg.sequence_id <= self._guidance_sequence
            ):
                return
            self._guidance_sequence = msg.sequence_id
            self._guidance_at = time.monotonic()
            self._guidance_reason = str(getattr(msg, "reason", "") or "")
            if msg.kind == 1 and self.mode == "EXPLORE":
                target = (msg.header.frame_id, msg.target.x, msg.target.y, msg.target.z)
                if ground_robot(self.bridge):
                    # Ground planning reprojects this XY onto observed support;
                    # a changed global height hint is not a new recovery route.
                    # Keep the original XYZ message intact for its consumers.
                    target = target[:3]
                if target != self._guidance_target:
                    self.route_id = str(uuid4())
                    self._guidance_target = target
                    # The dashboard draws the robot's goal; show the held target.
                    self.bridge.goal = {
                        "x": msg.target.x,
                        "y": msg.target.y,
                        "z": msg.target.z,
                        "yaw": 0.0,
                    }
                    self._reset_recovery_budget()
                    length = route_length_m(list(msg.route) + [msg.target])
                    self._start_route(length if math.isfinite(length) else 0.0)
            elif self.mode == "EXPLORE":
                # No target any more (NONE or COMPLETE): its route is over.
                self._guidance_target = None
                self.bridge.goal = None
                self._end_route(
                    "cancelled",
                    "guidance complete" if msg.kind == 2 else "guidance without target",
                )
            if self.on_guidance_changed is not None:
                self.on_guidance_changed(msg)

    def on_invalidation(self, msg):
        with self.bridge._goal_lock:
            # Invalidations remain safety-relevant while a replan awaits its ack.
            if not self._owns() or msg.session_id != self.session_id:
                return
            self.splicer.note_invalidation(
                msg.session_id, msg.epoch, msg.sequence_id, msg.map_revision
            )
            if not self.splicer.executing_invalidated or self.path is None:
                return
            key = (self.path.epoch, self.path.sequence_id)
            if key in self._broken:
                return
            self._broken.add(key)
            self.breaks += 1
            self.bridge.fence_local_motion(msg.reason)
            self._splice("broken", self.path, msg.reason)
            # MGG has already scheduled an immediate BREAK for this request.
            # Keep its request and the invalidated lineage so that BREAK can
            # name its parent; no new handshake may discard that replacement.

    def progress_ambiguous(self):
        """Unknown local arc: stop now, then use ordinary bounded replanning."""
        with self.bridge._goal_lock:
            if not self._owns() or self._recovering:
                return
            self._ambiguity_stop_after = self._activity_time(time.monotonic())
            self.controller_finished("failed", "invalid path: ambiguous route progress")

    def controller_finished(self, status, reason):
        with self.bridge._goal_lock:
            if not self._owns() or self._recovering:
                return
            if (
                self.path is not None
                and status == "succeeded"
                and self.path.reaches_goal
            ):
                self._reached()
                return
            self.bridge.fence_local_motion(reason or "local segment finished")
            path, self.path = self.path, None
            self.splicer.clear("segment finished")
            now = time.monotonic()
            collision_veto = bool(
                isinstance(reason, str)
                and re.search(
                    r"\bdetected collision ahead\b|\bcollision ahead\b",
                    reason,
                    re.IGNORECASE,
                )
            )
            repeated_unspecified = (
                reason == DISCARDED_GOAL and self._retry_count >= 1
            )
            if (
                status != "succeeded"
                and path is not None
                and ground_robot(self.bridge)
                and isinstance(reason, str)
                and (
                    NO_PROGRESS.search(reason)
                    or collision_veto
                    or repeated_unspecified
                )
            ):
                # Before IDLE retires the path in MGG.
                self._report(path, "BLOCKED")
            if status != "succeeded" and path is not None:
                logger = getattr(getattr(self.bridge, "node", None), "get_logger", None)
                if callable(logger):
                    logger().warn(
                        f"[{self.bridge.id}] controller finished ({status}) "
                        f"seq={path.sequence_id} map_rev={path.map_revision} "
                        f"retry={self._retry_count}: {reason or 'controller failed'}"
                    )
            self._feedback(now)
            if status != "succeeded":
                self._start_recovery(reason or "controller failed", now)
            # IDLE feedback retires the segment in MGG. Its next START uses the
            # existing request, rather than losing a plan inside a mode callback.

    def recovery_remaining(self, generation):
        if not self._owns() or generation != self.generation:
            return None
        return self._retry_count < self._retry_limit

    def _reset_recovery_budget(self):
        """A fresh budget: per objective, per guidance target, on arrival."""
        self._retry_count = 0
        self._peer_waited_s = 0.0
        self._peer_consecutive = self._peer_total = 0
        self._recovery_from = None

    def _note_recovery_progress(self, xy):
        """RECOVERY_PROGRESS_M from where the first recovery since the last
        reset started resets the movement retries and the consecutive peer
        stops, not their total (v1's recovery progress)."""
        start = self._recovery_from
        if start is None or math.dist(xy, start) < RECOVERY_PROGRESS_M:
            return
        self._retry_count = self._peer_consecutive = 0
        self._recovery_from = None

    def _start_recovery(self, reason, now):
        peer = is_peer_stop(reason)
        if not (
            peer
            or is_physical_no_progress_failure(reason)
            or is_recoverable_controller_failure(reason)
        ):
            self._fail(reason)
            return
        hold = max(
            self._retry_backoff_s,
            (
                peer_yield_hold_s(
                    self.bridge.id, yielded_peer(reason), self._peer_hold_s
                )
                if peer
                else 0.0
            ),
        )
        if (
            is_priority_wait(reason)
            and hold > 0
            and self._peer_waited_s < self._peer_wait_max_s
        ):
            self._peer_waited_s += hold
        elif peer:
            # Every other peer stop counts against the peer bounds only.
            if self._peer_consecutive >= self._peer_max_consecutive:
                self._fail(
                    f"controller recovery blocked after "
                    f"{self._peer_consecutive + 1} peer stops without progress: "
                    f"{reason}"
                )
                return
            if self._peer_total >= self._peer_max_total:
                self._fail(
                    f"controller recovery blocked after {self._peer_total + 1} "
                    f"peer stops for this route: {reason}"
                )
                return
            self._peer_consecutive += 1
            self._peer_total += 1
        elif self._retry_count >= self._retry_limit:
            self._fail(f"controller recovery exhausted: {reason}")
            return
        else:
            self._retry_count += 1
        sample = self.bridge._local_motion_sample(self.frame)
        if sample is not None and self._recovery_from is None:
            self._recovery_from = sample[0]
        self.bridge.set_nav_status_if_current(self.generation, "failed")
        self.bridge._nav_failure_reason = reason
        self._recovering = True
        self._recover_at = now + hold
        self._recover_deadline = self._recover_at + self._retry_deadline_s

    def _execution_available(self, now):
        """Bridge watchdog failures keep their generation, but forbid dispatch.

        Poll under the goal lock before every path as well as on the timer:
        a late EXTEND must never undo a peer hold or a physical tilt retreat.
        """
        if not self._recovering and self.bridge.nav_status == "cancelled":
            self.end("controller cancelled")
            return False
        if not self._recovering and self.bridge.nav_status == "failed":
            self.controller_finished(
                "failed", getattr(self.bridge, "_nav_failure_reason", None)
            )
            return False
        if not self._recovering:
            return True
        read = getattr(self.bridge, "tilt_retreat_status", None)
        retreat = read(self.generation) if callable(read) else None
        if retreat == "terminal":
            self._fail("terminal tilt during local controller recovery")
            return False
        if now >= self._recover_deadline:
            self._fail("local controller recovery timed out")
            return False
        if retreat == "active" or now < self._recover_at:
            return False
        if self._ambiguity_stop_after is not None:
            sample = self.bridge._local_motion_sample(
                self.frame, after=self._ambiguity_stop_after
            )
            if sample is None:
                return False
            _, speed, age = sample
            if (
                speed is None
                or not math.isfinite(speed)
                or abs(speed) >= 0.05
                or not math.isfinite(age)
                or age < 0
                or self._activity_time(now) - age <= self._ambiguity_stop_after
            ):
                return False
            self._ambiguity_stop_after = None
        self._recovering = False
        self.bridge.set_goal_pending_if_current(self.generation)
        return True

    def _reached(self):
        self.bridge.fence_local_motion("route reached")
        self.path = None
        self.splicer.clear("route reached")
        self._reset_recovery_budget()
        self._end_route("reached", "route reached")
        if self.mode == "FOLLOW_ROUTE":
            if self.bridge.set_nav_status_if_current(self.generation, "succeeded"):
                self._clear_terminal_objective()
            self.end("reached")
        else:
            self._feedback(time.monotonic())
        if self.on_route_reached is not None:
            self.on_route_reached()

    def _feedback(self, now):
        fence = bridge_local_fence(self.bridge)
        msg = self.feedback_type()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.bridge.node.get_clock().now().to_msg()
        msg.session_id, msg.epoch = self.session_id, self._epoch
        msg.sequence_id, msg.progress_m, msg.speed_mps = 0, 0.0, 0.0
        msg.state = "idle"
        # Task 8 advances lineage on dispatch. Reporting the older armed path
        # here would make MGG extend a parent the splicer has already retired.
        # The bridge still brakes within that older prefix until Nav2 accepts.
        path = self.path
        if path is not None and path.session_id == self.session_id:
            msg.sequence_id, msg.epoch, msg.state = (
                path.sequence_id,
                path.epoch,
                "executing",
            )
            sample = self.bridge._local_motion_sample(path.plan.frame_id)
            if sample is not None:
                try:
                    msg.progress_m = self.splicer.observe(sample[0])
                except AmbiguousRouteProgress:
                    self.progress_ambiguous()
                    return
                msg.speed_mps = float(sample[1] or 0.0)
        msg.deceleration_mps2 = fence.bounds.deceleration_mps2
        msg.latency_s = fence.bounds.latency_s
        msg.speed_cap_mps = fence.speed_cap_mps
        self.feedback_publisher.publish(msg)
        self._feedback_at = now

    def _step_turn(self, now):
        """One step of a turn on the spot; the turn rate it sent the robot.
        Caller locks."""
        path, start, angle, deadline = self._turn
        if path is not self.path:
            self._turn = None  # Replaced or ended, and fenced by whoever did it.
            return 0.0
        remaining = angle - math.remainder(
            self.bridge.map_pose()["yaw"] - start, math.tau
        )
        if abs(remaining) <= TURN_TOLERANCE_RAD or remaining * angle < 0:
            self._turn = None
            self.controller_finished("succeeded", "turned on the spot")
        elif now >= deadline:
            self._turn = None
            self.controller_finished("failed", "turn on the spot timed out")
        elif self.bridge.nav_status == "active" and not getattr(
            self.bridge, "_nav_route_blocked", False
        ):
            from geometry_msgs.msg import Twist

            cmd = Twist()
            cmd.angular.z = math.copysign(TURN_RATE_RADPS, remaining)
            self.bridge.pub_cmd.publish(cmd)
            return cmd.angular.z
        return 0.0

    def _give_up_blocked(self, now, activity_now, turn_rate):
        """Give up the path once the robot does not move on it as commanded
        (CommandedMotion), and tell MGG so; whether it did. ``turn_rate`` is
        what this tick's turn on the spot sent. Caller locks."""
        path = self.path
        pose = getattr(self.bridge, "map_pose", None)
        if (
            path is None
            or self._recovering
            or not ground_robot(self.bridge)
            or not callable(pose)
        ):
            self._motion.clear()
            return False
        linear, angular = 0.0, turn_rate
        fence = bridge_local_fence(self.bridge)
        sent = fence.last_output
        if (
            self._turn is None
            and sent is not None
            and now - fence.last_output_at <= COMMAND_STALE_S
        ):
            linear, angular = float(sent.linear.x), float(sent.angular.z)
        at = pose()
        if not self._motion.blocked(
            activity_now, linear, angular, at["x"], at["y"], at["yaw"]
        ):
            return False
        travel, turn, moved, yawed = self._motion.window
        self.bridge.node.get_logger().warn(
            f"[{self.bridge.id}] {BLOCKED_REASON}: sent {travel:+.2f} m and "
            f"{turn:+.2f} rad in {BLOCKED_WINDOW_S:.0f} s, made {moved:.2f} m and "
            f"{yawed:.2f} rad at ({at['x']:.2f}, {at['y']:.2f})"
        )
        self._motion.clear()
        self._splice("broken", path, BLOCKED_REASON)
        self.controller_finished("failed", BLOCKED_REASON)
        return True

    def _give_way(self, activity_now):
        """Tell MGG BLOCKED once this robot has stood with no way on for
        GIVE_WAY_AFTER_S with a robot of lower id in front of it
        (adapters/peer_separation.py robot_to_give_way_to): MGG then backs
        it out along its own track, as for a robot that did not move as
        commanded. Again for the same robot only once that one has come on
        GIVE_WAY_AGAIN_M. Whether it did. Caller locks."""
        status = self.last_status
        pose = getattr(self.bridge, "map_pose", None)
        if (
            not ground_robot(self.bridge)
            or not self._ready
            or self._recovering
            or self._turn is not None
            or not callable(pose)
            or getattr(status, "status", None) != "blocked"
        ):
            self._no_way_since = None
            return False
        if self._no_way_since is None:
            self._no_way_since = activity_now
        if (
            activity_now - max(self._no_way_since, self.last_activity)
            < GIVE_WAY_AFTER_S
        ):
            return False
        at = pose()
        found = robot_to_give_way_to(self.bridge.id, at, *self._peers())
        if found is None:
            return False
        peer, there = found
        before = self._gave_way.get(peer)
        if before is not None and math.dist(there, before) < GIVE_WAY_AGAIN_M:
            return False
        self._gave_way[peer] = there
        self._no_way_since = activity_now
        self.bridge.node.get_logger().warn(
            f"[{self.bridge.id}] giving way to {peer}, "
            f"{math.dist(there, (at['x'], at['y'])):.1f} m ahead: no way on for "
            f"{GIVE_WAY_AFTER_S:.0f} s ({status.reason}); backing out along its track"
        )
        self._report(SimpleNamespace(epoch=self._epoch, sequence_id=0), "BLOCKED")
        return True

    def _peers(self):
        """The other robots' fresh positions in this robot's map, and which
        of them fly."""
        coordinator = getattr(
            getattr(self.bridge, "exploration", None), "coordinator", None
        )
        read = getattr(coordinator, "peer_poses_in_map", None)
        monitor = getattr(self.bridge, "_peer_separation", None)
        peers = dict(read()) if callable(read) else {}
        peers.pop(self.bridge.id, None)
        return peers, getattr(monitor, "aerial_peer_ids", ())

    def _robot_in_front(self):
        """The nearest ground robot, of any id, within GIVE_WAY_RANGE_M in
        front of this one (adapters/peer_separation.py), or None."""
        pose = getattr(self.bridge, "map_pose", None)
        return robot_in_front(pose(), *self._peers()) if callable(pose) else None

    def _activity_time(self, now):
        # Simulation motion uses /clock; hardware and transport/recovery
        # deadlines retain their monotonic clock.
        clock = getattr(self.bridge, "_local_motion_clock", None)
        return clock() if callable(clock) else now

    def tick(self, now):
        with self.bridge._goal_lock:
            activity_now = self._activity_time(now)
            seen = self._seen.read(activity_now)
            if self._seen.step > MAX_STEP_S:
                # tools/sim_trial_metrics.py counts these: the run's ticks
                # stalled, whatever else it shows.
                self.bridge.node.get_logger().warn(
                    f"[{self.bridge.id}] executor tick ran {self._seen.step:.1f} s "
                    "after the one before"
                )
            if not self.active:
                return
            if not self._owns():
                # Operator cancellation already fenced motion under this lock.
                self.end("superseded")
                return
            self._execution_available(now)
            if not self.active:
                return
            if not self._ready and (now - self._mode_requested_at) >= 3.0:
                missing = [
                    i for i in range(len(self.clients)) if i not in self._accepted
                ]
                if missing and self._mode_retries < 3:
                    if all(self.clients[i].service_is_ready() for i in missing):
                        self._mode_retries += 1
                        self._mode_requested_at = now
                        self.bridge.node.get_logger().warn(
                            f"[{self.bridge.id}] retrying mode request for client(s) "
                            f"{missing} (attempt {self._mode_retries}/3)"
                        )
                        try:
                            for index in missing:
                                self._send_mode_to(
                                    index, self.session_id, self.request_id
                                )
                                if not self.active:
                                    return
                        except Exception as exc:
                            self._fail(f"mode retry failed: {exc}")
                            return
                elif missing and (now - self._mode_requested_at) >= 15.0:
                    self._fail("local/guidance mode request timed out")
                    return
            turn_rate = 0.0
            if self._turn is not None:
                turn_rate = self._step_turn(seen)
            fence = bridge_local_fence(self.bridge)
            missed = max(0, fence.missed_count - self._missed_seen)
            self.misses += missed
            self._missed_seen = fence.missed_count
            for _ in range(missed):
                self._splice("deadline_missed", fence.path, "braking deadline missed")
            sample = self.bridge._local_motion_sample(self.frame)
            if sample is not None:
                xy = sample[0]
                self._note_recovery_progress(xy)
                if self._last_xy is not None and math.dist(xy, self._last_xy) >= 0.05:
                    self.last_activity = seen
                    self._last_xy = xy
                elif self._last_xy is None:
                    self._last_xy = xy
            if seen - self.last_activity >= 120.0:
                self._fail("local execution idle for 120 s")
                return
            if self._give_up_blocked(now, activity_now, turn_rate):
                return
            self._give_way(seen)
            status = self.last_status
            if (
                self.mode != "FOLLOW_ROUTE"
                or not ground_robot(self.bridge)
                or self._recovering
                or status is None
                or status.status not in ("blocked", "no_local_target")
                or self._robot_in_front() is not None
            ):
                self._way_on_at = seen
            elif seen - max(self.last_activity, self._way_on_at) >= NO_WAY_ON_S:
                reason = f"no way on for {NO_WAY_ON_S:.0f} s: {status.reason}"
                if status.status == "no_local_target" and self._guidance_reason:
                    reason += f" ({self._guidance_reason})"
                self._fail(reason)
                return
            if (
                self._ready
                and len(self.clients) > 1
                and (now - self._guidance_at) >= 5.0
                and (now - self._guidance_resync_at) >= 5.0
                and self.clients[1].service_is_ready()
            ):
                self._guidance_resync_at = now
                self._guidance_sequence = 0
                self.bridge.node.get_logger().warn(
                    f"[{self.bridge.id}] global guidance silent for >=5s; "
                    "re-syncing mode to guidance planner"
                )
                try:
                    self.clients[1].call_async(
                        self._request(self.session_id, self.request_id, self.mode)
                    )
                except Exception as exc:
                    self.bridge.node.get_logger().warn(
                        f"[{self.bridge.id}] guidance mode re-sync failed: {exc}"
                    )
            if self._ready and now - self._feedback_at >= 0.2 - 1e-9:
                self._feedback(now)
