"""Bounded MGG client for whole-route navigate and return-home objectives."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, replace
import math
import threading
import time
from types import SimpleNamespace

from adapters.exploration import (
    PlannerPath,
    is_physical_no_progress_failure,
    planner_path,
)
from adapters.peer_separation import (
    DEFAULT_PRIORITY_WAIT_MAX_S,
    DEFAULT_YIELD_HOLD_S,
    is_peer_stop,
    is_priority_wait,
    peer_yield_hold_s,
    yielded_peer,
)
from autonomy.live_mapping import navigation_goal

MAX_NAV_FAILURE_REASON_LENGTH = 512
# A route home is sent on to the home keyframe once the map has moved it this
# far (m) in the planning frame: a third of the default goal tolerance.
HOME_MOVED_M = 0.1
# How often controller recovery checks whether a tilt retreat has ended, s.
TILT_RETREAT_POLL_S = 0.1
FULL_ROUTE_ENDPOINT_TOLERANCE_M = 0.001
# Matches MGG's default reach distance; planning.goal_tolerance_m overrides it.
DEFAULT_GOAL_TOLERANCE_M = 0.3
# PlanObjective.Response.DEPARTURE_FIRST: a validated departure leg to a
# refuge where the robot can turn, not the objective's route. MGG's stored
# reverse exit or an ordinary departure, forward or reverse. Read from the
# message when installed; mgg_msgs before the constant lacks it.
DEPARTURE_FIRST_STATUS = 5
CONTINUE_ROUTE_STATUS = 6
# Departure legs one objective may take; MGG asking for another fails it.
MAX_DEPARTURE_LEGS = 2
# MGG applies a stored reverse exit while the robot is within its
# reach_distance (0.3 m) plus 0.05 m of the exit's start, and joins the leg
# to the robot's pose at plan time: a leg starting this far off is MGG's own.
DEFAULT_DEPARTURE_START_TOLERANCE_M = 0.35


@dataclass(frozen=True)
class ObjectiveRouteProbe:
    """A route tied to its operator goal and resolved goal/map identity."""

    requested: dict
    goal: dict
    identity: tuple | None
    plan: PlannerPath


@dataclass(frozen=True)
class ObjectivePlanClaim:
    """Generation ownership minted before blocking objective planning starts."""

    objective: str
    goal: dict | None
    generation: int
    # Explore toward a navigate goal MGG cannot route to yet, instead of
    # failing it (adapters.goal_exploration).
    explore_if_unknown: bool = False
    probe: ObjectiveRouteProbe | None = None


class MggObjectivePlanning:
    """Plan one complete MGG route and give it to the full-path controller."""

    def __init__(self, bridge, config):
        from adapters.mapping_authority import get_mapping_authority, planning_frame
        from mgg_msgs.srv import PlanObjective

        self.bridge = bridge
        self.service_type = PlanObjective
        namespace = str(config.get("namespace") or f"/{bridge.id}/mgg").rstrip("/")
        self.client = bridge.node.create_client(
            PlanObjective, f"{namespace}/plan_objective"
        )
        self.authority_reader = get_mapping_authority(bridge)
        self.frame = planning_frame(bridge)
        configured_frame = str(config.get("frame") or "").lstrip("/")
        if configured_frame and configured_frame != self.frame:
            raise ValueError(
                "planning.frame must match the configured MGG planning frame"
            )
        self.component_id = str(config.get("component_id") or self.frame)
        self.timeout_s = max(0.1, float(config.get("objective_timeout_s", 30.0)))
        self.goal_tolerance_m = config.get("goal_tolerance_m", DEFAULT_GOAL_TOLERANCE_M)
        self.planar_tolerance_m = max(
            0.0, float(config.get("planar_tolerance_m", 0.10))
        )
        self.max_inclination_rad = max(
            0.0, float(config.get("max_inclination_rad", math.radians(30.0)))
        )
        self.departure_start_tolerance_m = self._bounded_float(
            config.get(
                "departure_start_tolerance_m", DEFAULT_DEPARTURE_START_TOLERANCE_M
            ),
            0.01,
            2.0,
            DEFAULT_DEPARTURE_START_TOLERANCE_M,
        )
        self.authority_replan_max_attempts = self._bounded_int(
            config.get("authority_replan_max_attempts", 3), 1, 20, 3
        )
        self.authority_replan_backoff_s = self._bounded_float(
            config.get("authority_replan_backoff_s", 0.25), 0.0, 10.0, 0.25
        )
        self.controller_replan_max_attempts = self._bounded_int(
            config.get("controller_replan_max_attempts", 2), 0, 20, 2
        )
        # MGG answers BLOCKED while its map or odometry is momentarily
        # unavailable (a map snapshot outlives its TTL between refreshes).
        # That is retried until the objective's deadline, not taken as final.
        self.blocked_retry_s = self._bounded_float(
            config.get("blocked_retry_s", 0.5), 0.05, 10.0, 0.5
        )
        self.controller_replan_deadline_s = self._bounded_float(
            config.get("controller_replan_deadline_s", 15.0), 0.1, 300.0, 15.0
        )
        self.controller_replan_backoff_s = self._bounded_float(
            config.get("controller_replan_backoff_s", 0.25), 0.0, 10.0, 0.25
        )
        # How long a route stopped for a peer robot stands before its fresh
        # plan (adapters/peer_separation.py).
        self.peer_yield_hold_s = self._bounded_float(
            config.get("peer_yield_hold_s", DEFAULT_YIELD_HOLD_S),
            0.0,
            10.0,
            DEFAULT_YIELD_HOLD_S,
        )
        self.peer_yield_max_total = self._bounded_int(
            config.get("peer_yield_max_total", 18), 0, 1000, 18
        )
        # Waiting to depart after a higher-id peer is not a movement failure,
        # up to this much of it per objective (adapters/peer_separation.py).
        self.peer_priority_wait_max_s = self._bounded_float(
            config.get("peer_priority_wait_max_s", DEFAULT_PRIORITY_WAIT_MAX_S),
            0.0,
            600.0,
            DEFAULT_PRIORITY_WAIT_MAX_S,
        )
        self.objective_execution_deadline_s = self._bounded_float(
            config.get("objective_execution_deadline_s", 600.0), 1.0, 3600.0, 600.0
        )
        self._continuation_route = None
        self._continuation_seen = False
        self._last_continuation_endpoint = None
        self._continuation_deadline = 0.0
        self.home = config.get("home")
        self._lock = threading.RLock()
        self._objective_kind = None
        self._objective_goal = None
        self._active_route = None
        self._planning_generation = None
        self._initial_claim_generation = None
        self._nav_failure_reason = None
        self._nav_failure_generation = None
        self._controller_attempts = 0
        self._peer_stops = 0
        self._controller_deadline = 0.0
        self._controller_due = 0.0
        self._controller_hold_s = 0.0
        self._controller_uncounted = False
        self._priority_waited_s = 0.0
        self._controller_departed = False
        # Departure legs taken for this objective. Routes are told apart by
        # their plan, not their generation: the adapters keep the generation
        # across the leg and the route after it. _departure_route is the
        # executing leg, _completed_route a route whose own success was seen.
        self._departure_legs = 0
        self._departure_route = None
        self._completed_route = None
        # The leg whose arrival started the objective's re-request: each
        # arrival is taken once.
        self._arrived_leg = None
        self._recovery_thread = None
        self._recovery_generation = None
        # Advanced by every terminal failure: a recovery started before it
        # no longer owns its goal, even though the goal generation is
        # unchanged, and must never submit a route.
        self._recovery_epoch = 0
        self._authority_timer = bridge.node.create_timer(
            max(0.05, float(config.get("authority_check_period_s", 0.1))), self.tick
        )

    @staticmethod
    def _bounded_float(value, lower, upper, default):
        try:
            value = float(value)
        except (TypeError, ValueError, OverflowError):
            return default
        return min(upper, max(lower, value)) if math.isfinite(value) else default

    @staticmethod
    def _bounded_int(value, lower, upper, default):
        try:
            value = int(value)
        except (TypeError, ValueError, OverflowError):
            return default
        return min(upper, max(lower, value))

    def _raw_authority(self):
        current = getattr(self.authority_reader, "current", None)
        value = current() if callable(current) else None
        if isinstance(value, dict):
            return value
        return None

    def _authority(self):
        from adapters.mapping_authority import authority_for_frame

        raw = self._raw_authority()
        if not isinstance(raw, dict):
            return None
        try:
            return authority_for_frame(raw, self.frame)
        except (KeyError, ValueError):
            raw_frame = str(raw.get("navigation_frame", self.frame)).lstrip("/")
            return deepcopy(raw) if raw_frame == self.frame else None

    def _authority_home(self, authority):
        if not isinstance(authority, dict):
            return None
        home = authority.get("home")
        if not isinstance(home, dict):
            home = authority
        transform = home.get("T_navigation_home")
        try:
            matrix = [[float(x) for x in row] for row in transform]
            values = [x for row in matrix for x in row]
            if len(matrix) != 4 or any(len(row) != 4 for row in matrix):
                return None
            if not all(math.isfinite(x) for x in values):
                return None
            return {
                "x": matrix[0][3],
                "y": matrix[1][3],
                "z": matrix[2][3],
                "yaw": math.atan2(matrix[1][0], matrix[0][0]),
                "frame_id": str(authority.get("navigation_frame", self.frame)).lstrip(
                    "/"
                ),
            }
        except (TypeError, ValueError):
            return None

    def _home_goal(self, authority, fallback):
        """The home goal: the authority's home, else `fallback`. A bridge
        with a `flight_home_goal` hook (a drone) moves it where it can fly
        to: its pad at take-off height, which MGG's aerial graph can link."""
        goal = self._authority_home(authority) or fallback
        hook = getattr(self.bridge, "flight_home_goal", None)
        return hook(goal) if callable(hook) and goal is not None else goal

    def _goal_in_frame(self, goal, authority, objective=None):
        """``goal`` resolved in the planning frame. A ``navigate`` goal is
        then handed to a bridge's `flight_navigate_goal` hook (a drone),
        which holds its height where it can fly, or refuses it."""
        if not isinstance(goal, dict):
            raise ValueError("objective goal is required")
        resolved = deepcopy(goal)
        component_goal = resolved.get("component_goal")
        if isinstance(component_goal, dict):
            transform = (authority or {}).get("T_component_navigation")
            if transform is None:
                raise ValueError("objective has no navigation transform")
            resolved.update(navigation_goal(component_goal, transform))
        explicit_height = "z" in resolved and resolved.get("_height_explicit", True)
        if "z" not in resolved:
            # A 2-D goal has no absolute floor selection. Seed ground projection
            # from the robot's current altitude, not the odometry origin.
            current = self.bridge.map_pose()
            if not isinstance(current, dict) or "z" not in current:
                raise ValueError("objective has no current navigation altitude")
            height = current["z"]
            if self.frame != self.bridge.navigation_frame.lstrip("/"):
                height = self._navigation_to_planning(current, authority)[2]
            resolved["z"] = height
        values = [resolved.get(key, 0.0) for key in ("x", "y", "z", "yaw")]
        try:
            values = [float(value) for value in values]
        except (TypeError, ValueError):
            raise ValueError("objective goal contains invalid coordinates") from None
        if not all(math.isfinite(value) for value in values):
            raise ValueError("objective goal contains nonfinite coordinates")
        resolved.update(dict(zip(("x", "y", "z", "yaw"), values)))
        resolved["frame_id"] = self.frame
        hook = getattr(self.bridge, "flight_navigate_goal", None)
        if objective == "navigate" and callable(hook):
            # Do not present a synthesized current altitude as a 3-D click.
            if not explicit_height:
                resolved.pop("z")
            resolved = hook(resolved)
            # Requalification may receive this resolved goal again. Preserve
            # whether its altitude came from the operator, not our clamp.
            resolved["_height_explicit"] = explicit_height
        return resolved

    def _navigation_to_planning(self, current, authority):
        """The navigation-frame pose ``current`` as (x, y, z) in ``self.frame``."""
        import numpy as np
        from adapters.mapping_authority import authority_for_frame

        source = authority_for_frame(
            self._raw_authority(), self.bridge.navigation_frame
        )
        transform = np.linalg.solve(
            np.asarray(authority["T_component_navigation"]),
            np.asarray(source["T_component_navigation"]),
        )
        position = transform @ np.array([current["x"], current["y"], current["z"], 1.0])
        return tuple(float(value) for value in position[:3])

    def _robot_planar_position(self, authority):
        """The robot's (x, y) in ``self.frame``; ValueError without one."""
        current = self.bridge.map_pose()
        try:
            current = {key: float(current.get(key, 0.0)) for key in ("x", "y", "z")}
            if self.frame != self.bridge.navigation_frame.lstrip("/"):
                current = dict(
                    zip(
                        ("x", "y", "z"),
                        self._navigation_to_planning(current, authority),
                    )
                )
        except (AttributeError, KeyError, TypeError, ValueError):
            raise ValueError("no current pose") from None
        x, y = current["x"], current["y"]
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("no current pose")
        return x, y

    def _departure_start_error(self, plan, authority):
        """Why MGG's departure leg does not start at the robot, if it does not."""
        try:
            x, y = self._robot_planar_position(authority)
        except ValueError:
            return "no current pose to validate the MGG departure leg"
        start = plan.poses[0]
        offset = math.hypot(start.x - x, start.y - y)
        if offset > self.departure_start_tolerance_m:
            return f"MGG departure leg starts {offset:.2f} m from the robot"
        return None

    @staticmethod
    def _snapshot(authority):
        authority = authority or {}
        stamp = authority.get("map_source_stamp") or {}
        try:
            epoch = int(authority.get("map_epoch", 0))
            revision = int(authority.get("mapping_graph_revision", 0))
            sec = int(stamp.get("sec", 0))
            nanosec = int(stamp.get("nanosec", 0))
        except (AttributeError, TypeError, ValueError):
            raise ValueError("map authority has an invalid snapshot") from None
        geometry = str(authority.get("geometry_revision", ""))
        if epoch < 0 or revision < 0 or sec < 0 or not 0 <= nanosec < 1_000_000_000:
            raise ValueError("map authority has an invalid snapshot")
        return epoch, revision, geometry, sec, nanosec

    def _request(self, objective, goal, authority):
        request = self.service_type.Request()
        request.mission_id = str((authority or {}).get("mission_id", ""))
        request.component_id = str(
            (authority or {}).get("component_id", self.component_id)
        )
        request.objective = {
            "navigate": self.service_type.Request.NAVIGATE,
            "return_home": self.service_type.Request.RETURN_HOME,
        }[objective]
        epoch, revision, geometry, sec, nanosec = self._snapshot(authority)
        request.map_epoch = epoch
        request.mapping_graph_revision = revision
        request.geometry_revision = geometry
        request.map_source_stamp.sec = sec
        request.map_source_stamp.nanosec = nanosec
        request.goal.position.x = goal["x"]
        request.goal.position.y = goal["y"]
        goal_z = float(goal.get("z", 0.0))
        if objective == "navigate" and not callable(
            getattr(self.bridge, "flight_navigate_goal", None)
        ):
            pose_z = 0.0
            map_pose = getattr(self.bridge, "map_pose", None)
            if callable(map_pose):
                try:
                    pose = map_pose() or {}
                    if "z" in pose and math.isfinite(float(pose["z"])):
                        pose_z = float(pose["z"])
                except Exception:
                    pass
            goal_z = max(pose_z - 0.75, min(pose_z + 0.75, goal_z))
        request.goal.position.z = goal_z
        request.goal.orientation.x = 0.0
        request.goal.orientation.y = 0.0
        request.goal.orientation.z = math.sin(goal.get("yaw", 0.0) / 2.0)
        request.goal.orientation.w = math.cos(goal.get("yaw", 0.0) / 2.0)
        return request

    @staticmethod
    def _identity_matches(request, response):
        for field in (
            "component_id",
            "map_epoch",
            "mapping_graph_revision",
            "geometry_revision",
        ):
            if getattr(response, field, None) != getattr(request, field, None):
                return False
        expected = request.map_source_stamp
        actual = getattr(response, "map_source_stamp", None)
        return (
            actual is not None
            and int(getattr(actual, "sec", -1)) == int(expected.sec)
            and int(getattr(actual, "nanosec", -1)) == int(expected.nanosec)
        )

    def _map_identity(self, authority):
        if not authority:
            return None
        return (
            str(authority.get("mission_id", "")),
            str(authority.get("component_id", self.component_id)),
            self.frame,
            *self._snapshot(authority),
        )

    def probe_route(self, requested):
        # Capture before resolving the goal and requesting its route: a
        # correction during planning must not relabel the goal or path.
        requested = deepcopy(requested)
        authority = deepcopy(self._authority() or {})
        identity = self._map_identity(authority)
        try:
            goal = self._goal_in_frame(requested, authority, "navigate")
        except (KeyError, TypeError, ValueError) as exc:
            return "failed", str(exc), None
        outcome, reason, plan = self._call_once(
            "navigate", goal, None, authority=authority
        )
        probe = (
            ObjectiveRouteProbe(requested, goal, identity, plan)
            if outcome == "ready"
            else None
        )
        return outcome, reason, probe

    def probe_home_route(self):
        """The route home as MGG would plan it now, without driving.

        The drone's battery budget needs the length of the global-graph route
        home every few seconds (drone scout §4.3). Returns (outcome, reason,
        plan) like probe_route.
        """
        authority = deepcopy(self._authority() or {})
        try:
            goal = self._goal_in_frame(
                self._home_goal(authority, self.home), authority, "return_home"
            )
        except (KeyError, TypeError, ValueError) as exc:
            return "failed", str(exc), None
        return self._call_once("return_home", goal, None, authority=authority)

    def _call_once(self, objective, goal, generation, deadline=None, *, authority=None):
        if authority is None:
            authority = self._authority() or {}
        request = self._request(objective, goal, authority)
        if not self._owns(generation):
            return "superseded", "", None
        if not self.client.wait_for_service(
            timeout_sec=min(self.timeout_s, max(0.0, self._remaining(deadline)))
        ):
            return "failed", "MGG objective service is unavailable", None
        try:
            future = self.client.call_async(request)
        except Exception as exc:
            return "failed", f"MGG objective request failed: {exc}", None
        end = min(
            time.monotonic() + self.timeout_s,
            deadline if deadline is not None else math.inf,
        )
        while not future.done() and time.monotonic() < end:
            if not self._owns(generation):
                future.cancel()
                return "superseded", "", None
            time.sleep(0.01)
        if not future.done():
            future.cancel()
            return "failed", "MGG objective request timed out", None
        if not self._owns(generation):
            return "superseded", "", None
        try:
            response = future.result()
        except Exception as exc:
            return "failed", f"MGG objective request failed: {exc}", None
        stale = getattr(self.service_type.Response, "STALE_REVISION", object())
        blocked = getattr(self.service_type.Response, "BLOCKED", object())
        if response.status == blocked:
            return (
                "blocked",
                str(getattr(response, "reason", "") or "MGG is not ready"),
                None,
            )
        if response.status == stale or not self._identity_matches(request, response):
            return "stale", "MGG returned a stale map identity", None
        departure = response.status == getattr(
            self.service_type.Response, "DEPARTURE_FIRST", DEPARTURE_FIRST_STATUS
        )
        continuation = response.status == getattr(
            self.service_type.Response, "CONTINUE_ROUTE", CONTINUE_ROUTE_STATUS
        )
        if continuation and (
            objective != "return_home"
            or not callable(getattr(self.bridge, "flight_home_goal", None))
        ):
            return (
                "failed",
                "route continuation is only supported for aerial return home",
                None,
            )
        if (
            not departure
            and not continuation
            and response.status != self.service_type.Response.SUCCEEDED
        ):
            reason = str(
                getattr(response, "reason", "") or "MGG objective was rejected"
            )
            return "failed", reason, None
        stamp = self.bridge.node.get_clock().now().to_msg()
        path = SimpleNamespace(
            header=SimpleNamespace(frame_id=self.frame, stamp=stamp),
            poses=[
                SimpleNamespace(header=SimpleNamespace(frame_id=self.frame), pose=pose)
                for pose in response.path
            ],
        )
        try:
            plan = planner_path(
                path, self.frame, self.planar_tolerance_m, self.max_inclination_rad
            )
        except (AttributeError, TypeError, ValueError) as exc:
            return "failed", f"MGG returned an unsupported path: {exc}", None
        if continuation:
            try:
                current = self.bridge.map_pose()
                xyz = tuple(float(current[k]) for k in ("x", "y", "z"))
                if self.frame != self.bridge.navigation_frame.lstrip("/"):
                    xyz = self._navigation_to_planning(
                        dict(zip(("x", "y", "z"), xyz)), authority
                    )
                if not all(math.isfinite(v) for v in xyz):
                    raise ValueError
            except (AttributeError, KeyError, TypeError, ValueError):
                return "failed", "no current 3D pose for route continuation", None
            start, end = plan.poses[0], plan.poses[-1]
            if (
                math.dist((start.x, start.y, start.z), xyz)
                > self.departure_start_tolerance_m
            ):
                return "failed", "route continuation does not start at the robot", None
            if math.dist((start.x, start.y, start.z), (end.x, end.y, end.z)) < 0.05:
                return "failed", "route continuation makes no endpoint progress", None
            with self._lock:
                previous = (
                    self._last_continuation_endpoint if generation is not None else None
                )
            if (
                previous is not None
                and math.dist(previous, (end.x, end.y, end.z)) < 0.05
            ):
                return "failed", "route continuation repeats the reached endpoint", None
            available = getattr(response, "home_route_length_available", False)
            if type(available) is not bool:
                return "failed", "invalid home route estimate availability", None
            estimate = None
            if available:
                estimate = getattr(response, "estimated_home_route_length_m", None)
                prefix_length = sum(
                    math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
                    for a, b in zip(plan.poses, plan.poses[1:])
                )
                if (
                    type(estimate) not in (int, float)
                    or not math.isfinite(estimate)
                    or estimate < 0
                    or estimate + 1e-8 < prefix_length
                ):
                    return "failed", "invalid estimated home route length", None
            plan = replace(
                plan,
                objective_continuation=True,
                estimated_home_route_length_m=estimate,
            )
            return "continuation", str(getattr(response, "reason", "")), plan
        if departure:
            # Only the leg to the refuge: it ends there, not at the goal.
            refused = self._departure_start_error(plan, authority)
            if refused:
                return "failed", refused, None
            reason = str(getattr(response, "reason", "") or "").strip()
            return "departure", reason or "MGG asked for a departure leg first", plan
        endpoint = plan.poses[-1]
        distance = (
            math.dist(
                (endpoint.x, endpoint.y, endpoint.z), (goal["x"], goal["y"], goal["z"])
            )
            if callable(getattr(self.bridge, "flight_home_goal", None))
            else math.hypot(endpoint.x - goal["x"], endpoint.y - goal["y"])
        )
        if distance > FULL_ROUTE_ENDPOINT_TOLERANCE_M:
            return "failed", "MGG whole route endpoint differs from objective", None
        return "ready", "", plan

    def _admit_departure(self, reason, generation, epoch):
        """Count one of this objective's departure legs: (outcome, reason).

        The leg is neither completion nor a failed attempt; one past
        MAX_DEPARTURE_LEGS fails the objective as a refused plan does. Only
        the owner counts, checked with the count: an answer for a replaced
        objective must not spend its successor's legs (claim_objective
        advances the generation before it resets the count).
        """
        with self._lock:
            if not self._owns(generation) or self._recovery_epoch != epoch:
                return "superseded", ""
            if self._departure_legs >= MAX_DEPARTURE_LEGS:
                return (
                    "failed",
                    "MGG asked for a third departure leg; at most "
                    f"{MAX_DEPARTURE_LEGS} per objective ({reason})",
                )
            self._departure_legs += 1
        self.bridge.node.get_logger().info(
            f"[{self.bridge.id}] objective: departing to refuge first ({reason})"
        )
        return "departure", reason

    def _call_until_ready(self, objective, goal, generation, deadline):
        """_call_once, waiting out BLOCKED answers until `deadline`; a
        planner still not ready then fails with its own reason."""
        while True:
            outcome, reason, plan = self._call_once(
                objective, goal, generation, deadline
            )
            if outcome != "blocked":
                return outcome, reason, plan
            if not self._owns(generation) or self._remaining(deadline) <= 0.0:
                return "failed", reason, None
            time.sleep(min(self.blocked_retry_s, self._remaining(deadline)))

    def _owns(self, generation):
        # None: a route probe, which drives nothing and is owned by no goal.
        return generation is None or generation == self.bridge._goal_generation

    @staticmethod
    def _remaining(deadline):
        return math.inf if deadline is None else max(0.0, deadline - time.monotonic())

    def claim_objective(
        self, objective, goal=None, explore_if_unknown=False, *, probe=None
    ):
        if objective not in ("navigate", "return_home"):
            raise ValueError(f"unsupported MGG objective {objective!r}")
        copied = deepcopy(goal) if isinstance(goal, dict) else None
        if probe is not None and (
            objective != "navigate"
            or probe.identity is None
            or probe.identity != self._map_identity(self._authority())
        ):
            probe = None
        explorer = getattr(self.bridge, "goal_exploration", None)
        # A new objective ends goal exploration, whoever claims it (operator
        # dispatch, a battery return, the exploration's own handoff, whose run
        # has already ended). Goal lock, then GoalExploration's lock; the
        # exploration is stopped before the claim's generation is taken.
        with self.bridge._goal_lock:
            if explorer is not None:
                explorer.stop_for_claim()
            generation = self.bridge.cancel_goal()
        with self._lock:
            self._objective_kind = objective
            self._objective_goal = copied
            self._active_route = None
            self._initial_claim_generation = generation
            self._planning_generation = generation
            self._nav_failure_reason = None
            self._nav_failure_generation = None
            self._controller_attempts = 0
            self._peer_stops = 0
            self._priority_waited_s = 0.0
            self._departure_legs = 0
            self._continuation_route = None
            self._continuation_seen = False
            self._last_continuation_endpoint = None
            self._continuation_deadline = (
                time.monotonic() + self.objective_execution_deadline_s
            )
            self._departure_route = None
            self._completed_route = None
            self._arrived_leg = None
        self.bridge.set_goal_pending_if_current(generation)
        return ObjectivePlanClaim(
            objective,
            copied,
            generation,
            explore_if_unknown=bool(explore_if_unknown) and objective == "navigate",
            probe=probe,
        )

    def execute_claimed(self, claim):
        if not isinstance(claim, ObjectivePlanClaim):
            raise TypeError("objective plan claim is required")
        with self._lock:
            # A claim executes once: its route keeps the claim's generation,
            # so ownership alone would let it be replayed.
            if self._initial_claim_generation != claim.generation or not self._owns(
                claim.generation
            ):
                return False
            self._initial_claim_generation = None
            epoch = self._recovery_epoch
        goal = claim.goal
        authority = self._authority() or {}
        probe = claim.probe
        if (
            probe is not None
            and claim.goal == probe.requested
            and probe.identity == self._map_identity(authority)
        ):
            goal = deepcopy(probe.goal)
        else:
            probe = None
            if claim.objective == "return_home":
                goal = self._home_goal(authority, goal or self.home)
            try:
                goal = self._goal_in_frame(goal, authority, claim.objective)
            except ValueError as exc:
                self._fail_if_current(str(exc), claim.generation)
                return False
        from adapters.local_execution import (
            flies_local_paths,
            ground_robot,
            local_executor,
        )

        if ground_robot(self.bridge) or flies_local_paths(self.bridge):
            try:
                tolerance_m = float(goal.get("tolerance_m", self.goal_tolerance_m))
                if not math.isfinite(tolerance_m) or tolerance_m < 0:
                    raise ValueError
            except (TypeError, ValueError, OverflowError):
                self._fail_if_current("invalid goal tolerance", claim.generation)
                return False
            # The local planner requests global guidance itself. Never execute
            # PlanObjective's whole route or a legacy DEPARTURE_FIRST leg.
            with self.bridge._goal_lock:
                if not self._owns(claim.generation):
                    return False
                executor = local_executor(self.bridge)
                session = executor.begin(
                    "FOLLOW_ROUTE",
                    claim.generation,
                    goal=goal,
                    tolerance_m=tolerance_m,
                    route=probe.plan.poses if probe is not None else (),
                )
                if session is None:
                    self._fail_if_current(executor.reason, claim.generation)
                    return False
                with self._lock:
                    self._objective_goal = deepcopy(goal)
                return True
        deadline = time.monotonic() + self.timeout_s
        for attempt in range(self.authority_replan_max_attempts + 1):
            if not self._owns(claim.generation):
                return False
            if probe is not None and attempt == 0:
                outcome, reason, plan = "ready", "", probe.plan
            else:
                outcome, reason, plan = self._call_until_ready(
                    claim.objective, goal, claim.generation, deadline
                )
            if outcome == "stale":
                authority = self._authority() or {}
                if claim.objective == "return_home":
                    goal = self._home_goal(authority, goal)
                try:
                    goal = self._goal_in_frame(goal, authority, claim.objective)
                except ValueError as exc:
                    self._fail_if_current(str(exc), claim.generation)
                    return False
                if attempt < self.authority_replan_max_attempts:
                    time.sleep(
                        min(
                            self.authority_replan_backoff_s,
                            self._remaining(deadline),
                        )
                    )
                    continue
                reason = "MGG objective map identity stayed stale"
                outcome = "failed"
            if outcome == "departure":
                outcome, reason = self._admit_departure(reason, claim.generation, epoch)
            if outcome not in ("ready", "departure", "continuation"):
                if outcome != "superseded" and not self._explore_instead(
                    claim, goal, reason
                ):
                    self._fail_if_current(reason, claim.generation)
                return False
            try:
                accepted = self.bridge.follow_path(
                    plan, expected_generation=claim.generation
                )
            except Exception as exc:
                self._fail_if_current(f"path execution failed: {exc}", claim.generation)
                return False
            if type(accepted) is not int or accepted != self.bridge._goal_generation:
                return False
            with self._lock:
                # A claim made since the check above owns the planner's
                # state: this route is superseded and must not clear it.
                if accepted != self.bridge._goal_generation:
                    return False
                self._clear_claim_if_current(claim.generation)
                self._objective_goal = deepcopy(goal)
                self._active_route = (accepted, plan)
                self._departure_route = plan if outcome == "departure" else None
                self._continuation_route = plan if outcome == "continuation" else None
                self._continuation_seen |= outcome == "continuation"
            return True
        return False

    def plan(self, objective, goal):
        claim = self.claim_objective(objective, goal)
        return self.execute_claimed(claim)

    def navigate(self, goal):
        return self.plan("navigate", goal)

    def return_home(self, goal=None):
        return self.plan("return_home", goal)

    def global_display_plan(self):
        with self._lock:
            active = self._active_route
            if active is None or active[0] != self.bridge._goal_generation:
                return None
            return active[1]

    def _start_controller_recovery(
        self, generation, hold_s=0.0, uncounted=False, charge_s=0.0, departed=False
    ):
        """Replan ``generation``'s route after ``hold_s``; an ``uncounted``
        peer recovery spends ``charge_s`` of priority waiting time,
        not a movement attempt, including across stale-plan retries. A
        ``departed`` one, after a departure leg reached its refuge, requests
        the objective at once, uncounted.
        True when this call started the recovery."""
        with self._lock:
            if self._recovery_thread is not None or not self._owns(generation):
                return False
            self._recovery_generation = generation
            self._controller_hold_s = hold_s
            self._controller_uncounted = uncounted
            self._controller_departed = departed
            if uncounted:
                self._priority_waited_s += charge_s
            self._controller_deadline = min(
                time.monotonic() + self.controller_replan_deadline_s,
                self._continuation_deadline if self._continuation_seen else math.inf,
            )
            worker = threading.Thread(
                target=self._controller_recovery_worker,
                args=(generation, self._recovery_epoch, departed),
                daemon=True,
            )
            self._recovery_thread = worker
            worker.start()
            return True

    def recovery_remaining(self, generation):
        """Whether this planner owns ``generation``'s route and can replan it.

        None when it does not own that route; otherwise whether a failure
        now would still get a replacement (asked before a tilt retreat).
        """
        with self._lock:
            active = self._active_route
            if active is None or active[0] != generation:
                return None
            return self._controller_attempts < self.controller_replan_max_attempts

    def _tilt_retreat_status(self, generation):
        """The bridge's tilt retreat for ``generation``, if any."""
        read = getattr(self.bridge, "tilt_retreat_status", None)
        status = read(generation) if callable(read) else None
        return status if isinstance(status, str) else None

    def _recovery_owns(self, generation, epoch):
        """The recovery of ``epoch`` still owns ``generation``'s goal."""
        return self._owns(generation) and self._recovery_epoch == epoch

    def _controller_recovery_worker(self, generation, epoch=None, after_leg=False):
        if epoch is None:
            epoch = self._recovery_epoch
        try:
            while self._recovery_owns(generation, epoch):
                retreat = self._tilt_retreat_status(generation)
                if retreat == "active":
                    # The bridge is backing out along its own track
                    # (adapters/tilt_retreat.py). Plan from where that ends,
                    # in a fresh window, as one counted attempt.
                    with self._lock:
                        self._controller_deadline = (
                            time.monotonic() + self.controller_replan_deadline_s
                        )
                    time.sleep(TILT_RETREAT_POLL_S)
                    continue
                if retreat == "terminal":
                    reason = getattr(self.bridge, "_nav_failure_reason", None)
                    self._fail_if_current(
                        str(reason or "tilt retreat reached the terminal tilt"),
                        generation,
                    )
                    return
                with self._lock:
                    departed = self._controller_departed
                    exhausted = (
                        not departed
                        and not self._controller_uncounted
                        and self._controller_attempts
                        >= self.controller_replan_max_attempts
                    )
                    deadline = self._controller_deadline
                    objective = self._objective_kind
                    goal = deepcopy(self._objective_goal)
                    hold, self._controller_hold_s = self._controller_hold_s, 0.0
                if exhausted:
                    # Reported without the planner lock: _fail_if_current
                    # takes the bridge goal lock, which objective dispatch
                    # holds while it claims (goal lock, then planner lock).
                    self._fail_if_current("controller recovery exhausted", generation)
                    return
                if self._remaining(deadline) <= 0.0:
                    self._fail_if_current("controller recovery timed out", generation)
                    return
                if not departed:
                    time.sleep(
                        min(
                            max(self.controller_replan_backoff_s, hold),
                            self._remaining(deadline),
                        )
                    )
                if not self._recovery_owns(generation, epoch):
                    return  # failed, or superseded, while this recovery held
                with self._lock:
                    if self._controller_departed:
                        self._controller_departed = False
                    elif not self._controller_uncounted:
                        self._controller_attempts += 1
                authority = self._authority() or {}
                if objective == "return_home":
                    goal = self._home_goal(authority, goal)
                try:
                    goal = self._goal_in_frame(goal, authority, objective)
                except ValueError as exc:
                    self._fail_if_current(str(exc), generation)
                    return
                outcome, reason, plan = self._call_until_ready(
                    objective, goal, generation, deadline
                )
                if outcome == "stale":
                    continue
                if outcome == "departure":
                    outcome, reason = self._admit_departure(reason, generation, epoch)
                if outcome == "superseded":
                    return
                if outcome not in ("ready", "departure", "continuation"):
                    self._fail_if_current(reason, generation)
                    return
                # Checked again under the bridge's goal lock, where a terminal
                # failure also advances the epoch: a failure reported while
                # this recovery slept or planned forbids its submission.
                accepted = self.bridge.follow_path(
                    plan,
                    expected_generation=generation,
                    pre_submit=lambda: self._recovery_epoch == epoch
                    and self._remaining(deadline) > 0,
                )
                if (
                    after_leg
                    and accepted is not None
                    and type(accepted) is not int
                    and self._recovery_owns(generation, epoch)
                ):
                    # Not accepted, and not superseded. The leg's success
                    # stays the bridge's status and is not taken again, so
                    # this recovery replans, counted, until its budget ends.
                    continue
                if (
                    type(accepted) is not int
                    or accepted != self.bridge._goal_generation
                ):
                    return
                with self._lock:
                    self._objective_goal = deepcopy(goal)
                    self._active_route = (accepted, plan)
                    self._departure_route = plan if outcome == "departure" else None
                    self._continuation_route = (
                        plan if outcome == "continuation" else None
                    )
                    self._continuation_seen |= outcome == "continuation"
                return
        finally:
            with self._lock:
                self._recovery_thread = None
                self._recovery_generation = None

    def _check_controller_result(self, now=None):
        # The route is read before the status: a success read afterwards is
        # that route's, or an earlier one's, never a later route's.
        with self._lock:
            active = self._active_route
            departed = active is not None and (
                active[1] is self._departure_route
                or active[1] is self._continuation_route
            )
        if active is None or active[0] != self.bridge._goal_generation:
            return
        if self.bridge.nav_status == "succeeded":
            with self._lock:
                self._nav_failure_reason = None
                self._nav_failure_generation = None
                if not departed:
                    self._completed_route = active[1]
            if departed:
                if active[1] is self._continuation_route:
                    endpoint = active[1].poses[-1]
                    with self._lock:
                        self._last_continuation_endpoint = (
                            endpoint.x,
                            endpoint.y,
                            endpoint.z,
                        )
                # At the refuge: the objective itself is still to come.
                with self._lock:
                    if self._arrived_leg is not active[1] and (
                        self._start_controller_recovery(active[0], departed=True)
                    ):
                        self._arrived_leg = active[1]
            return
        if self.bridge.nav_status != "failed":
            return
        reason = getattr(self.bridge, "_nav_failure_reason", None)
        # The bridge stopped this route for a peer robot: hold, then replan.
        yielding = is_peer_stop(reason)
        quiet_generation = getattr(self.bridge, "_nav_quiet_unknown_generation", None)
        quiet_for_goal = getattr(self.bridge, "_nav_quiet_unknown", False) is True and (
            type(quiet_generation) is not int or quiet_generation == active[0]
        )
        if yielding and quiet_for_goal:
            self._fail_if_current(
                f"controller failed without no-progress evidence: {reason}", active[0]
            )
            return
        if not (is_physical_no_progress_failure(reason) or yielding):
            self._fail_if_current(str(reason or "controller failed"), active[0])
            return
        with self._lock:
            if not self._owns(active[0]):
                return
            # Repeated ticks of the stopped route are not new peer stops,
            # even if this recovery's hold has just crossed the priority cap.
            if yielding and self._recovery_thread is not None:
                return
            # Waiting for a higher-id peer to depart first is not a failure,
            # within its own cap.
            hold = (
                peer_yield_hold_s(
                    self.bridge.id, yielded_peer(reason), self.peer_yield_hold_s
                )
                if yielding
                else 0.0
            )
            # The cap is charged the wait actually slept (the recovery's
            # first sleep: hold or backoff, within a fresh deadline); a wait
            # of nothing is an ordinary peer stop, never a physical attempt.
            effective = min(
                max(self.controller_replan_backoff_s, hold),
                self.controller_replan_deadline_s,
            )
            waiting_turn = (
                is_priority_wait(reason)
                and effective > 0.0
                and self._priority_waited_s < self.peer_priority_wait_max_s
            )
            peer_stop = yielding and not waiting_turn
            peer_exhausted = peer_stop and self._peer_stops >= self.peer_yield_max_total
            exhausted = (
                not yielding
                and self._controller_attempts >= self.controller_replan_max_attempts
            )
            if peer_exhausted:
                failure = f"objective blocked after {self._peer_stops + 1} peer stops: {reason}"
            elif exhausted:
                failure = str(reason or "controller made no progress")
            else:
                if (
                    self._start_controller_recovery(
                        active[0],
                        hold,
                        uncounted=yielding,
                        charge_s=effective if waiting_turn else 0.0,
                    )
                    and peer_stop
                ):
                    self._peer_stops += 1
                return
        # Failure takes the goal lock: never report it under the planner lock.
        self._fail_if_current(failure, active[0])

    def _follow_home(self):
        """Send a ground robot going home on to the home keyframe where the
        map places it now. The goal is in the planning frame, which drifts
        against the map; each loop closure on the way back moves the keyframe
        there, and a goal kept from the command ends the route at the drifted
        spot (fleet6-base-r1, 2026-11-14: the keyframe had moved up to 0.7 m
        when the robots stopped at the goal of the command)."""
        from adapters.local_execution import ground_robot, local_executor

        with self._lock:
            goal = self._objective_goal
            if self._objective_kind != "return_home" or goal is None:
                return
        if not ground_robot(self.bridge):
            return
        authority = self._authority()
        home = self._authority_home(authority)
        if home is None or home["frame_id"] != goal.get("frame_id"):
            return
        if math.hypot(home["x"] - goal["x"], home["y"] - goal["y"]) < HOME_MOVED_M:
            return
        executor = local_executor(self.bridge)
        if executor.retarget({**goal, **home}):
            with self._lock:
                self._objective_goal = {**goal, **home}

    def tick(self):
        zones = getattr(self, "terrain_exclusions", None)
        if zones is not None:
            zones.tick()  # Zone expiry, also without an Explore session.
        self._follow_home()
        with self._lock:
            active = self._active_route
            expired = (
                self._continuation_seen
                and active is not None
                and active[1] is not self._completed_route
                and time.monotonic() >= self._continuation_deadline
            )
        if expired and active is not None and self._owns(active[0]):
            self._fail_if_current("aerial home objective deadline expired", active[0])
            return
        self._check_controller_result()

    def decorate_state(self, state):
        decorated = dict(state)
        with self._lock:
            active = self._active_route
            objective = self._objective_kind
            goal = deepcopy(self._objective_goal)
            generation = self.bridge._goal_generation
            failure = (
                self._nav_failure_reason
                if self._nav_failure_generation == generation
                else None
            )
            planning = self._planning_generation == generation
            recovering = self._recovery_generation == generation
            # After a departure leg, a success in this state may be the leg's,
            # captured before the route that followed it: only the route's
            # own success, as the planner saw it, completes the objective.
            completion_seen = not (self._departure_legs or self._continuation_seen) or (
                active is not None and active[1] is self._completed_route
            )
        active_owned = active is not None and active[0] == generation
        owned = objective is not None and (planning or recovering or active_owned)
        final = {"failed", "cancelled", "estop"} | (
            {"succeeded"} if completion_seen else set()
        )
        if owned and decorated.get("nav_status") not in final:
            decorated["nav_status"] = "active"
            if goal is not None:
                decorated["goal"] = goal
        # While exploring toward a waypoint the planner cannot route to yet, keep
        # showing that waypoint as the robot's goal.
        exploring_to = getattr(
            getattr(self.bridge, "goal_exploration", None), "display_goal", None
        )
        if isinstance(exploring_to, dict):
            decorated["goal"] = exploring_to
        if decorated.get("nav_status") == "failed":
            reason = failure or decorated.get("nav_failure_reason")
            if reason:
                decorated["nav_failure_reason"] = str(reason)[
                    :MAX_NAV_FAILURE_REASON_LENGTH
                ]
        else:
            decorated.pop("nav_failure_reason", None)
        return decorated

    def _explore_instead(self, claim, goal, reason):
        """Hand a navigate goal refused for an explorable reason to exploration."""
        from adapters.goal_exploration import is_explorable_refusal

        explorer = getattr(self.bridge, "goal_exploration", None)
        if (
            not claim.explore_if_unknown
            or explorer is None
            or not is_explorable_refusal(reason)
            or not self._owns(claim.generation)
        ):
            return False
        with self._lock:
            # A claim made since the check above owns the planner's state.
            if not self._owns(claim.generation):
                return False
            self._clear_claim_if_current(claim.generation)
        # Planner lock released: GoalExploration takes the goal lock and its
        # own lock, which come before the planner lock.
        return explorer.begin(claim.goal, goal, expected_generation=claim.generation)

    def _clear_claim_if_current(self, generation):
        """Clear `generation`'s claim, not a newer one made meanwhile; the
        caller holds the planner lock."""
        if self._initial_claim_generation == generation:
            self._initial_claim_generation = None
        if self._planning_generation == generation:
            self._planning_generation = None

    def _fail_if_current(self, message, generation):
        stop_retreat = getattr(self.bridge, "stop_tilt_retreat", None)
        if callable(stop_retreat):
            # A tilt retreat served this goal's recovery; it stops, with a
            # zero Twist, before the failure is reported.
            stop_retreat({generation}, "navigation failed")
        # The goal lock spans the generation check and the cleanup: a
        # replacement claimed in between would otherwise have its claim
        # cleared. Goal lock, then planner lock, as objective dispatch takes
        # them; no caller may hold the planner lock here.
        with self.bridge._goal_lock:
            failed = self.bridge.set_nav_status_if_current(generation, "failed")
            if failed:
                if not getattr(
                    getattr(self.bridge, "exploration", None), "active", False
                ):
                    if getattr(self.bridge, "mode", None) == "nav":
                        self.bridge.mode = "idle"
                    self.bridge.goal = None
                    self.bridge.planned_path = []
                self._recovery_epoch += 1
                with self._lock:
                    self._nav_failure_reason = str(message).strip()[
                        :MAX_NAV_FAILURE_REASON_LENGTH
                    ]
                    self._nav_failure_generation = generation
                    self._active_route = None
                    self._departure_route = None
                    self._planning_generation = None
                    self._initial_claim_generation = None
        if failed:
            logger = self.bridge.node.get_logger()
            logger.warning(f"[{self.bridge.id}] {message}")


def configure_objective_planning(bridge):
    config = (bridge.cfg or {}).get("planning") or {}
    backend = str(
        config.get("backend") or (bridge.cfg or {}).get("planning_backend") or ""
    ).lower()
    bridge.objective_planner = (
        MggObjectivePlanning(bridge, config) if backend == "mgg" else None
    )
    if bridge.objective_planner is not None:
        from adapters.terrain_exclusions import shared_terrain_exclusions

        # A navigate or return-home trip is recorded too (the bridge records
        # it); exploration shares this instance when it is configured.
        bridge.objective_planner.terrain_exclusions = shared_terrain_exclusions(bridge)
    bridge.goal_exploration = None
    exploration = getattr(bridge, "exploration", None)
    from adapters.local_execution import flies_local_paths, ground_robot

    if (
        bridge.objective_planner is not None
        and exploration is not None
        and not ground_robot(bridge)
        and not flies_local_paths(bridge)
    ):
        from adapters.goal_exploration import GoalExploration

        try:
            bridge.goal_exploration = GoalExploration(
                bridge, bridge.objective_planner, exploration, config
            )
        except ImportError as exc:
            # An mgg_msgs older than set_exploration_target: goals without a
            # known route fail as before.
            bridge.node.get_logger().warning(
                f"[{bridge.id}] explore-to-goal unavailable: {exc}"
            )
