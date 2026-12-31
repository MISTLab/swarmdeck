"""The simulated drone's adapter (drone scout design §3.2, §4).

A DroneBridge is a RobotBridge whose full-path controller is EGO-Planner
instead of Nav2. MGG's paths arrive through the same PCI external-execution
loop as for the ground robots; each is handed to EGO as a sequence of goals
(adapters.ego_route), with the same goal ownership, progress and failure
conventions. The flight itself (take-off, landing, battery, return, recharge)
is decided by adapters.flight_supervisor and carried out here: adapter
setpoints and arming go to the setpoint bridge and the ARGoS bridge; EGO's
goals and cancels go to EGO.

Teleoperation flies the drone (§5): a drive command moves the adapter
setpoint forward along the heading, turns it, and climbs or descends it
(Move up / Move down), through adapters.drone_teleop, only while `flying`.
A zero drive -- the operator letting go, the drive deadman, the link
watchdog -- hovers it in place, and an operator stop hovers too. Only a
touchdown disarms it.

A lost operator link stops teleop only, as for the ground robots: the
inherited link watchdog and `stop_teleop` (a dropped server connection) end
teleop through `drive(0, 0)`, which hovers. Scouting, a route to a goal, a
take-off, a return and a landing (every battery-triggered action included)
carry on out of contact.

Routes: EGO is handed the first goal only once the setpoint relay follows
EGO, so the relay's trajectory gate cannot drop EGO's answer to it; a relay
still `waiting` for a trajectory after SETPOINT_WAITING_TIMEOUT_S (EGO's
startup handshake aside) fails the route for replanning. A cancelled or
finished route cancels EGO (an emergency stop in EGO) and holds the drone
where it is. Progress is supervised in 3D by EgoRoute (0.5 m in 20 s); the
ground robots' XY route watchdog is not used, as it cannot see a climb.

The fleet (the frontier auction): a drone leaves it whenever the supervisor
says so (a landing, a return, "Explore here"), releasing its claims at once,
SwarmDeck's and MGG's (`leave_fleet`). It starts on the pad, out of it. It
rejoins at the end of a take-off, at the end of "Explore here", and otherwise
only when it explores again while flying: an operator Explore, or the
supervisor's automatic resume. An operator stop, a refused landing or a
stalled one leaves it hovering out of the auction until then.

MGG is told three settings, each reconciled level-triggered against the
configuration MGG publishes (adapters.planner_config): whether the drone is
in the fleet, the "Explore here" region and its target. The target is the robot's
one (adapters.exploration_target), shared with explore-to-goal. MGG is also
told the flight state (`mgg/flight_state`, latched first thing, so that a
planner starting while the drone is on its pad lifts its home to take-off
height) and, while flying, the battery reach (`mgg/flight_reach_m`), which
caps its tour and bids.

"Explore here" (design section 3.5): the drone leaves the fleet and MGG
explores only the box around the clicked point, toward it. Explored, the
drone rejoins and scouts again; `resume_scouting` ends it early. A stop, a
landing or a return ends it; so does anything else that stops the
exploration (an operator goal, MGG refusing), without scouting.

The supervisor's climb rate is the world vertical speed of the odometry,
low-pass filtered (CLIMB_FILTER_TAU_S); odometry older than
ODOMETRY_STALE_S gives none, which never counts as a touchdown.

Threads and locks ("Explore here" and the fleet):
- Threads. The ROS thread (adapter_sim spins one EventsExecutor) runs every
  subscription callback -- odometry, EGO, exploration's command_path and
  status, planner_config_state -- every timer (_flight_tick, _ego_tick, the
  watchdogs, exploration's and explore-to-goal's ticks) and the service
  futures' done callbacks. The session's asyncio thread runs most operator
  commands (cancel, drive, stop, the takeover hook); its executor workers
  run flight_command, objective claims and plans. _fly_home and the home
  probe run on threads of their own.
- The RegionTask (self._region) and its companions (_start_retry,
  _awaited_since, _region_active, in_fleet) belong to _goal_lock (an RLock).
  Every transition happens with it held: flight_command and objective_claimed
  on a worker, exploration_taken_over on the asyncio thread (with the
  exploration stop, session._take_exploration_over), _flight_tick and
  _finish_route on the ROS thread (goal_lock_if_free: a tick that cannot
  take it skips), stop().
- Exploration's end record -- active, awaiting_terminal, the end count and
  the latest end with its freshness -- belongs to the exploration's
  _end_lock; its callbacks and any stop() change it in one step, and the
  bridge reads it only as one ExplorationEnds (end_state()).
- MGG's configuration belongs to the PlannerConfigObserver's lock; its
  callback replaces one immutable PlannerConfig, and the bridge and the
  reconcilers read it only as that snapshot. Whatever is judged together
  (a region held, the generation it was held at, a plan's generation) is
  judged from one snapshot.
- Each Reconciler and the ExplorationTarget have their own lock; the target
  judges its owner and MGG's state together (released_by, is_confirmed).
The rule: every RegionTask transition happens under _goal_lock and reads
only snapshots (end_state(), snapshot()) of what other threads change.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import itertools
import math
import json
import os
from pathlib import Path
import threading
import time

import numpy as np

from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, Float64, String

from adapter_sim import RobotBridge
from adapters.drone_battery import NO_ACTION, DroneBattery, flight_reach_m
from adapters.drone_config import (
    DroneConfig,
    DWELL_CLEARANCE_M,
    MIN_SCOUT_BAND_WIDTH_M,
    SCOUT_BAND_MARGIN_M,
)
from adapters.drone_teleop import TELEOP_RELEASE_S, TELEOP_STOP_S
from adapters.drone_teleop import TeleopSetpoint, teleop_command
from adapters.scouting_exclusions import FAILED_SITE_REACH_M, shared_scouting_exclusions
from adapters.drone_retreat import BREADCRUMBS, ESCAPE, VERTICAL, BreadcrumbRetreat
from adapters.drone_blocked import (
    BLOCKED_RESTART_S,
    HOLD,
    RETRY,
    RETURN,
    BlockedExplorationRetry,
)
from adapters.ego_health import (
    EGO_NODE_NAME as EGO_NODE_NAME,
    EgoHealth,
    ego_node_namespace,
)
from adapters.ego_link import LegacyEgoLink, OrderedEgoLink, SequenceStore
from adapters.ego_route import ARRIVED, EGO_STARTING, FAILED, NEXT, EgoRoute
from adapters.ego_route import EGO_NO_REPLAN_M, MAX_GOAL_RESENDS
from adapters.ego_route import EGO_EXECUTING, EGO_SETTLED_MPS, EGO_WAITING
from adapters.ego_route import lookahead_distance_m
from adapters.ego_route import ego_waypoints, plan_cruise_equivalent_m
from adapters.flight_state import (
    AIRBORNE,
    EMERGENCY_LANDING,
    FLYING,
    LANDED,
    LANDING,
    RETURNING,
)
from adapters.planner_config import Reconciler, planner_config_for, same
from adapters.drone_config import LANDING_SITE_BELOW_M
from adapters.flight_supervisor import (
    EGO_DOWN_REASON,
    LANDING_SITE_TOLERANCE_M,
    Arm,
    CancelRoute,
    FlightInputs,
    FlightSupervisor,
    FlyHome,
    Hold,
    LeaveFleet,
    Notice,
    RejoinFleet,
    StartExploration,
    StopExploration,
)
from adapters.drone_diagnostics import (
    WALL_REFUSAL_PREFIX,
    WALL_REFUSAL_EVENT_BYTES,
    WALL_REFUSAL_RUN_BYTES,
    WALL_REFUSAL_PERIOD_S,
)
from adapters.drone_clearance import (
    ObstacleCells,
    clear_route,
    clearance_details_at,
    cut_route,
    first_wall_crossing,
    first_narrow_run_crossing,
    level_approach_clear,
    takeoff_space_clear,
    without_peer_bodies,
    wall_clearance_at,
    wall_escape,
    APPROACH_MARGIN_M,
)
from adapters.landing_ground import (
    GroundPatchMap,
    LandingCheck,
    landing_check,
    nearest_safe_site,
)
from adapters.ray_clearing import cast_rays
from adapters.landing_ground import space_above_clear, takeoff_clearance_radius
from adapters.runtime import cloud_xyz, goal_lock_if_free
from spawn_fleet import DEFAULT_ROBOT_PROFILE, robot_spec

SOURCE_ADAPTER = "adapter"
SOURCE_EGO = "ego"
# swarmdeck_sim/nodes/drone_path_follower.py, flying MGG's local paths.
SOURCE_FOLLOWER = "follower"
HOME_PROBE_PERIOD_S = 5.0
OBJECTIVES_REMEMBERED = 8
# The relay `waiting` this long for EGO's first trajectory of a route (outside
# EGO's startup handshake) fails the route: EGO plans in under 3 s.
SETPOINT_WAITING_TIMEOUT_S = 5.0
SETPOINT_WAITING_REASON = (
    "trajectory failed: no EGO-Planner trajectory reached the drone within "
    "{seconds:.0f} s; replanning"
)
ODOMETRY_STALE_S = 0.5
# An occupied start (diag-drone4 §2): the retreat along the crumbs, then,
# if it stops short, a climb straight up of this much where the height band
# and the space above allow it (_vertical_escape_top); then a fresh plan.
# Either way the route fails for replanning: recovery is automatic.
VERTICAL_ESCAPE_M = 0.5
# Without room to climb, an occupied start's drone moves this far straight
# away from the seen cells within OCCUPIED_ESCAPE_TOUCH_M (EGO's 0.3 m
# inflation plus half an adapter cell, to cell centres, plus margin), when
# that leaves them all (drone_clearance.wall_escape). Run fleet24: with no
# recent corridor and no room above, the drone hovered for 20 minutes.
OCCUPIED_ESCAPE_TOUCH_M = 0.5
OCCUPIED_ESCAPE_M = 0.8
# A climb is judged, and goes on, only on a scan at most this old: fresh
# odometry does not make obstacles freshly observed (review r0 #3). The
# lidar scans at 10 Hz.
SCAN_STALE_S = 0.5
RETREAT_COMPLETE_REASON = (
    "trajectory failed: occupied start, bounded retreat complete; replanning"
)
RETREAT_CLIMBED_REASON = (
    "trajectory failed: occupied start, the retreat stopped ({why}) and the "
    "drone climbed {climb:.1f} m; replanning"
)
RETREAT_ESCAPED_REASON = (
    "trajectory failed: occupied start, the retreat stopped ({why}) and the "
    "drone moved {moved:.1f} m away from the walls round it; replanning"
)
RETREAT_HOVERING_REASON = (
    "trajectory failed: occupied start, the retreat stopped ({why}){then}; "
    "replanning from the hover"
)
# After an occupied start at P (diag-drone4 §5 D5: the retry in run drone-r2
# flew over the same parked Spot 1.4 s after restarting), a scouting route
# is refused before flight when it ends within OCCUPIED_START_TARGET_BAN_M
# of P, or when its planned path enters the cylinder of
# OCCUPIED_START_PATH_BAN_M horizontally and vertically around P (EGO's
# 0.25 m inflation plus the drone's 0.25 m radius): over P by more than
# that is allowed, and so is leaving the cylinder from within it. Until a
# scouting route succeeds, or for OCCUPIED_START_BAN_S. Operator goals and
# the way home are never refused.
OCCUPIED_START_TARGET_BAN_M = 1.5
OCCUPIED_START_PATH_BAN_M = 0.5
OCCUPIED_START_BAN_S = 60.0
OCCUPIED_START_TARGET_REASON = (
    "route refused before flight: it ends {distance:.1f} m from the occupied "
    "start {age:.0f} s ago at ({x:.1f}, {y:.1f}, {z:.1f}); replanning"
)
OCCUPIED_START_PATH_REASON = (
    "route refused before flight: its planned path passes {distance:.1f} m from "
    "the occupied start {age:.0f} s ago at ({x:.1f}, {y:.1f}, {z:.1f}); replanning"
)
# A scouting route's last EGO goal, where the drone dwells, is moved at least
# this far from lidar-seen walls (drone_clearance); the goals it passes keep
# the footprint budget (DroneConfig.pass_clearance_m, lane drone-door).
WALL_CLEARANCE_M = DWELL_CLEARANCE_M
# A home landing site is on the pad's level: within the landing check's
# flatness tolerance of the ground the drone took off from there.
HOME_LEVEL_TOLERANCE_M = 0.1
# A landing away from home (critical, or once the battery no longer covers
# the return) keeps the drone's footprint at least this far from a fresh peer
# position: a Spot's half-length (0.55 m) with margin.
PEER_LANDING_CLEARANCE_M = 1.0
# Flying or returning, the fallback landing site where the drone is is looked
# up this often whatever the battery, and cached (review r1 of
# return-persist): the supervisor budgets its landing before any warning.
FALLBACK_SITE_PERIOD_S = 1.0
# A scouting route cut before a seen wall with less than this left is
# refused unflown: the hop would not see more than the drone sees now.
MIN_CUT_ROUTE_M = 1.0
UNFLOWN_WALL_REASON = (
    "route refused before flight: its planned path runs into a wall the "
    "drone has seen {distance:.1f} m along it; replanning"
)
# The departure rule (lane drone-door): a route starting inside the
# pass-through budget of a seen wall must leave it, its clearance strictly
# increasing; along or into the wall it is refused.
# A route refused by the departure rule is replaced by a hop this long
# straight away from the wall (drone_clearance.wall_escape), when one leaves.
WALL_ESCAPE_M = 0.6
UNFLOWN_DEPARTURE_REASON = (
    "route refused before flight: it starts {clearance:.2f} m from a wall the "
    "drone has seen (inside its {budget:.2f} m budget) and does not move away "
    "from it; replanning"
)
# EGO-Planner's node is looked up in the ROS graph (adapters/ego_health.py)
# only once its heartbeat (at most 1.25 s apart) is this late, and at most
# every EGO_GRAPH_PERIOD_S.
EGO_GRAPH_LATE_S = 1.5
EGO_GRAPH_PERIOD_S = 1.0
# Camera goals back off on the approach ray before sampling the safe band.
CAMERA_GOAL_CLEARANCE_M = 0.2
CAMERA_TOP_TOLERANCE_M = 0.15
DRONE_GOAL_ABOVE_SURFACE_M = 1.0
NO_SAFE_HEIGHT_AT_GOAL = "no safe height at the goal"
# A navigate endpoint's height change is logged beyond this (not per replan).
NAVIGATE_CLAMP_LOG_M = 0.05
# The level the drone is on (drone_bridge._level_from_scan): the highest
# surface of this scan below its underside, at most the band's top plus
# LEVEL_DEPTH_MARGIN_M below it, within the band's top plus
# LEVEL_RADIUS_MARGIN_M horizontally (the lidar looks 45 degrees down, so a
# floor that deep shows that far out), made of at least LEVEL_MIN_RETURNS
# returns within LEVEL_SURFACE_M of each other.
LEVEL_DEPTH_MARGIN_M = 0.5
LEVEL_RADIUS_MARGIN_M = 1.0
LEVEL_MIN_RETURNS = 3
LEVEL_SURFACE_M = 0.1
# ... spread floor-like: twice the standard deviation of their XY along the
# minor principal axis at least this (a wall's slice is a line).
LEVEL_MIN_SPREAD_M = 0.3
CLIMB_FILTER_TAU_S = 0.5
# The reach sent to MGG: rounded down to whole REACH_STEP_M (each change makes
# MGG solve its tour again), and sent again every REACH_REFRESH_S.
REACH_STEP_M = 5.0
REACH_REFRESH_S = 2.0
EXPLORE_REGION = "explore_region"
# Exploration states that end "Explore here" with the region explored.
REGION_EXPLORED = ("complete", "locally_exhausted")
# "Explore here" waits this long for MGG to hold the region and target, then
# for exploration to start, before it is refused and rolled back; and this
# long for MGG to clear the region before scouting resumes.
REGION_CONFIRM_WAIT_S = 5.0
EXPLORATION_START_WAIT_S = 5.0
# A completion waits this long for MGG's state to show the plan behind it
# used the region (the two come on different topics); then it is stale.
COMPLETION_CATCH_UP_S = 2.0
# After MGG's empty path, its terminal status is awaited this long before
# exploration may start again without it.
TERMINAL_STATUS_WAIT_S = COMPLETION_CATCH_UP_S
REGION_CLEAR_WAIT_S = 10.0
# A refused exploration start is tried again after a backoff doubling from
# the first value up to the second.
START_RETRY_S = (0.5, 4.0)
RESETTING, STARTING, RUNNING, ENDING = "resetting", "starting", "running", "ending"


def _region_value(active: bool, low, high):
    """The region as MGG's region request carries it."""
    return (True, tuple(low), tuple(high)) if active else (False, None, None)


@dataclass
class RegionTask:
    """An "Explore here" in progress (_region_step)."""

    center: tuple[float, float, float]
    box: tuple
    rejoin_on_rollback: bool
    # Scouting ran when the task began: a rollback resumes it.
    resume_on_rollback: bool = False
    phase: str = STARTING
    # When the phase gives up waiting (monotonic seconds), if it does.
    deadline: float | None = None
    # (incarnation, generation) of MGG's configuration when it was first
    # seen holding the region and target: a completion counts only if MGG
    # planned under it (last_plan_generation >= generation).
    applied: tuple[int, int] | None = None
    # Exploration's `ended` count already dealt with.
    ends_seen: int = 0
    # A completion waiting (until then, monotonic seconds) for MGG's state
    # to show it was planned under the region.
    completion_wait: float | None = None
    # Ending: once MGG shows the region cleared, "scouting" (back to the
    # fleet and scouting), or "restore" (a rollback: the fleet and scouting
    # only as they were before the task).
    after_clear: str = "scouting"


def centre_problem(goal) -> str | None:
    """What is wrong with an "Explore here" point before it is resolved, or
    None. The point (a navigate goal, or its `component_goal`) needs a
    finite x and y; z may be left out (a 2-D click keeps the drone's
    altitude) but not given as anything but a finite number. The resolver
    would fill a missing y with 0."""
    if not isinstance(goal, dict):
        return "no point was given"
    point = goal.get("component_goal", goal)
    if not isinstance(point, dict):
        return "no point was given"
    for key in ("x", "y", "z"):
        if key not in point:
            if key == "z":
                continue
            return f"the point has no {key}"
        value = point[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f"the point's {key} is not a number"
        if not math.isfinite(value):
            return f"the point's {key} is not finite"
    return None


def region_box(center, half_extent_m, below_m, above_m):
    """The "Explore here" box around the clicked point: +/- half_extent_m
    horizontally, below_m down and above_m up (the drone config's defaults,
    validated there). None for a non-finite point."""
    if not all(math.isfinite(v) for v in center):
        return None
    x, y, z = center
    half = half_extent_m
    return (
        (x - half, y - half, round(z - below_m, 6)),
        (x + half, y + half, round(z + above_m, 6)),
    )


class ClimbRateFilter:
    """Exponential low-pass filter of the vertical speed, time constant
    `tau_s`; a gap longer than `stale_s` restarts it at the new sample."""

    def __init__(
        self, tau_s: float = CLIMB_FILTER_TAU_S, stale_s: float = ODOMETRY_STALE_S
    ) -> None:
        self.tau_s = tau_s
        self.stale_s = stale_s
        self.value: float | None = None
        self._at: float | None = None

    def update(self, now: float, sample: float) -> float:
        dt = None if self._at is None else now - self._at
        if self.value is None or dt is None or dt > self.stale_s or dt < 0.0:
            self.value = sample
        else:
            self.value += (1.0 - math.exp(-dt / self.tau_s)) * (sample - self.value)
        self._at = now
        return self.value


def world_velocity(orientation, linear):
    """The body-frame twist `linear` in the odometry frame, or None if not finite."""
    qw, qx, qy, qz = orientation.w, orientation.x, orientation.y, orientation.z
    vx, vy, vz = linear.x, linear.y, linear.z
    if not all(math.isfinite(v) for v in (qw, qx, qy, qz, vx, vy, vz)):
        return None
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if norm < 1e-9:
        return None
    qw, qx, qy, qz = qw / norm, qx / norm, qy / norm, qz / norm
    return (
        (1 - 2 * (qy * qy + qz * qz)) * vx
        + 2 * (qx * qy - qw * qz) * vy
        + 2 * (qx * qz + qw * qy) * vz,
        2 * (qx * qy + qw * qz) * vx
        + (1 - 2 * (qx * qx + qz * qz)) * vy
        + 2 * (qy * qz - qw * qx) * vz,
        2 * (qx * qz - qw * qy) * vx
        + 2 * (qy * qz + qw * qx) * vy
        + (1 - 2 * (qx * qx + qy * qy)) * vz,
    )


def _finite_or_none(value: float, digits: int = 3) -> float | None:
    return round(float(value), digits) if math.isfinite(value) else None


def _floor_height(points: np.ndarray) -> float | None:
    """The height of the highest floor among `points`: the top window of
    LEVEL_SURFACE_M height (sliding, one per return, so an unrelated return
    cannot split a floor) holding at least LEVEL_MIN_RETURNS returns whose
    XY spread is floor-like, not a wall's line in any direction: twice the
    standard deviation along their minor principal axis is at least
    LEVEL_MIN_SPREAD_M. The height is the window's median. None if none.
    Every window at once from prefix sums: O(n log n)."""
    order = np.argsort(points[:, 2])
    z = points[order, 2]
    xy = points[order, :2] - points[:, :2].mean(axis=0)
    starts = np.searchsorted(z, z - LEVEL_SURFACE_M, side="right")
    ends = np.arange(1, len(z) + 1)
    counts = ends - starts

    def window_sums(values):
        prefix = np.concatenate([[0.0], np.cumsum(values)])
        return prefix[ends] - prefix[starts]

    x, y = xy[:, 0], xy[:, 1]
    n = np.maximum(counts, 1)
    mx, my = window_sums(x) / n, window_sums(y) / n
    vxx = window_sums(x * x) / n - mx * mx
    vyy = window_sums(y * y) / n - my * my
    vxy = window_sums(x * y) / n - mx * my
    minor = (vxx + vyy) / 2.0 - np.sqrt(((vxx - vyy) / 2.0) ** 2 + vxy * vxy)
    spread = 2.0 * np.sqrt(np.maximum(minor, 0.0))
    good = np.nonzero((counts >= LEVEL_MIN_RETURNS) & (spread >= LEVEL_MIN_SPREAD_M))[0]
    if not len(good):
        return None
    top = int(good[-1])
    return float(np.median(z[starts[top] : top + 1]))


def _enters_cylinder(path, centre, radius_m: float, step_m: float = 0.05):
    """The horizontal distance from `centre` at which `path` enters the
    vertical cylinder of `radius_m` and half-height `radius_m` around it,
    or None when it never does. A path that starts inside may leave it
    (moving no closer); coming back in, or closer while inside, enters."""
    cx, cy, cz = centre

    def inside(q):
        return math.hypot(q[0] - cx, q[1] - cy) < radius_m and abs(q[2] - cz) < radius_m

    leaving = bool(path) and inside(path[0])
    nearest = math.dist(path[0], centre) if path else math.inf
    for a, b in zip(path, path[1:]):
        steps = max(1, math.ceil(math.dist(a, b) / step_m))
        for i in range(1, steps + 1):
            q = tuple(u + (v - u) * i / steps for u, v in zip(a, b))
            if not inside(q):
                leaving = False
                continue
            distance = math.dist(q, centre)
            if not leaving or distance < nearest - step_m:
                return math.hypot(q[0] - cx, q[1] - cy)
            nearest = min(nearest, distance)
    return None


def _released(before: float, now: float) -> bool:
    return abs(before) > 1e-3 and abs(now) <= 1e-3


class DroneBridge(RobotBridge):
    # adapters.session passes a drive's `vertical` speed to this bridge only.
    drives_vertically = True
    LOCAL_FENCE_LIMITS = {
        "max_speed_mps": 3.0,
        "deceleration_mps2": 3.0,
        "latency_s": 0.2,
        "qualified": True,
    }

    def __init__(
        self, node, robot_id, http_url, platform=None, *, fleet_cfg=None, **kwargs
    ):
        ns = f"/{robot_id}"
        # First of all, before anything that could let MGG start planning:
        # the drone starts on its pad, landed (the supervisor's first state).
        # A planner whose first odometry arrives after this lifts its home to
        # take-off height (Task 17). One whose odometry wins seeds home at
        # the pad, unlifted.
        self.pub_flight_state = node.create_publisher(
            String,
            f"{ns}/mgg/flight_state",
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )
        self.pub_flight_state.publish(String(data=LANDED))
        self._flight_state_sent = LANDED
        # Before the base sets up exploration, which follows its planner.
        spec = robot_spec(platform or DEFAULT_ROBOT_PROFILE)
        self.flight_config = DroneConfig.from_session(
            fleet_cfg, spec.flight, spec.footprint_radius, spec.base_height
        )
        super().__init__(node, robot_id, http_url, platform, **kwargs)
        self.is_aerial = True
        self.cbf_radius_m = max(0.35, float(self.flight_config.footprint_radius_m))
        shared_scouting_exclusions(self)
        self.lidar_z = spec.lidar_z
        self.battery_model = DroneBattery(
            self.flight_config.battery, self.flight_config.cruise_mps
        )
        self.supervisor = FlightSupervisor(
            self.flight_config, self.battery_model, time.monotonic()
        )
        self.ground = GroundPatchMap()
        self.obstacles = ObstacleCells()
        # EGO goals left short of WALL_CLEARANCE_M (drone_clearance).
        self.clearance_unresolved = 0
        # The ground last seen under or near the drone: the level it flies
        # over now, for scouting goals over ground not yet seen.
        self._level_ground: float | None = None
        self._latest_points = None
        # When the latest usable (non-empty) scan arrived.
        self._latest_points_at: float | None = None
        self._ego_state: str | None = None
        self._retreat = BreadcrumbRetreat()
        # Why the retreat along the crumbs stopped, while the drone climbs.
        self._retreat_stop_reason: str | None = None
        # Observability (diag-drone4 §5 G3), in the flight telemetry: the
        # occupied starts handled, and the seconds EGO waited short of a
        # route's goal, since the adapter started (flight_counters).
        self._occupied_starts = 0
        self._short_of_goal_s = 0.0
        self._settling_s = 0.0
        self._route_counters = dict(
            clearance_refusals=0,
            failed_sites=0,
            arrival_d2=0,
            arrival_0_5m=0,
            arrival_stopped_short=0,
            intermediate=0,
            ego_resends=0,
            ego_handshake_resends=0,
            # Lane drone-smooth: next routes asked for while a route was
            # flown, those that took over without a stop, those not flown
            # (refused, EGO down) and those ending at the same target.
            lookahead_requests=0,
            continuations=0,
            continuations_refused=0,
            continuations_same_target=0,
        )
        self._last_ego_event = None
        # (point, when) of the last occupied start, while scouting routes
        # keep away from it (OCCUPIED_START_*_BAN).
        self._occupied_start_ban: tuple[tuple, float] | None = None
        self._armed = False
        self._colliding = False
        self._setpoints_lost = False
        self._velocity = (0.0, 0.0, 0.0)
        self._climb_filter = ClimbRateFilter()
        self._climb_mps = 0.0
        self._odom_at: float | None = None
        self._setpoint_status: str | None = None
        self._waiting_since: float | None = None
        self._last_landed_clear: tuple[float, bool] | None = None
        # Blocked exploration while airborne: retry, then return.
        self._blocked_retry = BlockedExplorationRetry(
            self.flight_config.blocked_hold_s, int(self.flight_config.blocked_retries)
        )
        # The operator-takeover epoch (review r4 I1 ruling): every operator
        # command bumps it, before anything else (note_operator_command, from
        # the adapter session's dispatch; Stop also here); the adapter's own
        # actions (exploration's start and stop, empty paths, MGG's status,
        # route cancels, holds) never do. Automatic blocked-exploration
        # recovery belongs to the epoch it began in.
        self._operator_epochs = itertools.count(1)
        self.operator_epoch = 0
        self._blocked_epoch: int | None = None
        # The block an established hold is for (its policy key).
        self._blocked_hold_block = None
        # An automatic restart under way: until when it may take to start
        # exploration, exploration's end count when it was asked for, and
        # the operator-takeover epoch it belongs to (review r4 I1).
        self._blocked_restart: tuple[float, int, int] | None = None
        # Automatic restarts that did not start: each a block of its own;
        # the last one's exploration end count and goal generation (it
        # stays a block until either changes).
        self._blocked_restarts_failed = 0
        self._blocked_restart_failed: tuple[int, int] | None = None
        # On the pad: out of the auction until a take-off rejoins it.
        self.in_fleet = False
        self._pad: tuple[float, float, float] | None = None
        self._home_route_m: float | None = None
        self._home_probe: threading.Thread | None = None
        self._next_home_probe = 0.0
        self._objectives: dict[int, str] = {}
        self._route_objective: str | None = None
        self._return_generation: int | None = None
        # A return home a map-epoch advance cancelled, to plan again (once)
        # from this goal generation when the authority is usable again.
        self._return_retry_generation: int | None = None
        # (when, LandingCheck) of the last fallback site lookup, or None.
        self._fallback_site = None
        self.teleop = TeleopSetpoint()
        self._teleop_command = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ego_link = self._create_ego_link(node, ns)
        # EGO-Planner's heartbeat, sessions and node (lane ego-health); its
        # restarts since the adapter started.
        self.ego_health = EgoHealth(time.monotonic())
        self._ego_graph_at: float | None = None
        # The EGO generation the current route was planned under.
        self._route_ego_generation: int | None = None
        self._ego_restarts = 0
        # What the link returned for the goal last sent to EGO.
        self._ego_goal = None
        self.pub_source = node.create_publisher(
            String, f"{ns}/flight/setpoint_source", latched
        )
        self.pub_setpoint = node.create_publisher(
            PoseStamped, f"{ns}/flight/adapter_setpoint", 10
        )
        self.pub_arm = node.create_publisher(Bool, f"{ns}/flight/arm", 10)
        self.pub_reach = node.create_publisher(Float64, f"{ns}/mgg/flight_reach_m", 10)
        self._reach_sent: tuple[float, float] | None = None
        self._region_active = False
        self._region: RegionTask | None = None
        # When a terminal status after an empty path began to be awaited.
        self._awaited_since: float | None = None
        # A wanted exploration start not yet taken: (next try, backoff,
        # automatic_epoch). automatic_epoch is the operator-takeover epoch of
        # an automatic (blocked-exploration) start, None for any other start
        # (review r7 I1, r8 M2).
        self._start_retry: tuple[float, float, int | None] | None = None
        self._mgg_requests = self._create_mgg_requests(node, ns)
        # On the pad: out of MGG's auction too, until a take-off rejoins it;
        # and no region an earlier adapter may have left in a running MGG.
        self._call_leave_fleet(True)
        self._call_region(False, None, None)
        node.create_subscription(
            String, f"{ns}/ego/planning/fsm_state", self._on_ego_state, latched
        )
        node.create_subscription(
            String, f"{ns}/flight/setpoint_status", self._on_setpoint_status, latched
        )
        node.create_subscription(Bool, f"{ns}/flight/collision", self._on_collision, 10)
        node.create_subscription(Bool, f"{ns}/flight/armed", self._on_armed, 10)
        node.create_subscription(
            PointCloud2,
            f"{ns}/scan/points_odom",
            self._on_points,
            qos_profile_sensor_data,
        )
        node.create_subscription(
            PointStamped, f"{ns}/scan/origin_odom", self._on_scan_origin, 10
        )
        self._scan_origins = {}
        self._pending_scan_clearing = {}
        self._flight_timer = node.create_timer(0.2, self._flight_tick)
        self._ego_timer = node.create_timer(0.1, self._ego_tick)

    def _create_ego_link(self, node, ns):
        """The link to EGO the session's `fleet.drone.ego_commands` picks
        (adapters/ego_link.py). The ordered command messages are imported
        only when asked for: from the messages-only traj_utils the sim
        image builds at the drone image's EGO_REV
        (deploy/docker/build-ego-msgs.sh)."""
        if self.flight_config.ego_commands == "ordered":
            from rclpy.qos import HistoryPolicy
            from traj_utils.msg import CommandState, PlannerCommand

            publisher = node.create_publisher(
                PlannerCommand,
                f"{ns}/ego/command",
                QoSProfile(
                    depth=1,
                    history=HistoryPolicy.KEEP_ALL,
                    reliability=ReliabilityPolicy.RELIABLE,
                ),
            )
            state = Path(
                os.environ.get("SWARMDECK_ADAPTER_STATE_DIR")
                or "/app/sessions/adapter-state"
            )
            link = OrderedEgoLink(
                publisher.publish,
                PlannerCommand,
                SequenceStore(state / f"{self.id}-ego-sequence"),
            )
            node.create_subscription(
                CommandState,
                f"{ns}/ego/planning/command_state",
                self._on_command_state,
                QoSProfile(
                    depth=100,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE,
                ),
            )
            node.create_subscription(
                String,
                f"{ns}/ego/planning/attempt_outcome",
                self._on_ego_attempt_outcome,
                QoSProfile(
                    depth=10,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE,
                ),
            )
            self._coverage_drone_attempt_pub = node.create_publisher(
                String, f"{ns}/mgg/coverage_drone_attempt", 10
            )
            return link
        goal = node.create_publisher(PoseStamped, f"{ns}/ego/goal", 10)
        cancel = node.create_publisher(Empty, f"{ns}/ego/cancel", 10)
        return LegacyEgoLink(goal.publish, lambda: cancel.publish(Empty()))

    def _create_mgg_requests(self, node, ns):
        from mgg_msgs.srv import PlannerSetExplorationRegion
        from std_srvs.srv import SetBool

        from adapters.exploration_target import exploration_target_for

        def leave(value):
            request = SetBool.Request()
            request.data = bool(value)
            return request

        def region(value):
            active, low, high = value
            request = PlannerSetExplorationRegion.Request()
            request.active = bool(active)
            if active:
                request.min.x, request.min.y, request.min.z = low
                request.max.x, request.max.y, request.max.z = high
            return request

        def warn(text):
            node.get_logger().warn(f"[{self.id}] MGG {text}")

        # What MGG says it uses: the truth each setting is reconciled to.
        observed = planner_config_for(self, f"{ns}/mgg")

        def reconciled(name, srv_type, build, field):
            client = node.create_client(srv_type, f"{ns}/mgg/{name}")
            return Reconciler(name, client, build, observed.snapshot, field, warn)

        self._leave_request = reconciled("leave_fleet", SetBool, leave, "leaving")
        self._region_request = reconciled(
            "set_exploration_region",
            PlannerSetExplorationRegion,
            region,
            "region",
        )
        # The target is the robot's one, shared with explore-to-goal.
        self.exploration_target = exploration_target_for(self, f"{ns}/mgg")
        return (self._leave_request, self._region_request, self.exploration_target)

    # ----------------------------------------------------------- MGG output

    def _call_leave_fleet(self, leave: bool) -> None:
        self._leave_request.set(bool(leave), time.monotonic())

    def _call_region(self, active: bool, low, high) -> None:
        self._region_request.set(_region_value(active, low, high), time.monotonic())

    def _call_target(self, center) -> None:
        """Take MGG's exploration target for the region, or give it up if
        the region still holds it (explore-to-goal may have taken it)."""
        now = time.monotonic()
        if center is None:
            self.exploration_target.clear(EXPLORE_REGION, now)
        else:
            self.exploration_target.set(EXPLORE_REGION, center, now)

    def _publish_reach(self, reach_m: float) -> None:
        self.pub_reach.publish(Float64(data=float(reach_m)))

    def _publish_flight_state(self) -> None:
        state = self.supervisor.state
        if state != self._flight_state_sent:
            self.supervisor._clear("objective_refused")
            self.supervisor._clear("exploration_refused")
            self.pub_flight_state.publish(String(data=state))
            self._flight_state_sent = state

    def _clear_region(self) -> None:
        self._region_active = False
        self._call_region(False, None, None)
        self._call_target(None)

    def _update_reach(self, now: float, inputs: FlightInputs) -> None:
        """While flying (in the fleet or exploring), MGG's reach; otherwise
        none is sent: MGG takes none as unlimited, and a drone on the ground
        or on its way home is out of the auction."""
        if self.supervisor.state != FLYING:
            self._reach_sent = None
            return
        telemetry = self.supervisor.telemetry(now, inputs.pose[2])
        config = self.flight_config
        reach = flight_reach_m(
            config.battery,
            telemetry["remaining_s"],
            config.cruise_mps,
            config.return_overhead_s(telemetry["height_m"] or 0.0),
        )
        reach = math.floor(reach / REACH_STEP_M) * REACH_STEP_M
        sent = self._reach_sent
        if sent is None or sent[1] != reach or now - sent[0] >= REACH_REFRESH_S:
            self._publish_reach(reach)
            self._reach_sent = (now, reach)

    # ------------------------------------------------------------ ROS input

    def linear_velocity(self) -> tuple[float, float, float]:
        """Current odom-frame 3D velocity (vx, vy, vz) in m/s for peer kinematics."""
        v = getattr(self, "_velocity", None)
        if v is not None and len(v) >= 3:
            return (float(v[0]), float(v[1]), float(v[2]))
        return super().linear_velocity()

    def is_cooperative_autonomy(self) -> bool:
        """True while airborne and actively executing an autonomous trajectory."""
        state = getattr(getattr(self, "supervisor", None), "state", None)
        return bool(state == AIRBORNE and getattr(self, "nav_status", None) == "active")

    def _on_odom(self, msg) -> None:
        super()._on_odom(msg)
        velocity = world_velocity(msg.pose.pose.orientation, msg.twist.twist.linear)
        if velocity is None:
            return
        now = time.monotonic()
        self._velocity = velocity
        self._climb_mps = self._climb_filter.update(now, velocity[2])
        self._odom_at = now
        p = msg.pose.pose.position
        # Contact breaks the observed corridor. Recording goes on through an
        # occupied start while the drone brakes: the overshoot it flies is
        # part of the corridor back (diag-drone4 §2); a retreat under way
        # records nothing.
        self._retreat.record(now, (p.x, p.y, p.z), safe=not self._colliding)
        if self._pad is None:
            p = msg.pose.pose.position
            # The pad is where the drone started: its odometry origin.
            self._pad = (p.x, p.y, p.z)

    def _ego_fence(self):
        """The publication fence: the EGO health monitor's own lock
        (adapters/ego_health.EgoHealth.fence). The invariant (review r3):
        every event that invalidates goals planned before it -- a heartbeat
        timeout found by anyone (telemetry's state() included), a stall, a
        session reset, an INIT restart, the end of an outage -- bumps the
        monitor's generation under this fence; every route captures the
        generation at follow_path's entry; a goal is published only inside
        the fence, and only if EGO is up and the generation is still the
        one its route captured (_send_ego_goal). Recovery never resets the
        generation: the route goes, and the supervisor resumes by a fresh
        submission. The fence is taken last (goal lock, then fence), held
        only for in-memory updates and the publish, and its holder takes no
        other lock: the ROS callbacks never wait on the goal lock. Inside
        it, only the monitor's `*_fenced` methods are called (a plain lock
        is never taken twice)."""
        health = getattr(self, "ego_health", None)
        if health is not None:
            return health.fence
        fence = getattr(self, "_ego_fence_lock", None)
        if fence is None:
            fence = self.__dict__.setdefault("_ego_fence_lock", threading.Lock())
        return fence

    def _on_ego_state(self, msg) -> None:
        with self._ego_fence():
            health = getattr(self, "ego_health", None)
            if health is not None:
                health.beat_fenced(time.monotonic(), str(msg.data))
            link = getattr(self, "ego_link", None)
            if link is None:
                self._ego_state = str(msg.data)
                return
            link.on_fsm_state(msg.data)
            self._ego_state = link.state

    def _on_ego_attempt_outcome(self, msg) -> None:
        with self._ego_fence():
            self.ego_link.on_attempt_outcome(msg)

    def _on_command_state(self, msg) -> None:
        with self._ego_fence():
            now = time.monotonic()
            self.ego_link.on_command_state(msg)
            self._ego_state = self.ego_link.state
            health = getattr(self, "ego_health", None)
            if health is not None:
                health.beat_fenced(now)
            restarted = self.ego_link.take_session_reset()
            if restarted:
                # A new EGO session holds none of this adapter's goals: no
                # goal is sent to it again blindly. EGO counts as down until
                # it has been back a moment, and the objective resumes from
                # a fresh plan (flight_supervisor).
                self._ego_restarts = getattr(self, "_ego_restarts", 0) + 1
                if health is not None:
                    health.restarted_fenced(now)
        if restarted:
            self.node.get_logger().warn(
                f"[{self.id}] EGO-Planner restarted (a new session); its route "
                "is dropped, and its objective resumes from a fresh plan"
            )

    def _ego_down(self, now: float) -> str | None:
        """Why EGO-Planner cannot plan now, or None (adapters/ego_health.py;
        never down without a health monitor). Takes the fence."""
        return self._ego_status(now)[0]

    def _ego_status(self, now: float) -> tuple[str | None, int | None]:
        """(why EGO cannot plan, or None; its generation), read together
        under the fence; (None, None) without a health monitor."""
        health = getattr(self, "ego_health", None)
        return (None, None) if health is None else health.status(now)

    def _ego_capture(self) -> int | None:
        health = getattr(self, "ego_health", None)
        return None if health is None else health.capture()

    def _look_up_ego_node(self, now: float) -> None:
        """EGO's heartbeat late: is its node still in the ROS graph (a
        stall), or gone (a dead process)? At most every EGO_GRAPH_PERIOD_S."""
        health = getattr(self, "ego_health", None)
        if health is None or health.silent_s(now) < EGO_GRAPH_LATE_S:
            return
        looked = getattr(self, "_ego_graph_at", None)
        if looked is not None and now - looked < EGO_GRAPH_PERIOD_S:
            return
        self._ego_graph_at = now
        node = (EGO_NODE_NAME, ego_node_namespace(self.id))
        try:
            listed = node in {
                (name, namespace)
                for name, namespace in self.node.get_node_names_and_namespaces()
            }
        except Exception as error:  # the graph unreadable: unknown
            self.node.get_logger().warn(
                f"[{self.id}] cannot read the ROS graph for EGO-Planner: {error}"
            )
            listed = None
        health.node_listed(listed)

    def _on_setpoint_status(self, msg) -> None:
        self._setpoint_status = str(msg.data)
        self._setpoints_lost = msg.data == "lost"

    def _on_collision(self, msg) -> None:
        self._colliding = bool(msg.data)

    def _on_armed(self, msg) -> None:
        self._armed = bool(msg.data)

    @staticmethod
    def _scan_key(msg):
        header = getattr(msg, "header", None)
        if header is None:
            return None
        return (header.frame_id, header.stamp.sec, header.stamp.nanosec)

    def _expire_scan_origins(self):
        now = time.monotonic()
        pending = getattr(self, "_pending_scan_clearing", {})
        for key, (at, points) in list(pending.items()):
            if now - at > 0.2 or len(pending) > 8:
                del pending[key]
                self._retain_scan_hits(points, scan_id=key)
                self._scan_clearing_skipped = (
                    getattr(self, "_scan_clearing_skipped", 0) + 1
                )
        origins = getattr(self, "_scan_origins", {})
        for key, (at, _sensor) in list(origins.items()):
            if now - at > 0.2 or len(origins) > 8:
                del origins[key]

    def _on_scan_origin(self, msg):
        self._expire_scan_origins()
        key = self._scan_key(msg)
        sensor = (msg.point.x, msg.point.y, msg.point.z)
        if key is None or not all(math.isfinite(v) for v in sensor):
            return
        pending = getattr(self, "_pending_scan_clearing", {}).pop(key, None)
        if pending is not None:
            self._fuse_scan(pending[1], sensor, clearing=True, scan_id=key)
        else:
            if not hasattr(self, "_scan_origins"):
                self._scan_origins = {}
            self._scan_origins[key] = (time.monotonic(), sensor)

    def _remembered(self, points):
        """The scan's points the obstacle and ground memories keep: every
        fourth, and none on another robot's body
        (drone_clearance.without_peer_bodies), by the positions peer
        coordination still holds fresh, as _by_a_peer reads them. The live
        scan keeps them all."""
        kept = points[::4]
        coordinator = getattr(getattr(self, "exploration", None), "coordinator", None)
        read = getattr(coordinator, "peer_positions_in_map", None)
        return without_peer_bodies(kept, read()) if callable(read) else kept

    def _retain_scan_hits(self, points, *, scan_id=None):
        # No capture origin: preserve obstacle evidence, never clear and never
        # classify ground using a guessed sensor height.
        pose = self.map_pose()
        sensor = (pose["x"], pose["y"], pose.get("z", 0.0))
        self.obstacles.add_points(
            self._remembered(points),
            sensor,
            cast_rays([], sensor),
            scan_id=str(scan_id) if scan_id is not None else None,
        )

    def _fuse_scan(self, points, sensor, *, clearing, scan_id=None):
        kept = self._remembered(points)
        # Missing origins never synthesize rays from the receive-time pose.
        rays = cast_rays(kept if clearing else [], sensor)
        self.ground.add_points(kept, sensor, rays)
        self.obstacles.add_points(
            kept, sensor, rays, scan_id=str(scan_id) if scan_id is not None else None
        )

    def _on_points(self, msg) -> None:
        points = cloud_xyz(msg)
        if points.size == 0:
            return
        self._expire_scan_origins()
        self._latest_points = points
        self._latest_points_at = time.monotonic()
        pose = self.map_pose()
        key = self._scan_key(msg)
        origin = getattr(self, "_scan_origins", {}).pop(key, None)
        if origin is not None:
            self._fuse_scan(points, origin[1], clearing=True, scan_id=key)
        else:
            # Fuse exactly once after pairing, or retain obstacle-only hits
            # when the bounded reorder window expires (normally next tick).
            if key is not None:
                if not hasattr(self, "_pending_scan_clearing"):
                    self._pending_scan_clearing = {}
                self._pending_scan_clearing[key] = (time.monotonic(), points)
            else:
                self._retain_scan_hits(points, scan_id=key)
                self._scan_clearing_skipped = (
                    getattr(self, "_scan_clearing_skipped", 0) + 1
                )
        level = self._level_from_scan(points, pose)
        if level is not None:
            self._level_ground = level
        if self.supervisor.state in AIRBORNE:
            clearance = wall_clearance_at(
                (pose["x"], pose["y"], pose.get("z", 0.0)), self.obstacles
            )
            self._min_wall_clearance_m = min(
                getattr(self, "_min_wall_clearance_m", math.inf), clearance
            )

    # ---------------------------------------------------------- ROS output

    def _publish_source(self, source: str) -> None:
        self.pub_source.publish(String(data=source))

    def _pose_msg(self, x, y, z, yaw):
        msg = PoseStamped()
        msg.header.frame_id = f"{self.id}/odom"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    def _publish_setpoint(self, hold: Hold) -> None:
        self.pub_setpoint.publish(self._pose_msg(hold.x, hold.y, hold.z, hold.yaw))

    def _publish_arm(self, armed: bool) -> None:
        self.pub_arm.publish(Bool(data=armed))

    def _send_ego_goal(self, target, *, continues=None) -> bool:
        """Publish `target` to EGO, unless EGO is down, or anything
        invalidating happened since the route captured EGO's generation,
        judged inside the fence (_ego_fence); whether it was sent. A route
        whose goal was not sent is dropped at the next flight tick that sees
        the outage or the generation moved."""
        pose = self.map_pose()
        distance = math.dist((pose["x"], pose["y"], pose.get("z", 0.0)), target)
        route = self._goal_handle
        clearance, evidence = self._clearance_evidence(target)
        self.node.get_logger().info(
            f"[{self.id}] EGO endpoint={target}, distance={distance:.3f} m, "
            f"final={isinstance(route, EgoRoute) and route.is_final()}, "
            f"objective={self._route_objective}, clearance={clearance:.3f} m; {evidence}"
        )
        # Its sequence taken outside the fence (the store may fsync); under
        # the goal lock, as every caller holds it, so commands still go out
        # in sequence order.
        prepared = self.ego_link.prepare_goal(self._pose_msg(*target, 0.0))
        captured = getattr(self, "_route_ego_generation", None)
        health = getattr(self, "ego_health", None)
        with self._ego_fence():
            # The state callback takes this same fence. Do not overwrite an
            # occupied-start event between admission and ordered publication.
            if continues is not None and self._pending_occupied_start():
                return False
            down = (
                None
                if health is None
                else health.admit_fenced(time.monotonic(), captured)
            )
            if down is None:
                self._ego_goal = self.ego_link.publish_goal(prepared)
        if down is not None:
            self.node.get_logger().warn(
                f"[{self.id}] EGO goal not sent: the trajectory planner is down "
                f"({down})"
            )
            return False
        return True

    def _publish_ego_cancel(self) -> None:
        self.ego_link.cancel()

    def _ego_attribution_ordered(self) -> bool:
        """EGO's states are attributed to goals by ordered commands
        (adapters/ego_link.OrderedEgoLink), not legacy's heuristic."""
        return isinstance(getattr(self, "ego_link", None), OrderedEgoLink)

    def _ego_goal_current(self) -> bool:
        """EGO's state is about the goal last sent (adapters/ego_link.py)."""
        link = getattr(self, "ego_link", None)
        return True if link is None else link.current(getattr(self, "_ego_goal", None))

    def _hold_here(self) -> None:
        pose = self.map_pose()
        self._publish_setpoint(
            Hold(pose["x"], pose["y"], pose.get("z", 0.0), pose["yaw"])
        )
        self._publish_source(SOURCE_ADAPTER)

    # ------------------------------------------------------------- flight

    def _flight_inputs(self, now: float) -> FlightInputs:
        pose = self.map_pose()
        vx, vy, _vz = self._velocity
        fresh = self._odom_at is not None and now - self._odom_at <= ODOMETRY_STALE_S
        exploration = getattr(self, "exploration", None)
        ego_down, ego_generation = self._ego_status(now)
        path_active = self._goal_handle is not None and self.nav_status == "active"
        exploration_held = (
            getattr(self, "_blocked_epoch", None) is not None
            or getattr(self, "_blocked_restart", None) is not None
        )
        no_plan = bool(
            exploration is not None
            and (
                exploration.active
                or exploration_held
                or getattr(exploration, "status", None) == "blocked"
            )
            and not path_active
            and not self._teleop_in_progress()
            # A navigation objective being planned is not scouting.
            and not (self.nav_status == "active" and self._route_objective != "explore")
        )
        return FlightInputs(
            now=now,
            pose=(pose["x"], pose["y"], pose.get("z", 0.0), pose["yaw"]),
            speed_mps=math.hypot(vx, vy),
            climb_mps=self._climb_mps if fresh else None,
            armed=self._armed,
            colliding=self._colliding,
            exploring=bool(exploration is not None and exploration.active),
            home=self._pad,
            home_route_m=self._home_route_m,
            setpoints_lost=self._setpoints_lost,
            ego_down=ego_down,
            ego_generation=ego_generation,
            exploration_held=exploration_held,
            no_plan=no_plan,
            path_active=path_active,
            operator_epoch=self.operator_epoch,
            scouting_replan_until=(
                self._scouting_exclusions.replan_state()[1]
                if getattr(self, "_scouting_exclusions", None) is not None
                else 0.0
            ),
        )

    def _space_above_clear(self, inputs: FlightInputs) -> bool:
        if self._latest_points is None:
            return False
        x, y, z, _yaw = inputs.pose
        return space_above_clear(
            self._latest_points,
            x,
            y,
            z - self.flight_config.base_height_m,
            self.flight_config.takeoff_height_m,
            radius_m=self._takeoff_radius_m(),
        )

    def _landing_site(self, x: float, y: float):
        return nearest_safe_site(
            self.ground,
            x,
            y,
            self.flight_config.footprint_radius_m,
            accept=self._landing_refusal,
        )

    def _landing_refusal(self, site) -> str | None:
        """Why no drone may land on `site` whatever the landing: another
        robot's pad, or a fresh peer there; None when neither."""
        return self._on_another_robots_pad(site) or self._by_a_peer(site)

    def _approach_clear(self, start, site) -> bool:
        """The level flight from `start` (x, y, z) to over `site` sweeps no
        remembered hit and no return of the live scan (review r0 C1). A site
        under the drone needs no flight (a vertical descent, review r2 I2)."""
        if math.hypot(site.x - start[0], site.y - start[1]) <= (
            LANDING_SITE_TOLERANCE_M
        ):
            return True
        config = self.flight_config
        for points in (self.obstacles.snapshot().hits, self._latest_points):
            if not level_approach_clear(
                points,
                start,
                (site.x, site.y),
                config.footprint_radius_m,
                config.base_height_m + APPROACH_MARGIN_M,
                APPROACH_MARGIN_M,
            ):
                return False
        return True

    def _under_the_drone(self, site, x: float, y: float, z: float) -> str | None:
        """Why the drone at (x, y) and base_link height `z` cannot land on
        `site`, or None. A site it has to fly to, level, needs its ground
        LANDING_SITE_BELOW_M under the drone's underside (review r1 I2: a
        platform remembered from above, the drone now under it). The site
        under it (within the landing site tolerance) is a vertical descent:
        its ground below the underside is enough (review r2 I2)."""
        underside = z - self.flight_config.base_height_m
        if site.ground_z is None:
            return "its ground is not observed"
        if math.hypot(site.x - x, site.y - y) <= LANDING_SITE_TOLERANCE_M:
            # Under the drone: strictly below its underside.
            if site.ground_z >= underside:
                return "its ground is not below the drone"
            return None
        # Flown to: at least LANDING_SITE_BELOW_M under it (review r3 I2).
        if site.ground_z > underside - LANDING_SITE_BELOW_M + 1e-9:
            return "its ground is not below the drone"
        return None

    def _vertical_landing_site(self, x: float, y: float, z: float):
        """No-route/no-site fallback: observed flat ground directly below,
        below the underside and clear of peers/foreign pads. No lateral
        approach or home/relaunch clearance is needed. Log each refusal
        with the measurements used; the supervisor includes it in its alert.
        """
        site = landing_check(self.ground, x, y, self.flight_config.footprint_radius_m)
        if not site.safe:
            tops = self.ground.disk(
                x, y, self.flight_config.footprint_radius_m + self.ground.cell_m / 2
            )
            seen = [top for top in tops if top is not None]
            unobserved = 1.0 - len(seen) / len(tops) if tops else 1.0
            spread = f"{max(seen) - min(seen):.3f}" if seen else "unknown"
            reason = (
                f"landing_check: {site.reason}; unobserved_fraction={unobserved:.3f}; "
                f"step_range_m={spread}"
            )
        else:
            below = self._under_the_drone(site, x, y, z)
            reason = (
                f"_under_the_drone: {below}; ground_z_m={site.ground_z:.3f}; "
                f"underside_z_m={z - self.flight_config.base_height_m:.3f}"
                if below
                else self._landing_refusal(site)
            )
        if reason is not None:
            self.node.get_logger().warn(
                f"[{self.id}] vertical landing refused at ({x:.3f}, {y:.3f}, {z:.3f}): "
                f"{reason}"
            )
            return replace(site, safe=False, reason=reason)
        return site

    def _away_landing_site(self, x: float, y: float, z: float):
        """A critical landing's, or a landing away from home's, nearest safe
        site that the drone can reach flying level from where it is (review
        r0 C1), off other robots' pads and clear of every fresh peer
        (_landing_refusal)."""

        def accept(site):
            return (
                self._under_the_drone(site, x, y, z)
                or self._landing_refusal(site)
                or (
                    None
                    if self._approach_clear((x, y, z), site)
                    else "the level approach to it is blocked"
                )
            )

        return nearest_safe_site(
            self.ground, x, y, self.flight_config.footprint_radius_m, accept=accept
        )

    def _on_another_robots_pad(self, site) -> str | None:
        """Never land on another robot's pad, its owner there or not
        (review r0 #2): the zones the fleet sends a drone are every other
        drone's pad (fleet/drone_pads.py), out to its take-off clearance
        plus this drone's footprint, which PadExclusions keeps for landing
        only, in the navigation frame. The drone's own pad is never among
        them."""
        pads = getattr(getattr(self, "_terrain_exclusions", None), "pads", None)
        for pad_x, pad_y, _pad_z, reach in getattr(pads, "landing_projection", ()):
            distance = math.hypot(site.x - pad_x, site.y - pad_y)
            if distance <= reach:
                return (
                    "_landing_refusal: another robot's pad; "
                    f"pad_xy=({pad_x:.3f}, {pad_y:.3f}); "
                    f"distance_m={distance:.3f}; exclusion_radius_m={reach:.3f}"
                )
        return None

    def _by_a_peer(self, site) -> str | None:
        """Never land on or by a peer robot: a site within the footprint
        radius plus PEER_LANDING_CLEARANCE_M of a peer position peer
        coordination still holds fresh (peer_positions_in_map)."""
        coordinator = getattr(getattr(self, "exploration", None), "coordinator", None)
        read = getattr(coordinator, "peer_positions_in_map", None)
        if not callable(read):
            return None
        reach = self.flight_config.footprint_radius_m + PEER_LANDING_CLEARANCE_M
        for peer_x, peer_y in read():
            distance = math.hypot(site.x - peer_x, site.y - peer_y)
            if distance <= reach:
                return (
                    "_landing_refusal: a peer robot is there; "
                    f"peer_xy=({peer_x:.3f}, {peer_y:.3f}); "
                    f"distance_m={distance:.3f}; clearance_m={reach:.3f}"
                )
        return None

    def _takeoff_radius_m(self) -> float:
        # Unchanged dwell/sensing rule, NOT another body margin: the lidar
        # must observe the cone under itself before climbing.
        # lidar_z is relative to base_link, not the ground; at rest
        # base_link is base_height_m above the landing pad.
        return takeoff_clearance_radius(
            self.flight_config.takeoff_height_m,
            self.flight_config.base_height_m + self.lidar_z,
        )

    def _home_refusal(self, site, approach_from=None) -> str | None:
        """Why a safe `site` is no home site, or None (see
        _home_landing_site)."""
        config = self.flight_config
        _pad_x, _pad_y, pad_z = self._pad
        if abs(site.ground_z - (pad_z - config.base_height_m)) > (
            HOME_LEVEL_TOLERANCE_M
        ):
            return "not at the pad's level"
        refusal = self._landing_refusal(site)
        if refusal is not None:
            return refusal
        radius = self._takeoff_radius_m()
        if not takeoff_space_clear(
            self.obstacles,
            site.x,
            site.y,
            site.ground_z,
            config.takeoff_height_m,
            radius,
        ):
            return f"obstacles seen within {radius:.2f} m of the take-off"
        if approach_from is not None:
            below = self._under_the_drone(site, *approach_from)
            if below is not None:
                return below
            if not self._approach_clear(approach_from, site):
                return "the level approach to it is blocked"
        return None

    def _qualifies_as_home(self, site) -> bool:
        """A landing on `site` recharges: a safe site within the home
        tolerance of the pad that passes the home checks (review r0 I7)."""
        if self._pad is None or not site.safe:
            return False
        pad_x, pad_y, _pad_z = self._pad
        return (
            math.hypot(site.x - pad_x, site.y - pad_y)
            <= self.flight_config.home_tolerance_m
            and self._home_refusal(site) is None
        )

    def _home_landing_site(self, approach_from=None):
        """Where a return lands (diag-drone3 §2): the nearest safe site
        within home_tolerance_m of the pad, so the recharge follows, on the
        pad's level (not on a robot's back), with no remembered obstacle in
        the space its next take-off must find clear. A robot standing there
        is in the maps by its current hits. From `approach_from` (x, y, z),
        the level flight there must be clear too (review r0 C1, I2)."""
        if self._pad is None:
            return LandingCheck(False, 0.0, 0.0, None, "no home pad")
        config = self.flight_config
        pad_x, pad_y, _pad_z = self._pad

        def accept(site):
            return self._home_refusal(site, approach_from)

        site = nearest_safe_site(
            self.ground,
            pad_x,
            pad_y,
            config.footprint_radius_m,
            search_m=config.home_tolerance_m,
            accept=accept,
        )
        if site.safe:
            return site
        return LandingCheck(
            False,
            pad_x,
            pad_y,
            None,
            f"no safe site within {config.home_tolerance_m:g} m of the pad: "
            f"{site.reason}",
        )

    def _apply(self, actions) -> None:
        exploration = getattr(self, "exploration", None)
        for action in actions:
            if isinstance(action, Hold):
                # The supervisor's hold owns the setpoint now (a refused
                # landing, a stop, a failed return): teleop must not move it.
                self._retire_teleop()
                self._retreat = BreadcrumbRetreat()
                self._publish_setpoint(action)
                self._publish_source(SOURCE_ADAPTER)
            elif isinstance(action, Arm):
                self._publish_arm(action.armed)
            elif isinstance(action, StopExploration):
                self._start_retry = None
                goal_exploration = getattr(self, "goal_exploration", None)
                if goal_exploration is not None:
                    # End probes under the goal lock without cancelling the
                    # flown leg; the return's claim will replace that route.
                    goal_exploration.cancel()
                if exploration is not None and exploration.active:
                    exploration.stop(cancel_navigation=False)
            elif isinstance(action, StartExploration):
                if exploration is not None and not exploration.active:
                    self._request_start(
                        time.monotonic(), automatic_epoch=action.automatic_epoch
                    )
            elif isinstance(action, CancelRoute):
                self._cancel_nav()
                self.goal = None
                self.planned_path = []
                self.nav_status, self.mode = "idle", "idle"
            elif isinstance(action, FlyHome):
                self.node.get_logger().info(
                    f"[{self.id}] return_home dispatch: reason={action.reason}; operator_epoch={self.operator_epoch} "
                    f"operator_task={self.supervisor.operator_task} "
                    f"alerts={[(a.code, a.message) for a in self.supervisor.alerts()]}"
                )
                # The worker may only claim while nothing has superseded
                # this return: same goal generation, still RETURNING.
                threading.Thread(
                    target=self._fly_home, args=(self._goal_generation,), daemon=True
                ).start()
            elif isinstance(action, LeaveFleet):
                self.leave_fleet()
            elif isinstance(action, RejoinFleet):
                self.rejoin_fleet()
            elif isinstance(action, Notice):
                self.node.get_logger().info(f"[{self.id}] {action.message}")
        # A stop, a landing or a return ended "Explore here", at once: MGG's
        # bounds go, and nothing waits for MGG.
        if self.supervisor.operator_task != EXPLORE_REGION:
            self._region = None
            if self._region_active:
                self._clear_region()
        self._publish_flight_state()

    def leave_fleet(self) -> None:
        """Give up this drone's frontier claims at once (§4.4): SwarmDeck's
        reservations and MGG's auction."""
        self.in_fleet = False
        exploration = getattr(self, "exploration", None)
        coordinator = getattr(exploration, "coordinator", None)
        if coordinator is not None:
            # ContinuousExploration (planner: mgg) keeps no generation of its
            # own: its leases are the coordinator's.
            coordinator.release(
                exploration.generation
                if hasattr(exploration, "generation")
                else coordinator.generation
            )
        self._call_leave_fleet(True)

    def rejoin_fleet(self) -> None:
        self.in_fleet = True
        self.node.get_logger().info(f"[{self.id}] flying again; rejoining the fleet")
        self._call_leave_fleet(False)

    def _rejoin_if_exploring(self) -> None:
        """Out of the fleet and hovering (after a stop, or a refused or
        stalled landing): exploring again, by the operator's Explore or the
        supervisor's resume, rejoins it. Never while returning or landing,
        nor during "Explore here", which explores out of the fleet."""
        exploration = getattr(self, "exploration", None)
        if (
            not self.in_fleet
            and self.supervisor.state == FLYING
            and self.supervisor.operator_task is None
            and exploration is not None
            and exploration.active
        ):
            self.rejoin_fleet()

    def _remember_objective(self, generation: int, objective: str) -> None:
        self._objectives[generation] = objective
        while len(self._objectives) > OBJECTIVES_REMEMBERED:
            del self._objectives[next(iter(self._objectives))]

    def prepare_operator_exploration(self) -> None:
        """An admitted hand-back starts a fresh recovery budget at this pose.
        If the drone is landed when fleet exploration starts, automatically
        initiate takeoff so it can climb and join exploration."""
        self._operator_explore_epoch = self.operator_epoch
        self._blocked_retry.progressed()
        self._blocked_restarts_failed = 0
        self._blocked_restart_failed = None
        self.supervisor._clear("exploration_blocked")
        self._end_teleop()
        if self.supervisor.state == LANDED:
            now = time.monotonic()
            inputs = self._flight_inputs(now)
            clear = self._space_above_clear(inputs)
            self._last_landed_clear = (now, clear)
            reason, actions = self.supervisor.takeoff(inputs, clear)
            self._apply(actions)
            if reason is not None:
                self.node.get_logger().warn(
                    f"[{self.id}] auto-takeoff on explore refused: {reason}"
                )

    def exploration_refusal(self) -> str | None:
        """Preserve a return or descent before an Explore-on can cancel it.
        Landed and taking-off exploration behavior is unchanged."""
        reason = None
        if self.supervisor.state == RETURNING:
            reason = "the drone is returning home"
        elif self.supervisor.state in (LANDING, EMERGENCY_LANDING):
            reason = "the drone is landing"
        elif self.supervisor.ego_down:
            reason = EGO_DOWN_REASON
        if reason is not None:
            self.supervisor._alert("exploration_refused", "warn", reason)
        else:
            self.supervisor._clear("exploration_refused")
        return reason

    def objective_refusal(self, objective: str) -> str | None:
        """Session pre-claim hook, under the goal lock: preserve a route
        when the supervisor will not accept its replacement."""
        reason = self.supervisor.route_refusal(objective)
        if reason is not None:
            self.supervisor._alert("objective_refused", "warn", reason)
        else:
            self.supervisor._clear("objective_refused")
        return reason

    def objective_claimed(self, objective: str, generation: int) -> None:
        """Session hook: `generation` now belongs to an operator objective."""
        self._remember_objective(generation, objective)
        if objective != "return_home":
            return
        reason, actions = self.supervisor.operator_return(
            self._flight_inputs(time.monotonic())
        )
        if reason is not None:
            # The session holds the goal lock, not the planner lock. Retire
            # the claim before its queued executor can start planning.
            planner = getattr(self, "objective_planner", None)
            if planner is not None:
                planner._fail_if_current(reason, generation)
            elif self.set_nav_status_if_current(generation, "failed"):
                self._nav_failure_reason = reason
            return
        self._return_generation = generation
        self._apply(actions)

    def _fly_home(self, scheduled_generation: int) -> None:
        """Claim and plan the route home for a return scheduled at
        `scheduled_generation`. The check that nothing superseded it (an
        operator Stop, a new goal) and the claim are one lock hold; the
        planning runs outside it."""
        planner = getattr(self, "objective_planner", None)
        if planner is None:
            return
        with self._goal_lock:
            if (
                scheduled_generation != self._goal_generation
                or self.supervisor.state != RETURNING
            ):
                self.node.get_logger().info(
                    f"[{self.id}] return home superseded before it was planned"
                )
                return
            claim = planner.claim_objective("return_home", None)
            self._remember_objective(claim.generation, "return_home")
            self._return_generation = claim.generation
        planner.execute_claimed(claim)

    def flight_command(self, action, goal=None):
        """Operator flight actions; returns the refusal reason, or None.

        `goal` is the clicked point of an `explore_region` task (Task 19)."""
        with self._goal_lock:
            now = time.monotonic()
            inputs = self._flight_inputs(now)
            if action == "takeoff":
                clear = self._space_above_clear(inputs)
                self._last_landed_clear = (now, clear)
                reason, actions = self.supervisor.takeoff(inputs, clear)
            elif action == "land":
                x, y, z, _yaw = inputs.pose
                site = self._landing_site(x, y)
                reason, actions = self.supervisor.land(
                    inputs,
                    site,
                    qualified=self._qualifies_as_home(site),
                    approach_checked=site.safe
                    and self._under_the_drone(site, x, y, z) is None
                    and self._approach_clear((x, y, z), site),
                )
            elif action == EXPLORE_REGION:
                reason, actions = self._start_region(inputs, goal)
            elif action == "resume_scouting":
                reason, actions = None, self._end_region(inputs, resume_scouting=True)
            else:
                reason, actions = f"unknown flight action {action!r}", []
            self._apply(actions)
        if reason is not None:
            self.node.get_logger().warn(f"[{self.id}] {action} refused: {reason}")
        return reason

    def _start_region(self, inputs: FlightInputs, goal):
        """Explore the default box around the clicked point (§3.5): MGG's
        exploration target is the point, its bounds the box, and the drone
        explores out of the fleet, which it leaves at once. Scouting already
        running goes on; otherwise exploration starts once MGG shows the
        region and target applied (_region_step)."""
        refusal = self.supervisor.route_refusal("navigate")
        if refusal is not None:
            return refusal, []
        planner = getattr(self, "objective_planner", None)
        exploration = getattr(self, "exploration", None)
        if planner is None or exploration is None:
            return "exploration is not configured for this drone", []
        missing = centre_problem(goal)
        if missing is not None:
            return f"explore region centre: {missing}", []
        try:
            resolved = planner._goal_in_frame(goal, planner._authority() or {})
            center = tuple(float(resolved[k]) for k in ("x", "y", "z"))
        except (KeyError, TypeError, ValueError) as exc:
            return f"explore region centre: {exc}", []
        config = self.flight_config
        box = region_box(
            center,
            config.explore_half_extent_m,
            config.explore_below_m,
            config.explore_above_m,
        )
        if box is None:
            return "explore region centre: not a finite point", []
        reason, actions = self.supervisor.start_operator_task(inputs, EXPLORE_REGION)
        if reason is not None:
            return reason, []
        now = inputs.now
        previous = self._region
        self._region = RegionTask(
            center,
            box,
            # A rollback rejoins the fleet only if this task took it out.
            rejoin_on_rollback=(
                previous.rejoin_on_rollback if previous is not None else self.in_fleet
            ),
            resume_on_rollback=(
                previous.resume_on_rollback
                if previous is not None
                else exploration.end_state().active
            ),
            deadline=now + REGION_CONFIRM_WAIT_S,
        )
        self.supervisor._clear(EXPLORE_REGION)
        self._start_retry = None
        self._region_active = True
        snapshot = self._planner_snapshot()
        if snapshot is not None and same(snapshot.region, _region_value(True, *box)):
            # MGG already holds this very region (an earlier task's): set
            # again it would keep its generation, and the latest plan made
            # under it would pass for this task's. Cleared first, then set
            # (RESETTING), the region comes with a new generation.
            self._region.phase = RESETTING
            self._call_region(False, None, None)
        else:
            self._call_region(True, *box)
        self._call_target(center)
        self.node.get_logger().info(
            f"[{self.id}] exploring the region around "
            f"({center[0]:.1f}, {center[1]:.1f}, {center[2]:.1f}) out of the "
            "fleet, once MGG holds it"
        )
        return None, actions + self._region_step(inputs, now)

    def _end_region(self, inputs: FlightInputs, resume_scouting: bool):
        """End "Explore here". Back to scouting (`resume_scouting`) only once
        MGG shows the region cleared, hovering meanwhile; otherwise at once,
        hovering out of the fleet."""
        if self.supervisor.operator_task != EXPLORE_REGION:
            return []
        task = self._region
        if not resume_scouting or task is None:
            self._region = None
            self._start_retry = None
            self._clear_region()
            return self.supervisor.end_operator_task(inputs, resume_scouting=False)
        if task.phase == ENDING:
            return []
        return self._begin_ending(task, inputs, "scouting") + self._region_step(
            inputs, inputs.now
        )

    def _begin_ending(self, task: "RegionTask", inputs: FlightInputs, after: str):
        """Stop exploring and hover, and clear MGG's region and target; what
        follows (`after`) waits for MGG to show them cleared."""
        task.phase = ENDING
        task.after_clear = after
        task.deadline = inputs.now + REGION_CLEAR_WAIT_S
        self._start_retry = None
        self._clear_region()
        return [StopExploration(), CancelRoute(), self.supervisor._hold(*inputs.pose)]

    def exploration_taken_over(self) -> None:
        """Session hook: an operator command (a goal, a cancel, a drive,
        Explore off) takes the drone off what it explores. "Explore here"
        ends there, without scouting, whatever MGG reports afterwards; and
        no pending start of scouting survives it. The session calls this and
        stops exploration within one hold of the goal lock
        (session._take_exploration_over): no flight tick sees the task gone
        with exploration still running, and rejoins the fleet."""
        with self._goal_lock:
            self._start_retry = None
            if self.supervisor.operator_task != EXPLORE_REGION:
                return
            self.node.get_logger().info(
                f"[{self.id}] the operator took the drone off its region; "
                "hovering out of the fleet"
            )
            inputs = self._flight_inputs(time.monotonic())
            self._apply(self._end_region(inputs, resume_scouting=False))

    def _region_step(self, inputs: FlightInputs, now: float):
        """Advance "Explore here" as MGG's published configuration shows it:
        - resetting: MGG already held this very region when the task began;
          once it shows it cleared, it is set again (a new generation);
        - starting: once MGG shows the region and target applied (else,
          after REGION_CONFIRM_WAIT_S, it is rolled back), the generation it
          showed them at is the task's; exploration runs (started if it was
          not running);
        - running: _region_running. A completion counts only if MGG planned
          it under the task's generation (contract amendment A2); stale
          ends restart exploration. Explored: the region is cleared; other
          ends (MGG refusing, an unusable path) end the task without
          scouting. An empty path that awaits MGG's terminal status decides
          nothing;
        - ending: back to scouting once MGG has cleared the region (after
          REGION_CLEAR_WAIT_S without that, hovering out of the fleet).
        Safety actions do not come here: they end the task at once."""
        actions = []
        for _ in range(3):
            task = self._region
            if task is None:
                return actions
            if self.supervisor.operator_task != EXPLORE_REGION:
                self._region = None
                return actions
            phase = task.phase
            actions += self._region_phase(task, inputs, now)
            if self._region is not task or task.phase == phase:
                return actions
        return actions

    def _region_phase(self, task: "RegionTask", inputs: FlightInputs, now: float):
        exploration = self.exploration
        log = self.node.get_logger()
        if task.phase == RESETTING:
            self._tick_mgg(now)
            snapshot = self._planner_snapshot()
            if snapshot is not None and not snapshot.region[0]:
                task.phase = STARTING
                self._call_region(True, *task.box)
                return []
            if now < task.deadline:
                return []
            return self._roll_back_region(
                task,
                inputs,
                f"MGG did not clear the earlier region in "
                f"{REGION_CONFIRM_WAIT_S:.0f} s",
            )
        if task.phase == STARTING:
            # One observation: the fields held, and the generation they
            # were held at, are the same planner's.
            self._tick_mgg(now)
            snapshot = self._planner_snapshot()
            if not self._region_held(task, snapshot):
                if now < task.deadline:
                    return []
                return self._roll_back_region(
                    task,
                    inputs,
                    f"MGG did not confirm the region and target in "
                    f"{REGION_CONFIRM_WAIT_S:.0f} s",
                )
            # MGG plans under the region from this generation on. Scouting
            # already running goes on; otherwise exploration starts.
            task.phase = RUNNING
            task.applied = (snapshot.incarnation, snapshot.generation)
            ends = self._exploration_ends()
            task.ends_seen = ends.ended
            task.deadline = None
            if not ends.active:
                self._restart_region_exploration(task, now)
            return []
        if task.phase == RUNNING:
            return self._region_running(task, inputs, now)
        # ENDING: the drone hovers, out of exploration and the fleet.
        if self._region_cleared(now):
            self._region = None
            if task.after_clear == "scouting":
                return self.supervisor.end_operator_task(inputs, resume_scouting=True)
            actions = self.supervisor.end_operator_task(inputs, resume_scouting=False)
            if task.rejoin_on_rollback:
                actions.append(RejoinFleet())
            if task.resume_on_rollback:
                actions.append(StartExploration())
            return actions
        if now < task.deadline:
            return []
        self._region = None
        message = (
            f"Explore here: MGG did not confirm clearing the region in "
            f"{REGION_CLEAR_WAIT_S:.0f} s; hovering out of the fleet"
        )
        self.supervisor._alert(EXPLORE_REGION, "warn", message)
        log.warn(f"[{self.id}] {message}")
        return self.supervisor.end_operator_task(inputs, resume_scouting=False)

    def _region_running(self, task: "RegionTask", inputs: FlightInputs, now: float):
        """Classify how the region's exploration ended, from exploration's
        record of its ends (one between two ticks is not missed):
        - `complete` / `locally_exhausted` reported by MGG counts only if
          MGG's state shows the plan behind it used the region
          (last_plan_generation >= the task's generation), waiting
          COMPLETION_CATCH_UP_S for that state; otherwise it is stale (the
          old bounds), and exploration starts again;
        - PCI answering the adapter's own stop (`blocked`, reason
          `stopped`, possibly stamped the instant exploration restarted) is
          no end of the region's: exploration starts again;
        - any other end (MGG blocked, an unusable path, a refused start)
          ends the task without scouting.
        A start that does not run within EXPLORATION_START_WAIT_S rolls
        the task back."""
        exploration = self.exploration
        log = self.node.get_logger()
        self._follow_restart(task)
        # One read of how exploration's sessions ended: its callbacks run on
        # the ROS thread, and change these together (end_state).
        if self._awaited_terminal_outstanding(now):
            return []
        ends = self._exploration_ends()
        if task.completion_wait is not None:
            if self._planned_under_region(task):
                task.completion_wait = None
                log.info(f"[{self.id}] the region is explored; back to scouting")
                return self._begin_ending(task, inputs, "scouting")
            if now < task.completion_wait:
                return []
            task.completion_wait = None
            log.info(
                f"[{self.id}] exploration reported complete for a plan made "
                "before MGG held the region; exploring the region again"
            )
            self._restart_region_exploration(task, now)
            return []
        if ends.ended != task.ends_seen:
            # Classified before any start: each outcome restarts exploration
            # itself if it should.
            task.ends_seen = ends.ended
            self._start_retry = None
            task.deadline = None
            status, reason, by_planner = ends.end
            if by_planner and not ends.end_fresh:
                # Stamped at or before this exploration's start: PCI's
                # latched status may be an older answer's (its watermark is
                # the latest answer's, not this one's).
                log.info(
                    f"[{self.id}] exploration ended ({status}) by a report "
                    "not published after it started; exploring the region again"
                )
                self._restart_region_exploration(task, now)
                return []
            if by_planner and status in REGION_EXPLORED:
                if self._planned_under_region(task):
                    log.info(f"[{self.id}] the region is explored; back to scouting")
                    return self._begin_ending(task, inputs, "scouting")
                task.completion_wait = now + COMPLETION_CATCH_UP_S
                return []
            if by_planner and status == "blocked" and reason == "stopped":
                log.info(
                    f"[{self.id}] the planner answered an earlier stop; "
                    "exploring the region again"
                )
                self._restart_region_exploration(task, now)
                return []
            log.warn(
                f"[{self.id}] exploring the region ended ({status}); "
                "hovering out of the fleet"
            )
            return self._end_region(inputs, resume_scouting=False)
        if ends.active:
            task.deadline = None
            return []
        if task.deadline is None:
            self._restart_region_exploration(task, now)
            return []
        if now < task.deadline:
            return []
        status = getattr(exploration, "status", None)
        reason = getattr(exploration, "reason", None)
        detail = f": {reason}" if reason else ""
        return self._roll_back_region(
            task, inputs, f"exploration could not start ({status}{detail})"
        )

    def _exploration_ends(self):
        return self.exploration.end_state()

    def _restart_region_exploration(self, task: "RegionTask", now: float) -> None:
        task.deadline = now + EXPLORATION_START_WAIT_S
        self._request_start(now)

    def _planner_snapshot(self):
        observer = getattr(self, "planner_config", None)
        return None if observer is None else observer.snapshot()

    def _follow_restart(self, task: "RegionTask") -> None:
        """A restarted MGG applies the region again at a generation of its
        own: once it holds it, completions are judged against that."""
        snapshot = self._planner_snapshot()
        if snapshot is None or task.applied is None:
            return
        if snapshot.incarnation != task.applied[0] and self._region_held(
            task, snapshot
        ):
            task.applied = (snapshot.incarnation, snapshot.generation)

    def _planned_under_region(self, task: "RegionTask") -> bool:
        snapshot = self._planner_snapshot()
        return (
            snapshot is not None
            and task.applied is not None
            and snapshot.incarnation == task.applied[0]
            and snapshot.last_plan_generation >= task.applied[1]
        )

    def _roll_back_region(self, task: "RegionTask", inputs: FlightInputs, why: str):
        """Undo a region task that could not start; say why. Exploration
        stops and the drone hovers at once; the fleet (if the task took the
        drone out of it) and scouting (if it ran before) come back only once
        MGG shows the region and target cleared."""
        message = f"Explore here refused: {why}"
        self.supervisor._alert(EXPLORE_REGION, "warn", message)
        self.node.get_logger().warn(f"[{self.id}] {message}")
        return self._begin_ending(task, inputs, "restore")

    def _region_held(self, task: "RegionTask", snapshot) -> bool:
        """MGG's configuration `snapshot` (one observation) holds the task's
        region and target."""
        if snapshot is None:
            return False
        return self._region_request.is_confirmed(
            _region_value(True, *task.box), snapshot
        ) and self.exploration_target.is_confirmed(
            EXPLORE_REGION, task.center, snapshot
        )

    def _region_cleared(self, now: float) -> bool:
        self._tick_mgg(now)
        snapshot = self._planner_snapshot()
        if snapshot is None:
            return False
        # Explore-to-goal may have taken the target over: not ours to clear.
        target_clear = self.exploration_target.released_by(EXPLORE_REGION, snapshot)
        return target_clear and self._region_request.is_confirmed(
            _region_value(False, None, None), snapshot
        )

    def _tick_mgg(self, now: float) -> None:
        for request in self._mgg_requests:
            request.tick(now)

    def _awaited_terminal_outstanding(self, now: float) -> bool:
        """MGG's empty path stopped exploration and its terminal status is
        still awaited: nothing may start exploration before it is classified
        (a start would let MGG plan again, and the late status pass for the
        new plan's). Awaited TERMINAL_STATUS_WAIT_S at most, then dropped."""
        exploration = getattr(self, "exploration", None)
        if exploration is None or exploration.end_state().awaiting_terminal is not True:
            self._awaited_since = None
            return False
        if self._awaited_since is None:
            self._awaited_since = now
        if now - self._awaited_since < TERMINAL_STATUS_WAIT_S:
            return True
        self._awaited_since = None
        if exploration.drop_awaited_terminal():
            self.node.get_logger().warn(
                f"[{self.id}] MGG's terminal status did not follow its empty "
                f"path within {TERMINAL_STATUS_WAIT_S:.0f} s; going on without it"
            )
        return False

    def _start_held(self, now: float) -> bool:
        """A start waits while a terminal status is awaited, or while the
        region task has an end it has not classified yet."""
        if self._awaited_terminal_outstanding(now):
            return True
        task = self._region
        return (
            task is not None
            and task.phase == RUNNING
            and self._exploration_ends().ended != task.ends_seen
        )

    def _request_start(self, now: float, automatic_epoch: int | None = None) -> None:
        """Start exploration now, or keep trying: it refuses while its
        previous MGG request is unanswered, or while MGG is away. An
        automatic start (the blocked-exploration restart) carries the
        operator-takeover epoch it belongs to: the retry is dropped, and a
        start made stopped, once that epoch is no longer live (review r7
        I1). Any other start (automatic_epoch None) is not fenced."""
        self._start_retry = (now, START_RETRY_S[0], automatic_epoch)
        self._pump_start(now)

    def _pump_start(self, now: float) -> None:
        retry = self._start_retry
        if retry is None:
            return
        exploration = getattr(self, "exploration", None)
        if (
            exploration is None
            or self.supervisor.state != FLYING
            or exploration.end_state().active
        ):
            self._start_retry = None
            return
        due, delay, *owner = retry
        automatic_epoch = owner[0] if owner else None
        if now < due or self._start_held(now) or self.supervisor.ego_down:
            return
        restart = getattr(self, "_blocked_restart", None)
        if automatic_epoch is None and restart is not None:
            # An operator-owned start: the old automatic marker is retired,
            # never fences it (review r8 M1).
            self._blocked_restart = restart = None

        def overtaken():
            # Only automatic starts are fenced (review r8 M1).
            return automatic_epoch is not None and (
                automatic_epoch != self.operator_epoch
                or (restart is not None and restart[2] != self.operator_epoch)
            )

        if overtaken():
            # An automatic start an operator command has overtaken: never
            # started (review r5 I2), with or without its restart marker
            # (review r7 I1).
            self._blocked_restart = None
            self._start_retry = None
            return
        before = exploration.end_state().ended
        exploration.start()
        if overtaken():
            # An operator command came during the automatic start (after
            # the fence above), refused or not: the start does not stand
            # (review r6 I1).
            self._start_retry = None
            self._stop_overtaken_restart(exploration)
            return
        # Started, even if MGG ended it already (on the ROS thread, between
        # the start and this read): the end is recorded, not retried over.
        after = exploration.end_state()
        if after.active or after.ended != before:
            self._start_retry = None
            return
        if delay == START_RETRY_S[0]:
            self.node.get_logger().info(
                f"[{self.id}] exploration could not start "
                f"({getattr(exploration, 'status', None)}); retrying"
            )
        self._start_retry = (
            now + delay,
            min(delay * 2.0, START_RETRY_S[1]),
            automatic_epoch,
        )

    def _stop_overtaken_restart(self, exploration) -> None:
        """An automatic restart an operator command overtook during its
        start: its exploration is stopped (the adapter's own stop, and a
        hold; neither bumps the operator epoch), and its block is taken
        over (review r6 I1)."""
        self._blocked_restart = None
        self._blocked_restart_failed = None
        self._blocked_epoch = None
        retry = self._start_retry
        if retry is not None and len(retry) > 2 and retry[2] is not None:
            # Its automatic retry goes with it (review r7 I1); an operator's
            # (automatic_epoch None) stays.
            self._start_retry = None
        policy = getattr(self, "_blocked_retry", None)
        if policy is not None:
            policy.taken_over()
        operator_explores = (
            getattr(self, "_operator_explore_epoch", None) == self.operator_epoch
        )
        if exploration.end_state().active and not operator_explores:
            exploration.stop(status="stopped")
            self._hold_here()
        self.supervisor._clear("exploration_blocked")
        self.node.get_logger().info(
            f"[{self.id}] automatic exploration restart stopped: taken over"
        )

    def _flight_tick(self) -> None:
        self._expire_scan_origins()
        now = time.monotonic()
        for request in self._mgg_requests:
            request.tick(now)
        self._look_up_ego_node(now)
        with goal_lock_if_free(self) as held:
            if not held:
                return
            inputs = self._flight_inputs(now)
            inputs = replace(
                inputs, fallback_site=self._cached_fallback_site(now, inputs)
            )
            if self.supervisor.holding_home:
                x, y, z, _yaw = inputs.pose
                inputs = replace(
                    inputs,
                    home_site=self._home_landing_site(approach_from=(x, y, z)),
                    away_site=self._away_landing_site(x, y, z),
                )
            elif self.supervisor.away_site_wanted:
                # A low battery: a site where the drone is, which the
                # supervisor lands on before the reserve is used.
                x, y, z, _yaw = inputs.pose
                inputs = replace(inputs, away_site=self._away_landing_site(x, y, z))
            if (
                self.supervisor.state == RETURNING
                and inputs.ego_down is None
                and not inputs.path_active
                and self.supervisor._no_plan_landing_due(now)
                and (inputs.away_site is None or not inputs.away_site.safe)
            ):
                x, y, z, _yaw = inputs.pose
                inputs = replace(inputs, here_site=self._vertical_landing_site(x, y, z))
            target = self.supervisor.landing_site
            if target is not None:
                # Aerial platforms have no peer separation monitor: the site
                # is checked all through the approach and the descent.
                inputs = replace(
                    inputs,
                    landing_blocked=self._landing_refusal(
                        LandingCheck(True, target[0], target[1], None)
                    ),
                )
            if self.supervisor.state == LANDING:
                x, y, z, _yaw = inputs.pose
                here = landing_check(
                    self.ground, x, y, self.flight_config.footprint_radius_m
                )
                inputs = replace(
                    inputs,
                    here_site=here,
                    here_home=here.safe
                    and self._under_the_drone(here, x, y, z) is None
                    and self._qualifies_as_home(here),
                )
            if self.supervisor.state == LANDED:
                clear = self._space_above_clear(inputs)
                self._last_landed_clear = (now, clear)
            else:
                clear = False
            actions = self.supervisor.tick(inputs, clear)
            from adapters.local_execution import flies_local_paths

            local = flies_local_paths(self)
            if (
                self.supervisor.state == RETURNING
                and self._return_generation is not None
                and self._return_generation == self._goal_generation
                and (
                    self.nav_status == "failed"
                    or (local and self.nav_status == "succeeded")
                )
                and self._goal_handle is None
            ):
                # MGG could not plan the way home at all, or (local paths,
                # which never pass _finish_route) the drone is home.
                self._return_generation = None
                home_site = None
                if self.nav_status == "succeeded" and self._pad is not None:
                    x, y, z, _yaw = inputs.pose
                    home_site = self._home_landing_site(approach_from=(x, y, z))
                actions += self.supervisor.route_finished(
                    inputs, "return_home", self.nav_status == "succeeded", home_site
                )
            actions += self._resume_interrupted_return(inputs)
            actions += self._region_step(inputs, now)
            actions += self._blocked_step(inputs, now)
            self._apply(actions)
            self._pump_start(now)
            self._rejoin_if_exploring()
            self._update_reach(now, inputs)
        self._probe_home_route(now)

    def _cached_fallback_site(self, now: float, inputs: FlightInputs):
        """The fallback landing site where the drone is, flying or
        returning, looked up at most every FALLBACK_SITE_PERIOD_S (the same
        qualification as a landing away: _away_landing_site) and cached: the
        supervisor budgets its landing whatever the margin warning (review
        r1). None otherwise."""
        if self.supervisor.state not in (FLYING, RETURNING):
            self._fallback_site = None
            return None
        cached = getattr(self, "_fallback_site", None)
        if cached is None or now - cached[0] >= FALLBACK_SITE_PERIOD_S:
            x, y, z, _yaw = inputs.pose
            cached = (now, self._away_landing_site(x, y, z))
            self._fallback_site = cached
        return cached[1]

    def _blocked_step(self, inputs: FlightInputs, now: float):
        """Exploration blocked while flying (adapters/drone_blocked.py):
        hold, retry with a fresh MGG plan, and after the retries return
        home. Only while nothing else has the drone: no operator task, goal
        or teleop since the block, and a battery verdict of no action."""
        exploration = getattr(self, "exploration", None)
        policy = getattr(self, "_blocked_retry", None)
        if exploration is None or policy is None:
            return []
        supervisor = self.supervisor
        if supervisor.ego_down:
            # No retry while EGO-Planner is down (lane ego-health): a hold or
            # a restart under way is dropped, its block handled; exploration
            # resumes from a fresh plan once EGO is back (flight_supervisor).
            if (
                getattr(self, "_blocked_epoch", None) is not None
                or getattr(self, "_blocked_restart", None) is not None
            ):
                policy.taken_over()
                self._blocked_epoch = None
                self._blocked_restart = None
                self._blocked_restart_failed = None
                supervisor._clear("exploration_blocked")
            return []
        # The operator-takeover epoch, read once, before anything is decided:
        # all of this step's work belongs to it, and is dropped if the live
        # epoch has moved on when it is published (review r5 I2).
        epoch = self.operator_epoch
        if supervisor.state == LANDED:
            policy.progressed()
        ends = exploration.end_state()
        log = self.node.get_logger()
        restart = getattr(self, "_blocked_restart", None)
        if restart is not None and restart[2] != epoch:
            # Overtaken by an operator command: checked before its start is
            # taken for a success. A start already made is stopped
            # (review r6 I1).
            self._stop_overtaken_restart(exploration)
            restart = None
            ends = exploration.end_state()
        if restart is not None and (ends.active or ends.ended != restart[1]):
            self._blocked_restart = restart = None  # it started
        if restart is not None and (
            restart[2] != epoch
            or supervisor.state != FLYING
            or self._teleop_in_progress()
        ):
            # An operator command since it began, or the flight left
            # FLYING, or teleop: the restart is cancelled, and its deadline
            # does nothing (review r1 I1, r4 I1). Its own exploration's
            # start, empty path and stop never count: they leave the
            # operator-takeover epoch alone.
            self._blocked_restart = None
            self._blocked_restart_failed = None
            self._start_retry = None
            supervisor._clear("exploration_blocked")
            log.info(f"[{self.id}] exploration restart cancelled: taken over")
            restart = None
        if restart is not None:
            until, ended, _generation = restart
            if ends.active or ends.ended != ended:
                self._blocked_restart = None  # it started
            elif now < until:
                return []
            else:
                # It did not start: the retry stays spent, and the drone
                # holds for the next one (review r0 I6).
                self._blocked_restart = None
                self._start_retry = None
                self._blocked_restarts_failed += 1
                self._blocked_restart_failed = (ends.ended, epoch)
                message = (
                    f"Exploration blocked: the restart did not get exploring "
                    f"within {BLOCKED_RESTART_S:.0f} s (retry {policy.retries} of "
                    f"{policy.max_retries})"
                )
                supervisor._alert("exploration_blocked", "warn", message)
                log.warn(f"[{self.id}] {message}")
        failed_restarts = getattr(self, "_blocked_restarts_failed", 0)
        restart_failed = getattr(self, "_blocked_restart_failed", None) == (
            ends.ended,
            epoch,
        )
        # An established hold: once it began, exploration's status no longer
        # ends it (review r5 M1: a map-epoch advance stops the blocked
        # session, which then reads "stopped"). Only the operator epoch,
        # leaving FLYING, teleop or a battery return do (may_act below), or
        # exploration running again.
        holding = getattr(self, "_blocked_epoch", None) is not None and not ends.active
        blocked = holding or (
            not ends.active
            and (getattr(exploration, "status", None) == "blocked" or restart_failed)
            and self._start_retry is None
        )
        if not blocked:
            self._blocked_epoch = None
            if ends.active:
                supervisor._clear("exploration_blocked")
        verdict = supervisor._verdict
        may_act = (
            supervisor.state == FLYING
            and supervisor.operator_task is None
            and self._region is None
            and self.nav_status != "active"
            and not self._teleop_in_progress()
            and (verdict is None or verdict.action == NO_ACTION)
            and getattr(self, "_blocked_epoch", None) in (None, epoch)
        )
        block = self._blocked_hold_block if holding else (ends.ended, failed_restarts)
        outcome = policy.step(now, blocked=blocked, block=block, may_act=may_act)
        if not may_act:
            self._blocked_epoch = None  # the hold, if any, is over
            supervisor._clear("exploration_blocked")
        reason = getattr(exploration, "reason", None) or "reason unavailable"
        if outcome is not None and self.operator_epoch != epoch:
            # An operator command came while this was decided: the decision
            # is not published under its newer epoch (review r5 I2).
            policy.taken_over()
            self._blocked_epoch = None
            log.info(f"[{self.id}] blocked-exploration {outcome} dropped: taken over")
            return []
        if outcome == HOLD:
            self._blocked_epoch = epoch
            self._blocked_hold_block = block
            then = (
                f"a fresh MGG plan in {policy.hold_s:.0f} s "
                f"(retry {policy.retries + 1} of {policy.max_retries})"
            )
            message = (
                f"Exploration blocked: the restart did not get exploring "
                f"within {BLOCKED_RESTART_S:.0f} s; {then}"
                if restart_failed
                else f"Exploration blocked ({reason}); {then}"
            )
            supervisor._alert("exploration_blocked", "warn", message)
            log.warn(f"[{self.id}] {message}")
            return []
        if outcome in (RETRY, RETURN):
            self._blocked_epoch = None  # the hold is over
        if outcome == RETRY:
            message = (
                f"Exploration blocked: asking MGG for a fresh plan "
                f"(retry {policy.retries} of {policy.max_retries})"
            )
            supervisor._alert("exploration_blocked", "warn", message)
            log.warn(f"[{self.id}] {message}")
            self._blocked_restart = (now + BLOCKED_RESTART_S, ends.ended, epoch)
            return [StartExploration(automatic_epoch=epoch)]
        if outcome == RETURN:
            supervisor._clear("exploration_blocked")
            log.warn(
                f"[{self.id}] exploration blocked after {policy.max_retries} "
                f"retries ({reason}); returning home"
            )
            return supervisor.blocked_return(inputs, reason)
        return []

    def flight_home_goal(self, goal):
        """Objective-planning hook: the home a drone flies to is its pad at
        take-off height, where it hovered after take-off. MGG's aerial graph
        cannot link the pad on the ground; the landing that follows arrival
        descends onto the pad. Idempotent: the ground-home height is kept
        in the goal (`home_ground_z`) and the result derived from it, so a
        replan feeding the resolved goal back in changes nothing."""
        if goal is None:
            return None
        config = self.flight_config
        ground_z = float(goal.get("home_ground_z", goal.get("z", 0.0)))
        if self._pad is not None:
            z = self._pad[2] + config.takeoff_height_m
        else:
            z = ground_z + config.base_height_m + config.takeoff_height_m
        return {**goal, "z": z, "home_ground_z": ground_z}

    def map_epoch_advanced(self) -> None:
        """Mapping-authority hook, under the goal lock, after an epoch
        advance cancelled the goal. A return home (queued, planning or
        flying) is kept as one retry owned by the generation after the
        cancellation."""
        if self.supervisor.state == RETURNING:
            self._return_retry_generation = self._goal_generation

    def _resume_interrupted_return(self, inputs: FlightInputs):
        """Plan the interrupted return again, through the supervisor's
        retry path, once the map authority is usable. Anything that
        took the goal since (an operator Stop or goal) or a flight-state
        change drops it."""
        pending = self._return_retry_generation
        if pending is None:
            return []
        if self.supervisor.state != RETURNING or pending != self._goal_generation:
            self._return_retry_generation = None
            return []
        reader = getattr(self, "_mapping_authority", None)
        if reader is not None and reader.current() is None:
            return []
        self._return_retry_generation = None
        return self.supervisor.route_finished(inputs, "return_home", False, None)

    def _probe_home_route(self, now: float) -> None:
        planner = getattr(self, "objective_planner", None)
        probe = getattr(planner, "probe_home_route", None)
        if (
            not callable(probe)
            or self.supervisor.state not in AIRBORNE
            or now < self._next_home_probe
            or (self._home_probe is not None and self._home_probe.is_alive())
        ):
            return
        self._next_home_probe = now + HOME_PROBE_PERIOD_S

        config = self.flight_config

        def run():
            outcome, _reason, route = probe()
            # Vertical legs priced at climb and descent speed (a shaft home).
            self._home_route_m = (
                plan_cruise_equivalent_m(
                    route, config.cruise_mps, config.climb_mps, config.descent_mps
                )
                if outcome == "ready"
                else None
            )
            if outcome == "continuation":
                estimate = getattr(route, "estimated_home_route_length_m", None)
                if (
                    type(estimate) in (int, float)
                    and math.isfinite(estimate)
                    and estimate >= 0
                ):
                    # Only length is known for the unflown trail. Price all
                    # of it at the slowest flight speed, rather than inventing
                    # a cruise-only certificate or underpricing a vertical shaft.
                    self._home_route_m = (
                        estimate
                        * config.cruise_mps
                        / min(config.cruise_mps, config.climb_mps, config.descent_mps)
                    )

        self._home_probe = threading.Thread(target=run, daemon=True)
        self._home_probe.start()

    # ---------------------------------------------------- route execution

    def _report_coverage_wall_refusal(self, plan, captured):
        """Report only a current, identified proposal refused by known walls.

        This is a temporary coverage cooldown, never an EGO planning attempt.
        The caller holds the goal lock and has checked all submission fences.
        """
        identity = tuple(
            getattr(plan, key, "") for key in ("session_id", "request_id", "goal_id")
        )
        publisher = getattr(self, "_coverage_drone_attempt_pub", None)
        if self._pending_occupied_start():
            return
        if (
            not getattr(getattr(self, "exploration", None), "identified", False)
            or not all(identity)
            or publisher is None
        ):
            return
        with self._ego_fence():
            health = getattr(self, "ego_health", None)
            if health is not None and (
                health._down(time.monotonic()) is not None
                or health.generation != captured
            ):
                return
            event = dict(zip(("session_id", "request_id", "goal_id"), identity))
            event.update(terminal=False, reason="adapter_preflight_wall_refusal")
            message = String()
            message.data = json.dumps(event, separators=(",", ":"))
            publisher.publish(message)

    def follow_path(
        self,
        plan,
        expected_generation: int | None = None,
        not_after: float | None = None,
        pre_submit=None,
        continues: EgoRoute | None = None,
    ):
        """Fly every MGG waypoint through EGO-Planner.

        `continues` (lane drone-smooth): the scouting route under way this
        plan was asked for by its lookahead (lookahead_route). Validated as
        any route, it replaces that route under the goal lock without a
        hold or a cancel: EGO, executing, replans from its trajectory. A
        plan that may not be flown (refused, ending where that route ends,
        EGO down) returns False and leaves that route to end normally; None
        if that route has ended or been replaced (stale)."""
        # The EGO generation this submission is planned under, captured
        # first (review r3): published only if still current (_ego_fence).
        captured = self._ego_capture()
        if not plan.poses:
            return False
        objective = self._objectives.get(expected_generation, "explore")
        refusal = self.supervisor.route_refusal(objective)
        waypoints = ego_waypoints(plan)
        path = tuple((p.x, p.y, p.z) for p in plan.poses)
        original_endpoint = path[-1]
        unflown = None
        if objective == "explore" and refusal is None:
            unflown, waypoints, path = self._cut_before_wall(waypoints, path)
        elif refusal is None:
            crossing = first_narrow_run_crossing(path, self.obstacles)
            if crossing is not None:
                # Operator endpoints are never silently moved. Refuse rather
                # than hand EGO a corridor closed by its body inflation.
                unflown = self._narrow_refusal_reason(crossing)
                self._record_wall_refusal(
                    self._point_along(path, crossing), "narrow free run"
                )
        known_wall_refusal = objective == "explore" and unflown is not None
        selector_wall_refused = (
            objective == "explore"
            and getattr(getattr(self, "exploration", None), "identified", False)
            and unflown is not None
            and unflown.startswith(UNFLOWN_WALL_REASON.split("{", 1)[0])
        )
        clamp = None
        if objective == "explore":
            # A scouting route's last goal keeps to the preferred height
            # band. MGG's route itself is not reshaped (EGO keeps its own
            # band on the way); operator goals and the way home fly where
            # they were asked to.
            low, high = self.flight_config.height_band_m
            if refusal is None and high - low < MIN_SCOUT_BAND_WIDTH_M - 1e-9:
                refusal = "insufficient band margin for scouting"
            elif not getattr(getattr(self, "exploration", None), "identified", False):
                # Legacy routes need adapter altitude placement. Identified v2
                # endpoints already carry observed-ground band/dwell admission;
                # changing their height would discard that geometry certificate.
                # EGO still checks its own map and flight band before flight.
                clamp = self._band_clamp
                waypoints = (*waypoints[:-1], clamp(waypoints[-1]))
        # Every goal a metre from the walls seen (Step 9: 0.7 m hit the wall).
        waypoints = self._clear_of_walls(waypoints, path, objective, clamp)
        clearance_refused = False
        if objective == "explore" and refusal is None and unflown is None:
            clearance, evidence = self._clearance_evidence(waypoints[-1])
            budget = self.flight_config.footprint_radius_m
            if clearance < budget - 1e-9:
                clearance_refused = True
                self._record_wall_refusal(waypoints[-1], "final goal clearance")
                unflown = (
                    f"route refused before flight: final EGO clearance {clearance:.2f} m "
                    f"below {budget:.2f} m (the drone's footprint budget); "
                    f"{evidence}; replanning"
                )
            else:
                unflown = self._occupied_start_refusal(waypoints, path)
        with self._goal_lock:
            if (
                expected_generation is not None
                and expected_generation != self._goal_generation
            ):
                return None
            if not_after is not None and time.monotonic() >= not_after:
                return None
            if refusal is None:
                # Under the goal lock, as EGO's tick checks it (review r1
                # #1): no route for a planner down, or changed since this
                # submission began, even before the flight tick has told
                # the supervisor. Publication checks again (_send_ego_goal).
                down, now_generation = self._ego_status(time.monotonic())
                if down is not None or now_generation != captured:
                    refusal = EGO_DOWN_REASON
            if continues is not None:
                if self._pending_occupied_start():
                    self._occupied_start_tick(time.monotonic(), self._goal_generation)
                    return None
                if (
                    expected_generation is None
                    or self._goal_handle is not continues
                    or self.nav_status != "active"
                    or self._route_objective != "explore"
                    or self._retreat.active
                ):
                    return None
            connector_refusal = None
            connection_wall_refused = False
            if objective == "explore":
                # Planning and reservation settle happen while the drone
                # moves. Validate the connection to the first actual EGO
                # waypoint after band/clearance adjustments, not just MGG's
                # old planning start. The rest retains its validated polyline.
                pose = self.map_pose()
                connection = (
                    (pose["x"], pose["y"], pose.get("z", 0.0)),
                    waypoints[0],
                )
                connector_refusal = self._occupied_start_refusal(waypoints, connection)
                crossing = first_wall_crossing(
                    connection,
                    self.obstacles,
                    touch_m=self.flight_config.pass_clearance_m,
                )
                if crossing is not None:
                    connection_wall_refused = True
                    connector_refusal = (
                        "live connection violates departure/clearance budget"
                    )
                    self._record_wall_refusal(
                        self._point_along(connection, crossing), "live connection"
                    )
            if continues is not None:
                why, counter = (
                    refusal or unflown or connector_refusal,
                    "continuations_refused",
                )
                if why is None and (
                    math.dist(waypoints[-1], continues.waypoints[-1]) <= EGO_NO_REPLAN_M
                ):
                    # MGG chose the viewpoint the drone is on its way to.
                    why = "it ends where the route under way ends"
                    counter = "continuations_same_target"
                if why is not None:
                    # A refused continuation is not dispatched: never invoke a
                    # dispatch callback only to report feedback. The normal
                    # lookahead caller supplies no such callback.
                    if (
                        refusal is None
                        and pre_submit is None
                        and (
                            known_wall_refusal
                            or clearance_refused
                            or (unflown is None and connection_wall_refused)
                        )
                    ):
                        self._report_coverage_wall_refusal(plan, captured)
                    if selector_wall_refused and why == unflown:
                        self._record_failed_site(
                            original_endpoint, FAILED_SITE_REACH_M, plan.frame_id
                        )
                    if clearance_refused:
                        self._route_counters["clearance_refusals"] += 1
                        self._record_failed_site(
                            waypoints[-1], FAILED_SITE_REACH_M, plan.frame_id
                        )
                    self._route_counters[counter] += 1
                    self.node.get_logger().info(
                        f"[{self.id}] next route not flown ({why}); the route "
                        "under way ends normally"
                    )
                    return False
            if connector_refusal is not None and unflown is None:
                known_wall_refusal = connection_wall_refused
                unflown = "route refused before flight: " + connector_refusal
            if refusal is not None:
                self.goal = None
                self.planned_path = []
                self.nav_status, self.mode = "failed", "idle"
                self._nav_failure_reason = refusal
                return False
            if pre_submit is not None and not pre_submit():
                return None
            if expected_generation is None:
                self._cancel_nav()
            generation = self._goal_generation
            if unflown is not None:
                if expected_generation is not None and (
                    known_wall_refusal or clearance_refused
                ):
                    self._report_coverage_wall_refusal(plan, captured)
                if selector_wall_refused:
                    self._record_failed_site(
                        original_endpoint, FAILED_SITE_REACH_M, plan.frame_id
                    )
                if clearance_refused:
                    self._route_counters["clearance_refusals"] += 1
                    self._record_failed_site(
                        waypoints[-1], FAILED_SITE_REACH_M, plan.frame_id
                    )
                # Accepted and failed at once, flying nothing: exploration
                # asks MGG for another route without counting a movement
                # attempt (exploration.is_unflown_route_refusal).
                self._goal_handle = None
                self._route_objective = None
                self.goal = None
                self.planned_path = []
                self.nav_status, self.mode = "failed", "idle"
                self._nav_failure_reason = unflown
                self._reset_route_watchdog()
                self._hold_here()
                self.node.get_logger().warn(f"[{self.id}] {unflown}")
                exploration = getattr(self, "exploration", None)
                if exploration is not None:
                    # As _finish_route does, under the goal lock.
                    exploration.controller_accepted(generation)
                    exploration.controller_finished()
                return generation
            # A scouting route arrives where EGO stops short within its
            # no-replan radius (diag-drone4 §1.2), and on EGO's own
            # completion rather than the adapter's brake (lane drone-smooth),
            # with ordered commands only: legacy's attribution is a
            # heuristic (review r0 #4). An operator's goal and the way home
            # are judged against where they were asked for.
            scouting = objective == "explore" and self._ego_attribution_ordered()
            route = EgoRoute(
                waypoints,
                plan.frame_id,
                time.monotonic(),
                start=self._route_start(plan.frame_id),
                settled_arrival_m=EGO_NO_REPLAN_M if scouting else None,
                scouting=scouting,
            )
            if continues is not None:
                # Publish before replacing the route or clearing exclusions.
                # On a racing occupied-start callback the old route remains
                # installed so retreat and failed-site attribution stay intact.
                if not self._send_ego_goal(route.target(), continues=continues):
                    if self._pending_occupied_start():
                        self._occupied_start_tick(time.monotonic(), generation)
                    return None
                pose = self.map_pose()
                left = math.dist(
                    (pose["x"], pose["y"], pose.get("z", 0.0)),
                    continues.waypoints[-1],
                )
                self._route_counters["continuations"] += 1
                self._scouting_progressed()
                self.node.get_logger().info(
                    f"[{self.id}] EGO route continued without a stop: the next "
                    f"route takes over {left:.2f} m before the end of the one "
                    "under way"
                )
            self._goal_handle = route
            self._route_objective = objective
            self._route_ego_generation = captured
            identity = tuple(
                getattr(plan, key, "")
                for key in ("session_id", "request_id", "goal_id")
            )
            self._route_coverage_identity = (
                identity if objective == "explore" and all(identity) else None
            )
            final = plan.poses[-1]
            self.goal = {
                "x": final.x,
                "y": final.y,
                "z": final.z,
                "yaw": math.atan2(
                    2.0 * (final.qw * final.qz + final.qx * final.qy),
                    1.0 - 2.0 * (final.qy * final.qy + final.qz * final.qz),
                ),
                "frame_id": plan.frame_id,
            }
            self.planned_path = [
                {"x": pose.x, "y": pose.y, "z": pose.z} for pose in plan.poses
            ]
            self._follow_path_display = (generation, plan)
            self._reset_route_watchdog()
            self.nav_status, self.mode = "active", "nav"
            self._nav_failure_reason = None
            self.supervisor._clear("retreat_stopped")
            self._waiting_since = None
            # The route owns the drone: teleop left behind (a latched drive
            # included) must neither steer it nor cancel it by its deadman.
            self._retire_teleop()
            # The relay follows trajectories newer than the switch: switch
            # first, so EGO's answer to this goal is not dropped (Task 7).
            # A continuation already owns EGO's source; do not reset its
            # freshness fence after publishing the continuation above.
            if continues is None:
                self._publish_source(SOURCE_EGO)
                self._send_ego_goal(route.target())
        exploration = getattr(self, "exploration", None)
        if exploration is not None:
            exploration.controller_accepted(generation)
        return generation

    def splice_path(self, plan, expected_generation: int):
        """A local path of MGG's (fleet.drone.planner: mgg), flown by
        swarmdeck_sim's drone_path_follower, the setpoint relay's follower
        source."""
        with self._goal_lock:
            if expected_generation == self._goal_generation:
                self._retire_teleop()
                self._publish_source(SOURCE_FOLLOWER)
        return super().splice_path(plan, expected_generation)

    def _local_path_goal(self, plan):
        # No motion fence caps the follower's setpoints: it is handed only
        # the commitment, and stops at its end unless a newer path extends it.
        # Cut short, it holds there without succeeding, as Nav2 short of a
        # path's end: only the path's own end may finish it (or reach the goal).
        from adapters.exploration import follow_path_goal
        from adapters.local_path import committed_route

        route = committed_route(plan)
        goal = follow_path_goal(route)
        if len(route.poses) < len(plan.plan.poses):
            goal.goal_checker_id = "commitment"
        return goal

    def _pending_occupied_start(self) -> bool:
        return self._ego_state == "OCCUPIED_START" and self._ego_goal_current()

    def lookahead_route(self, early: bool = False) -> EgoRoute | None:
        """The scouting route under way, when the next route is due now
        (lane drone-smooth); None otherwise. Due once per route: on its
        final goal, EGO executing that goal (ordered commands), the drone
        moving (fresh odometry, at least EGO_SETTLED_MPS) and within
        lookahead_distance_m of the goal at its speed, no retreat under
        way and EGO up under the route's generation. Exploration asks MGG
        then and hands the answer back as follow_path(continues=).

        `early` (exploration v2: the viewpoint selector invalidated the
        goal under way) skips only the final-goal, minimum-speed and
        distance triggers; without fresh odometry it is still not due."""
        with self._goal_lock:
            route = self._goal_handle
            if (
                not isinstance(route, EgoRoute)
                or not route.scouting
                or route.lookahead_requested
                or (not early and not route.is_final())
                or self.nav_status != "active"
                or self._route_objective != "explore"
                or self._retreat.active
                or not self._ego_attribution_ordered()
                or self._ego_state not in (EGO_EXECUTING, "REPLAN_TRAJ")
                or not self._ego_goal_current()
            ):
                return None
            now = time.monotonic()
            down, ego_generation = self._ego_status(now)
            if down is not None or ego_generation != getattr(
                self, "_route_ego_generation", None
            ):
                return None
            speed = self._speed_mps(now)
            if speed is None or (not early and speed < EGO_SETTLED_MPS):
                return None
            pose = self.map_pose()
            left = math.dist((pose["x"], pose["y"], pose.get("z", 0.0)), route.target())
            reach = lookahead_distance_m(speed)
            if not early and left > reach:
                return None
            route.lookahead_requested = True
            self._route_counters["lookahead_requests"] += 1
            self.node.get_logger().info(
                f"[{self.id}] next route asked for {left:.2f} m before the end "
                f"of this one at {speed:.2f} m/s "
                + (
                    "(early: the selector invalidated its goal)"
                    if early
                    else f"(lookahead {reach:.2f} m)"
                )
            )
            return route

    def _record_failed_site(self, point, reach, frame):
        if shared_scouting_exclusions(self).record_failed_site(
            point, reach, frame, OCCUPIED_START_BAN_S
        ):
            self._route_counters["failed_sites"] += 1
            self._failed_site_progress_origin = self._scouting_progress_pose()

    def _scouting_progress_pose(self):
        now = time.monotonic()
        if self._odom_at is None or not 0.0 <= now - self._odom_at <= ODOMETRY_STALE_S:
            return None
        pose = self.map_pose()
        x, y = pose.get("x"), pose.get("y")
        if x is None or y is None or not math.isfinite(x) or not math.isfinite(y):
            return None
        return self.navigation_frame.lstrip("/"), x, y

    def _occupied_start_refusal(self, waypoints, path) -> str | None:
        """Why a scouting route may not be flown so soon after an occupied
        start (OCCUPIED_START_*_BAN), or None."""
        ban = self._occupied_start_ban
        if ban is None:
            return None
        point, at = ban
        age = time.monotonic() - at
        if age > OCCUPIED_START_BAN_S:
            self._occupied_start_ban = None
            return None
        where = dict(x=point[0], y=point[1], z=point[2], age=age)
        end = math.dist(waypoints[-1], point)
        if end <= OCCUPIED_START_TARGET_BAN_M:
            return OCCUPIED_START_TARGET_REASON.format(distance=end, **where)
        entered = _enters_cylinder(path, point, OCCUPIED_START_PATH_BAN_M)
        if entered is not None:
            return OCCUPIED_START_PATH_REASON.format(distance=entered, **where)
        return None

    @staticmethod
    def _point_along(path, distance):
        for a, b in zip(path[:-1], path[1:]):
            length = math.dist(a, b)
            if length >= distance and length > 0:
                return tuple(x + (y - x) * distance / length for x, y in zip(a, b))
            distance -= length
        return path[-1]

    @staticmethod
    def _narrow_refusal_reason(crossing):
        detail = (
            "its initial narrow free run does not exit with non-shrinking clearance"
            if crossing <= 0
            else f"it enters a narrow free run {crossing:.1f} m along it"
        )
        return f"route refused before flight: {detail}; replanning"

    def _record_wall_refusal(self, point, reason):
        now = time.monotonic()
        events = getattr(self, "_wall_refusals", ())
        signature = (reason, tuple(round(v / self.obstacles.cell_m) for v in point))
        recent = getattr(self, "_wall_refusal_recent", {})
        recent = {
            key: at for key, at in recent.items() if now - at < WALL_REFUSAL_PERIOD_S
        }
        if signature in recent:
            return
        if len(recent) >= 128:
            del recent[next(iter(recent))]
        recent[signature] = now
        self._wall_refusal_recent = recent
        pose = self.map_pose()
        event = dict(
            robot_id=self.id,
            sequence=(events[-1]["sequence"] + 1 if events else 1),
            at_s=time.time(),
            reason=reason,
            point=list(point),
            frame_id=f"{self.id}/odom",
            offenders=[
                cell
                for cell in self.obstacles.diagnostics(point, limit=4, wall_only=True)
                if math.dist(cell["centre"], (pose["x"], pose["y"], pose.get("z", 0.0)))
                <= 2.0
            ],
            pose=[pose["x"], pose["y"], pose.get("z", 0.0)],
            cells=self.obstacles.diagnostics(
                (pose["x"], pose["y"], pose.get("z", 0.0)), radius_m=2.0, limit=48
            ),
        )
        summary = {k: v for k, v in event.items() if k not in ("cells", "offenders")}
        self._wall_refusals = (*events[-3:], summary)
        payload = json.dumps(event, separators=(",", ":"))
        size = len((WALL_REFUSAL_PREFIX + payload + "\n").encode("utf-8"))
        used = getattr(self, "_wall_evidence_bytes", 0)
        if size <= WALL_REFUSAL_EVENT_BYTES and used + size <= WALL_REFUSAL_RUN_BYTES:
            self.node.get_logger().info(WALL_REFUSAL_PREFIX + payload)
            self._wall_evidence_bytes = used + size
        else:
            self._wall_evidence_dropped = getattr(self, "_wall_evidence_dropped", 0) + 1
        if (
            now - getattr(self, "_wall_refusal_warned_at", -math.inf)
            >= WALL_REFUSAL_PERIOD_S
        ):
            self._wall_refusal_warned_at = now
            self.node.get_logger().warn(
                f"[{self.id}] wall refusal evidence: "
                + json.dumps(summary, separators=(",", ":"))
            )

    def _cut_before_wall(self, waypoints, path):
        """(refusal or None, goals, path) of a scouting route whose planned
        path runs into a wall the drone has seen (diag-drone3 §1.1): ended
        WALL_CLEARANCE_M before it, or refused unflown if that leaves less
        than MIN_CUT_ROUTE_M to fly. A route starting inside the pass-through
        budget of a wall is refused only if it does not leave it (the
        departure rule, drone_clearance.first_wall_crossing)."""
        budget = self.flight_config.pass_clearance_m
        crossing = first_wall_crossing(path, self.obstacles, touch_m=budget)
        if crossing is None:
            return None, waypoints, path
        end = crossing - WALL_CLEARANCE_M
        if end < MIN_CUT_ROUTE_M:
            self._record_wall_refusal(
                self._point_along(path, crossing), f"crossing at {crossing:.3f} m"
            )
        if crossing <= 0.0:
            if first_narrow_run_crossing(path, self.obstacles) == 0.0:
                return self._narrow_refusal_reason(crossing), waypoints, path
            start = wall_clearance_at(path[0], self.obstacles)
            if start <= budget:
                # Wedged by a wall (run fleet23: 12 minutes, every route
                # refused): back straight out of it, then plan again.
                escape = wall_escape(path[0], self.obstacles, budget, WALL_ESCAPE_M)
                if escape is not None:
                    self.node.get_logger().info(
                        f"[{self.id}] explore route: starts {start:.2f} m from a "
                        f"seen wall and does not leave it; backing "
                        f"{WALL_ESCAPE_M:.1f} m out of it first"
                    )
                    start_point = tuple(float(v) for v in path[0])
                    return None, (escape,), (start_point, escape)
                return (
                    UNFLOWN_DEPARTURE_REASON.format(clearance=start, budget=budget),
                    waypoints,
                    path,
                )
        if end < MIN_CUT_ROUTE_M:
            return (
                UNFLOWN_WALL_REASON.format(distance=crossing),
                waypoints,
                path,
            )
        cut, cut_path = cut_route(waypoints, path, end)
        self.node.get_logger().info(
            f"[{self.id}] explore route: its planned path runs into a seen wall "
            f"{crossing:.1f} m along it; ended {WALL_CLEARANCE_M:.1f} m before, "
            f"{len(waypoints) - len(cut) + 1} EGO goal(s) dropped"
        )
        return None, cut, cut_path

    def _clearance_evidence(self, target):
        clearance, dz = clearance_details_at(target, self.obstacles)
        height = "none" if dz is None else f"{dz:+.3f}"
        return (
            clearance,
            f"nearest_cell_xy_m={clearance:.3f}, nearest_cell_dz_m={height}",
        )

    def _clear_of_walls(self, waypoints, path, objective: str, clamp=None):
        """The route's EGO goals kept WALL_CLEARANCE_M from the walls seen,
        a backstop to MGG's viewpoint clearance and EGO's inflation
        (adapters.drone_clearance): goals too close are dropped, and a
        scouting route's last goal is pulled back along `path`, MGG's
        planned path as planned, then held to the band by `clamp` (not
        trusted if that takes it off the path). An operator's endpoint (a navigate goal, the pad at
        take-off height) is never moved: arrival is judged against what was
        asked for. A last goal left short is logged and counted."""
        endpoint = objective in ("navigate", "return_home")
        result = clear_route(
            waypoints,
            self.obstacles,
            WALL_CLEARANCE_M,
            pass_m=self.flight_config.pass_clearance_m,
            route=path,
            keep_endpoint=endpoint,
            clamp=clamp,
        )
        final = result.final
        log = self.node.get_logger()
        if not final.resolved:
            if endpoint:
                log.warn(
                    f"[{self.id}] keeping the requested endpoint of this {objective} "
                    f"route {final.clearance_m:.2f} m from a seen wall (less than "
                    f"{WALL_CLEARANCE_M:.1f} m): it was asked for there"
                )
            else:
                self.clearance_unresolved += 1
                _clearance, evidence = self._clearance_evidence(final.point)
                log.warn(
                    f"[{self.id}] the last EGO goal of this {objective} route is "
                    f"left {final.clearance_m:.2f} m from a seen wall (less than "
                    f"{WALL_CLEARANCE_M:.1f} m): no point of the route back is clear; {evidence}"
                )
        if result.dropped or result.cut:
            log.info(
                f"[{self.id}] {objective} route: {result.dropped} EGO goal(s) near "
                f"walls dropped, {result.cut} beyond the pulled-back end"
            )
        return result.waypoints

    def _level_from_scan(self, points, pose) -> float | None:
        """The level the drone is on, from this scan only: the highest
        surface below its underside within the band's top plus a margin
        below it, near the drone; None when the scan has none (over an
        opening, say), so the last level stands. Not the landing map's
        all-time highest return per cell, which keeps an upper floor the
        drone has since flown under."""
        config = self.flight_config
        underside = pose.get("z", 0.0) - config.base_height_m
        depth = config.height_band_m[1] + LEVEL_DEPTH_MARGIN_M
        radius = config.height_band_m[1] + LEVEL_RADIUS_MARGIN_M
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        z = points[:, 2]
        near = (
            (np.hypot(points[:, 0] - pose["x"], points[:, 1] - pose["y"]) <= radius)
            & (z < underside)
            & (z >= underside - depth)
        )
        candidates = points[near]
        if len(candidates) < LEVEL_MIN_RETURNS:
            return None
        return _floor_height(candidates)

    def _band_clamp(self, point):
        """`point` (a scouting goal) moved vertically into the height band
        over the ground under it."""
        x, y, z = point
        ground = self._ground_under(x, y, z)
        if ground is None:
            return (x, y, z)
        low, high = self._base_height_band()
        return (
            x,
            y,
            min(
                max(z, ground + low + SCOUT_BAND_MARGIN_M),
                ground + high - SCOUT_BAND_MARGIN_M,
            ),
        )

    def _ground_under(
        self, x: float, y: float, z: float, *, local_only: bool = False
    ) -> float | None:
        """The ground under a scouting goal at (x, y, z): the remembered
        top there if it lies below the goal's underside (a top above it is
        a floor the goal is under, not its ground); otherwise the level the
        drone is on (after flying down a shaft, not the take-off floor), and
        before any level is known, the ground it took off from. NAVIGATE
        uses local_only to forbid either remote-floor fallback."""
        top = self.ground.top(x, y)
        if top is not None and top <= z - self.flight_config.base_height_m:
            return top
        if local_only:
            return None
        if self._level_ground is not None:
            return self._level_ground
        return self.supervisor.takeoff_ground_z

    def _base_height_band(self) -> tuple[float, float]:
        """The height band for base_link: the band is the drone's height
        above the ground, as its telemetry's height_m, and base_link is
        base_height_m above its underside. (Step 9: goals at the band's
        floor put the drone 0.68 m up, not 0.8 m.)"""
        low, high = self.flight_config.height_band_m
        base = self.flight_config.base_height_m
        return (low + base, high + base)

    def _route_start(self, frame_id):
        """The drone's position in the route's frame (its odometry frame),
        so EgoRoute splits the first leg too; None for another frame."""
        if str(frame_id or "").lstrip("/") != self.navigation_frame.lstrip("/"):
            if getattr(self, "_warned_route_frame", None) != frame_id:
                self._warned_route_frame = frame_id
                self.node.get_logger().warn(
                    f"[{self.id}] route in frame {frame_id!r}, not "
                    f"{self.navigation_frame!r}; its first leg is not split"
                )
            return None
        pose = self.map_pose()
        return (pose["x"], pose["y"], pose.get("z", 0.0))

    def _setpoints_waited_too_long(self, now: float) -> bool:
        """The relay has been `waiting` for EGO's trajectory for too long.
        EGO's startup handshake is not counted: it plans nothing then."""
        if self._setpoint_status != "waiting" or self._ego_state == EGO_STARTING:
            self._waiting_since = None
            return False
        if self._waiting_since is None:
            self._waiting_since = now
        return now - self._waiting_since > SETPOINT_WAITING_TIMEOUT_S

    def _ego_tick(self) -> None:
        with goal_lock_if_free(self) as held:
            if not held:
                return
            now = time.monotonic()
            route = self._goal_handle
            active = isinstance(route, EgoRoute) and self.nav_status == "active"
            health = getattr(self, "ego_health", None)
            if health is not None:
                # Commanded progress (adapters/ego_health.py): a route of
                # EGO's under way, not the adapter's own retreat.
                pose = self.map_pose()
                health.observe_command(
                    now,
                    active and not self._retreat.active,
                    (pose["x"], pose["y"], pose.get("z", 0.0)),
                )
            if not active:
                return
            down, ego_generation = self._ego_status(now)
            if down is not None or ego_generation != getattr(
                self, "_route_ego_generation", None
            ):
                # EGO down, or anything invalidating since this route was
                # planned (review r1 #1, r3): nothing of it is observed or
                # sent again; the flight tick drops it.
                return
            generation = self._goal_generation
            terminal = None
            if isinstance(getattr(self, "ego_link", None), OrderedEgoLink):
                with self._ego_fence():
                    valid = health is None or (
                        health._down(now) is None
                        and health.generation
                        == getattr(self, "_route_ego_generation", None)
                    )
                    take = getattr(
                        getattr(self, "ego_link", None), "take_attempt_outcome", None
                    )
                    if valid and take is not None:
                        terminal = take(getattr(self, "_ego_goal", None))
                    identity = getattr(self, "_route_coverage_identity", None)
                    publisher = getattr(self, "_coverage_drone_attempt_pub", None)
                    if (
                        terminal is not None
                        and identity is not None
                        and publisher is not None
                    ):
                        event = dict(
                            zip(("session_id", "request_id", "goal_id"), identity)
                        )
                        event.update(
                            terminal=True,
                            reason=terminal["reason"],
                            planner_epoch=terminal["planner_epoch"],
                            attempt_sequence=terminal["attempt_sequence"],
                            ego_command_sequence=terminal["command_sequence"],
                            ego_goal_sequence=terminal["goal_sequence"],
                        )
                        message = String()
                        message.data = json.dumps(event, separators=(",", ":"))
                        publisher.publish(message)
            if terminal is not None:
                self._finish_route("failed", generation, terminal["reason"])
                return
            # A retreat under way (owned by its goal generation) goes on; a
            # new one starts only on an OCCUPIED_START that is this goal's
            # (review r0 I5: a stale one for the previous goal cancelled
            # the new goal).
            if self._retreat.active or (
                self._ego_state == "OCCUPIED_START" and self._ego_goal_current()
            ):
                self._occupied_start_tick(now, generation)
                return
            if self._setpoints_waited_too_long(now):
                reason = SETPOINT_WAITING_REASON.format(
                    seconds=now - self._waiting_since
                )
                self._finish_route("failed", generation, reason)
                return
            pose = self.map_pose()
            index, resends = route.index, route.resends
            short_before = route.short_of_goal_s
            settling_before = route.settling_s
            outcome = route.observe(
                now,
                (pose["x"], pose["y"], pose.get("z", 0.0)),
                self._ego_state,
                self._ego_goal_current(),
                self._speed_mps(now),
            )
            self._short_of_goal_s += route.short_of_goal_s - short_before
            self._settling_s += route.settling_s - settling_before
            if route.last_event is not None:
                self._last_ego_event = {
                    **route.last_event,
                    "frame_id": route.frame_id,
                    "objective": self._route_objective,
                }
                self.node.get_logger().info(
                    f"[{self.id}] EGO route event: {self._last_ego_event}"
                )
                branch = route.last_event["branch"]
                if branch in self._route_counters:
                    self._route_counters[branch] += 1
            if outcome == NEXT:
                if route.index == index and route.resends > resends:
                    self._route_counters["ego_resends"] += 1
                    self.node.get_logger().warn(
                        f"[{self.id}] EGO has not taken or has dropped its goal "
                        f"(state {self._ego_state}); re-sending it "
                        f"({route.resends} of {MAX_GOAL_RESENDS}); "
                        f"endpoint={route.target()}, distance={math.dist((pose['x'], pose['y'], pose.get('z', 0.0)), route.target()):.3f} m, final={route.is_final()}"
                    )
                elif route.index == index:
                    self._route_counters["ego_handshake_resends"] += 1
                    self.node.get_logger().info(
                        f"[{self.id}] EGO startup handshake; re-sending its goal"
                    )
                self._send_ego_goal(route.target())
            elif outcome == ARRIVED:
                self._finish_route("succeeded", generation)
            elif outcome == FAILED:
                self._finish_route("failed", generation, route.failure_reason())

    def _speed_mps(self, now: float) -> float | None:
        """The drone's 3D speed from fresh odometry, None without it."""
        if self._odom_at is None or now - self._odom_at > ODOMETRY_STALE_S:
            return None
        return math.hypot(*self._velocity)

    def _occupied_start_tick(self, now: float, generation: int) -> None:
        """EGO's occupied start (adapters/drone_retreat.py): brake, retrace
        the crumbs, climb if that stops short and there is room, and fail
        the route for a fresh plan whatever happens."""
        pose = self.map_pose()
        xyz = (pose["x"], pose["y"], pose.get("z", 0.0))
        retreat = self._retreat
        if not retreat.active:
            # The adapter's hold owns the setpoints before EGO stops.
            self._hold_here()
            self._publish_ego_cancel()
            retreat.brake(now, xyz, generation)
            self._occupied_starts += 1
            self._retreat_stop_reason = None
            self._occupied_start_ban = (xyz, now)
            self._record_failed_site(
                xyz, OCCUPIED_START_TARGET_BAN_M, self.navigation_frame
            )
        elif retreat.kind == VERTICAL and not self._scan_fresh(now):
            retreat.abort("no fresh scan")
        target = retreat.tick(
            now,
            xyz,
            generation,
            self._odom_at,
            self._colliding,
            speed=self._speed_mps(now),
        )
        if target is None and retreat.reason and retreat.kind == BREADCRUMBS:
            target = self._climb_out(now, xyz, generation, retreat.reason)
        if target is not None:
            self._publish_setpoint(Hold(*target, pose["yaw"]))
            self._publish_source(SOURCE_ADAPTER)
            return
        why = getattr(self, "_retreat_stop_reason", None)
        if retreat.kind == VERTICAL and retreat.reason is None:
            message = RETREAT_CLIMBED_REASON.format(why=why, climb=retreat.length_m)
        elif retreat.kind == ESCAPE and retreat.reason is None:
            message = RETREAT_ESCAPED_REASON.format(why=why, moved=retreat.length_m)
        elif retreat.kind == ESCAPE:
            message = RETREAT_HOVERING_REASON.format(
                why=why, then=f" and the move away stopped ({retreat.reason})"
            )
            self._alert_retreat_stopped(
                why,
                f"the move away stopped ({retreat.reason}); replanning from the hover",
            )
        elif retreat.kind == VERTICAL:
            message = RETREAT_HOVERING_REASON.format(
                why=why, then=f" and the climb stopped ({retreat.reason})"
            )
            self._alert_retreat_stopped(
                why, f"the climb stopped ({retreat.reason}); replanning from the hover"
            )
        elif retreat.reason:
            message = RETREAT_HOVERING_REASON.format(
                why=retreat.reason, then=" and it did not climb"
            )
            self._alert_retreat_stopped(retreat.reason)
        else:
            message = RETREAT_COMPLETE_REASON
        self.node.get_logger().warn(f"[{self.id}] {message}")
        self._finish_route("failed", generation, message)

    def _alert_retreat_stopped(self, why: str, then: str = "replanning from the hover"):
        self.supervisor._alert(
            "retreat_stopped",
            "warn",
            f"Occupied start: the retreat stopped ({why}); recovering "
            f"automatically: {then}",
        )

    def _climb_out(self, now: float, xyz, generation: int, why: str):
        """The first setpoint of a climb out of an occupied start whose
        retreat stopped short, or None when it may not climb: never without
        fresh odometry, under contact or for a superseded goal."""
        if why in ("stale odometry", "persistent contact", "new goal owner"):
            return None
        if self._colliding:
            return None
        top = self._vertical_escape_top(*xyz)
        if top is None:
            end = wall_escape(
                xyz, self.obstacles, OCCUPIED_ESCAPE_TOUCH_M, OCCUPIED_ESCAPE_M
            )
            if end is None:
                return None
            self._retreat_stop_reason = why
            self._alert_retreat_stopped(
                why, f"moving {OCCUPIED_ESCAPE_M:.1f} m away from the walls"
            )
            self.node.get_logger().warn(
                f"[{self.id}] occupied start: the retreat stopped ({why}) and there "
                f"is no room to climb; moving {OCCUPIED_ESCAPE_M:.1f} m away from the walls"
            )
            self._retreat.begin_escape(now, xyz, end, generation)
            return self._retreat.tick(
                now,
                xyz,
                generation,
                self._odom_at,
                self._colliding,
                speed=self._speed_mps(now),
            )
        self._retreat_stop_reason = why
        self._alert_retreat_stopped(why, f"climbing {top - xyz[2]:.1f} m")
        self.node.get_logger().warn(
            f"[{self.id}] occupied start: the retreat stopped ({why}); "
            f"climbing {top - xyz[2]:.1f} m, the space above is clear"
        )
        self._retreat.begin_vertical(now, xyz, top, generation)
        return self._retreat.tick(
            now,
            xyz,
            generation,
            self._odom_at,
            self._colliding,
            speed=self._speed_mps(now),
        )

    def _scan_fresh(self, now: float) -> bool:
        """The latest usable scan is at most SCAN_STALE_S old."""
        at = getattr(self, "_latest_points_at", None)
        return at is not None and now - at <= SCAN_STALE_S

    def _vertical_escape_top(self, x: float, y: float, z: float) -> float | None:
        """Where a climb out of an occupied start may go: VERTICAL_ESCAPE_M
        straight up, if that keeps within the height band over the ground
        under the drone and the latest scan shows no return over the drone
        from its body's top to half a metre above the body's top after the
        climb (space_above_clear, airborne). None otherwise, and without a
        scan fresher than SCAN_STALE_S: a drone that has not seen the space
        above does not climb into it."""
        if self._latest_points is None or not self._scan_fresh(time.monotonic()):
            return None
        ground = self._ground_under(x, y, z)
        if ground is None:
            return None
        top = z + VERTICAL_ESCAPE_M
        _low, high = self._base_height_band()
        if top > ground + high - SCOUT_BAND_MARGIN_M + 1e-9:
            return None
        base = self.flight_config.base_height_m
        # The column the climb sweeps: from the body's top now to the body's
        # top after the climb, plus 0.5 m (review r0 #2).
        height = VERTICAL_ESCAPE_M + 2.0 * base
        clear = space_above_clear(
            self._latest_points,
            x,
            y,
            z - base,
            height,
            radius_m=takeoff_clearance_radius(height, base + self.lidar_z),
            above_z=z + base,
        )
        return top if clear else None

    def _finish_route(
        self, status: str, generation: int, reason: str | None = None
    ) -> None:
        if generation != self._goal_generation:
            return
        objective = self._route_objective
        route = self._goal_handle
        displayed = getattr(self, "_follow_path_display", None)
        home_continuation = (
            objective == "return_home"
            and displayed is not None
            and displayed[0] == generation
            and getattr(displayed[1], "objective_continuation", False) is True
        )
        if (
            status == "failed"
            and objective == "explore"
            and isinstance(route, EgoRoute)
            and reason is not None
            and reason.startswith(
                (
                    "trajectory failed: EGO-Planner found no collision-free trajectory",
                    "no progress along the route:",
                )
            )
        ):
            self._record_failed_site(
                route.target(), FAILED_SITE_REACH_M, route.frame_id
            )
        # A scouting arrival on EGO's own completion (lane drone-smooth,
        # supervisor ruling): EGO is hovering where its trajectory ended and
        # holds no goal; the adapter neither takes the setpoints nor cancels.
        ego_finished = (
            status == "succeeded"
            and objective == "explore"
            and isinstance(route, EgoRoute)
            and route.scouting
            and self._ego_state == EGO_WAITING
            and self._ego_goal_current()
        )
        self._goal_handle = None
        self._route_objective = None
        self._route_coverage_identity = None
        self.goal = None
        self.planned_path = []
        self.nav_status, self.mode = status, "idle"
        self._nav_failure_reason = reason if status == "failed" else None
        self._reset_route_watchdog()
        if not ego_finished:
            # The adapter's hold owns the setpoints before EGO stops.
            self._hold_here()
            self._publish_ego_cancel()
        exploration = getattr(self, "exploration", None)
        if exploration is not None:
            exploration.controller_finished()
        if status == "succeeded" and objective == "explore":
            self._scouting_progressed()
        if objective == "return_home" and not (
            status == "succeeded" and home_continuation
        ):
            self._return_generation = None
            inputs = self._flight_inputs(time.monotonic())
            x, y, z, _yaw = inputs.pose
            home_site = (
                self._home_landing_site(approach_from=(x, y, z))
                if self._pad is not None
                else None
            )
            self._apply(
                self.supervisor.route_finished(
                    inputs, "return_home", status == "succeeded", home_site
                )
            )

    def _scouting_progressed(self) -> None:
        """A scouting route reached its end, or came within its lookahead
        and was continued (lane drone-smooth): what a success clears."""
        policy = getattr(self, "_blocked_retry", None)
        if policy is not None:
            policy.progressed()
        self._occupied_start_ban = None
        # Arrival tolerance and lookahead can report success without moving.
        # Retire refusal memory only after observed XY progress from the latest
        # refusal; otherwise its existing bounded TTL remains in force.
        origin = getattr(self, "_failed_site_progress_origin", None)
        current = self._scouting_progress_pose()
        if (
            origin is not None
            and current is not None
            and origin[0] == current[0]
            and math.hypot(current[1] - origin[1], current[2] - origin[2])
            >= FAILED_SITE_REACH_M
        ):
            shared_scouting_exclusions(self).clear_failed_sites()
            self._failed_site_progress_origin = None

    def _fail_route_progress(self, generation: int, reason: str) -> bool:
        with self._goal_lock:
            if (
                generation != self._goal_generation
                or self.nav_status != "active"
                or not isinstance(self._goal_handle, EgoRoute)
            ):
                return False
            self._finish_route("failed", generation, reason)
            return True

    def route_progress_watchdog(self) -> bool:
        """Not for a drone: every route is an EGO route, which EgoRoute
        supervises in 3D (0.5 m in 20 s). The ground robots' watchdog
        measures progress along the route in XY only, so a vertical leg would
        go unsupervised and a long climb could fail as no progress."""
        return False

    def _cancel_nav(self) -> int:
        with self._goal_lock:
            self._hold_goal_motion()
            self._retreat = BreadcrumbRetreat()
            self._goal_generation += 1
            if isinstance(self._goal_handle, EgoRoute):
                # The adapter's hold owns the setpoints before EGO stops.
                self._hold_here()
                self._publish_ego_cancel()
            elif self._goal_handle is not None:
                # drone_path_follower's local path: it brakes on cancel, but
                # the adapter's hold owns the setpoints at once.
                self._hold_here()
                try:
                    self._goal_handle.cancel_goal_async()
                except Exception:
                    pass
            self._goal_handle = None
            self._route_objective = None
            self._nav_failure_reason = None
            self._reset_route_watchdog()
            return self._goal_generation

    def note_operator_command(self, kind=None, starts_exploring=False) -> None:
        """An operator command has come (the adapter session calls this
        first, for every operator command; review r4 I1 ruling): a new
        operator-takeover epoch, which ends any automatic blocked-exploration
        hold or restart. `starts_exploring`: the operator asks for exploring
        (an automatic start's exploration is then left running for them)."""
        super().note_operator_command(kind, starts_exploring)
        epoch = next(self._operator_epochs)
        self._operator_explore_epoch = epoch if starts_exploring else None
        self.operator_epoch = epoch

    def _comms_recovery_can_act(self) -> bool:
        """FlightSupervisor takeoff/landing/battery-return always takes precedence."""
        return self.supervisor.state == FLYING

    def stop(self) -> None:
        """Hover in place (never cut the motors). An operator's."""
        self.note_operator_command("stop")
        exploration = getattr(self, "exploration", None)
        if exploration is not None:
            exploration.stop(cancel_navigation=False)
        with self._goal_lock:
            self._pending_drive = None
            self._end_teleop()
            self._apply(self.supervisor.stop(self._flight_inputs(time.monotonic())))
            self._cancel_nav()
            self.goal = None
            self.planned_path = []
            self.nav_status, self.mode = "idle", "estop"

    # ------------------------------------------------------------ teleop

    def drive_refusal(self) -> str | None:
        if self.supervisor.state != FLYING:
            return (
                f"the drone is {self.supervisor.state}; teleop requires stable flight"
            )
        return None

    def note_drive_command(
        self, linear: float, angular: float, vertical: float = 0.0
    ) -> None:
        self._pending_drive = (float(linear), float(angular), float(vertical))
        self._last_link_at = time.monotonic()

    def drive(
        self,
        linear: float,
        angular: float,
        vertical: float = 0.0,
        *,
        stop_lead_s: float = TELEOP_RELEASE_S,
    ) -> None:
        """Teleop while flying: along the heading, turning, climbing or
        descending, within the drone's teleop limits. A zero command hovers
        at the stop point `stop_lead_s` of the drone's velocity ahead
        (adapters/drone_teleop.py): where a moving drone decelerates to
        without reversing, where it is when it does not move. Take-off,
        landing and the way home belong to the supervisor, so a drive then
        does nothing; Stop (hover) interrupts them."""
        with self._goal_lock:
            if self.supervisor.state != FLYING:
                self._end_teleop()
                return
            self._cancel_nav()
            self.goal = None
            self.planned_path = []
            self.nav_status = "idle"
            command = teleop_command(linear, angular, vertical, self.flight_config)
            now = time.monotonic()
            if not command.moving:
                self._release_teleop(now, stop_lead_s)
                return
            previous = self._teleop_command
            velocity = self._fresh_velocity(now)
            if not self.teleop.active:
                # From the drone's own speed: a drive resumed right after a
                # release (a zero packet between two) carries on smoothly.
                self.teleop.start(self._pose_tuple(), now, velocity)
            elif previous is not None:
                # A released key stops that push, at the axis's stop point:
                # where the drone is when held back by a wall.
                self.teleop.reanchor(
                    self._pose_tuple(),
                    horizontal=_released(previous.forward_mps, command.forward_mps),
                    vertical=_released(previous.climb_mps, command.climb_mps),
                    velocity=velocity,
                )
            self._teleop_command = command
            self._last_drive_at = now
            self.mode = "teleop"

    def operator_cancel_goal(self) -> int:
        """An operator cancellation ends a return in hover. Internal cancels
        (claims and map-epoch recovery) must keep their return intent."""
        with self._goal_lock:
            if self.supervisor.state == RETURNING:
                self._apply(self.supervisor.stop(self._flight_inputs(time.monotonic())))
            return self.cancel()

    def cancel(self) -> int:
        """Cancel the goal; navigation or exploration takes over from here
        (objective claims, exploration start), so teleop is retired too."""
        with self._goal_lock:
            teleop = (
                self._teleop_command is not None
                or self.teleop.active
                or getattr(self, "_teleop_release_owned", False)
            )
            self._retire_teleop()
            if teleop:
                # Teleop's last target may lead the drone by up to leash_m
                # (into a wall), and nothing else replaces it until a route
                # starts: hold where the drone is.
                self._hold_here()
            return super().cancel()

    def _retire_teleop(self) -> None:
        """Ownership has passed to a route or a supervisor hold: drop the
        teleop command, its setpoint and a latched drive. Not called from
        `_cancel_nav`, which every drive goes through."""
        self._pending_drive = None
        self._end_teleop()

    def _end_teleop(self) -> None:
        self._teleop_release_owned = False
        self._teleop_command = None
        self._last_drive_at = 0.0
        self.teleop.stop()
        if self.mode == "teleop":
            self.mode = "idle"

    def _fresh_velocity(self, now: float):
        """The drone's world velocity from fresh odometry, None without it."""
        if self._odom_at is None or now - self._odom_at > ODOMETRY_STALE_S:
            return None
        return self._velocity

    def _release_teleop(self, now: float, stop_lead_s: float) -> None:
        """End teleop holding the stop point of the drone's motion (lane
        drone-smooth): not its pose, which a moving drone overshoots and
        flies back to. Without teleop, a hover where the drone is."""
        if self.teleop.active:
            pose = self._pose_tuple()
            hold = self.teleop.release(
                pose,
                self._fresh_velocity(now),
                stop_lead_s,
                self.ground.top(pose[0], pose[1]),
            )
            self._end_teleop()
            self._teleop_release_owned = True
            self.mode = "idle"
            self._publish_setpoint(hold)
            self._publish_source(SOURCE_ADAPTER)
            return
        self._end_teleop()
        self.mode = "idle"
        self._hold_here()

    def _pose_tuple(self) -> tuple[float, float, float, float]:
        pose = self.map_pose()
        return (pose["x"], pose["y"], pose.get("z", 0.0), pose["yaw"])

    def _teleop_tick(self) -> None:
        """Move the teleop setpoint; on the 20 Hz watchdog timer."""
        with goal_lock_if_free(self) as held:
            if not held or self._teleop_command is None:
                return
            if self.supervisor.state != FLYING:
                self._end_teleop()
                return
            pose = self._pose_tuple()
            hold = self.teleop.step(
                time.monotonic(),
                pose,
                self._teleop_command,
                self.ground.top(pose[0], pose[1]),
            )
            self._publish_setpoint(hold)
            self._publish_source(SOURCE_ADAPTER)

    def _watchdogs(self) -> None:
        super()._watchdogs()
        self._teleop_tick()

    def drive_watchdog(self) -> None:
        """The deadman, as for the ground robots: teleop input older than
        drive_timeout_s hovers the drone. Keyed on the moving teleop
        setpoint, not on `mode`, which the GUI's set_mode can overwrite."""
        if self._teleop_command is None or self._last_drive_at == 0.0:
            return
        if time.monotonic() - self._last_drive_at <= self._cfg_timeout(
            "drive_timeout_s"
        ):
            return
        with goal_lock_if_free(self) as held:
            if held and self._teleop_command is not None:
                self.drive(0.0, 0.0, stop_lead_s=TELEOP_STOP_S)

    # `link_watchdog` and `stop_teleop` are AdapterLinkMixin's: a lost link
    # stops teleop only, through `_stop_teleop` -> `drive(0, 0)`, which
    # hovers. Scouting, routes and the supervisor's flight carry on.

    def _teleop_in_progress(self) -> bool:
        return self._teleop_command is not None or super()._teleop_in_progress()

    def _stop_teleop(self) -> None:
        """Hover a teleoperated drone and drop a latched drive, whatever
        `mode` says."""
        self._pending_drive = None
        if self._teleop_command is not None or self.mode == "teleop":
            self.drive(0.0, 0.0, stop_lead_s=TELEOP_STOP_S)

    # ------------------------------------------------------------ status

    def _add_camera_goal(self, position, pose):
        """Navigation-frame `z` and the 3D camera goal, from the one pose the
        runtime projected the hit with."""
        ground = pose.get("z", 0.0) - self.base_height
        position["z"] = round(ground + position["height"], 3)
        top = self.ground.top(position["x"], position["y"])
        position["surface"] = (
            "top"
            if top is not None and abs(position["z"] - top) <= CAMERA_TOP_TOLERANCE_M
            else "side"
        )
        # The flight state first: a drone that cannot take a route now gets
        # no goal, and one that has never flown has no ground to place it on.
        refusal = self.supervisor.route_refusal("navigate")
        if refusal is not None:
            if self.supervisor.state == LANDED:
                position["camera_goal_reason"] = "not_flying"
            else:
                position["camera_goal_reason"] = "busy"
                position["camera_goal_refusal"] = refusal
            return
        target_z = (
            top + DRONE_GOAL_ABOVE_SURFACE_M
            if position["surface"] == "top"
            else position["z"]
        )
        goal, refusal = self._camera_goal(position, pose, target_z)
        if goal is not None:
            position["camera_goal"] = goal
        else:
            position["camera_goal_reason"] = refusal

    def _camera_goal(self, hit, pose, target_z):
        """Back off and clamp on the adapter, where the map and band live.

        The server must keep this complete goal: recomputing XY from newer
        telemetry would apply a safe height at a different ground/ceiling cell.
        """
        radius = self._footprint_radius()
        dx, dy = hit["x"] - pose["x"], hit["y"] - pose["y"]
        distance = math.hypot(dx, dy)
        kept = distance - (radius + CAMERA_GOAL_CLEARANCE_M)
        if not math.isfinite(kept) or kept < 0.0:
            return None, "too_close"
        x, y = pose["x"] + dx * kept / distance, pose["y"] + dy * kept / distance
        band = self._goal_height_band(x, y, target_z)
        if band is None:
            return None, "no_safe_height"
        low, high, beside_wall = band
        if hit["surface"] == "side" and hit["z"] > pose["z"]:
            # The depth camera may see a roof before the lidar does. Treat
            # any upper side hit conservatively as a possible ceiling.
            high = min(
                high, hit["z"] - self.flight_config.base_height_m - SCOUT_BAND_MARGIN_M
            )
        if not all(math.isfinite(v) for v in (low, high, target_z)):
            return None, "no_safe_height"
        if low > high:
            return None, "too_close" if beside_wall else "no_safe_height"
        return {
            "x": x,
            "y": y,
            "z": min(max(target_z, low), high),
            "yaw": math.atan2(dy, dx),
        }, None

    def _footprint_radius(self) -> float:
        corners = [math.hypot(x, y) for x, y in self.cfg.get("footprint", ())]
        return max(corners) if corners else self.flight_config.footprint_radius_m

    def _goal_height_band(self, x, y, z, *, local_only=False):
        """(low, high, beside_wall) for base_link at a goal at (x, y), about
        height z: the height band over the ground there, less the 0.15 m
        margins, and below any obstacle cell touching the footprint; None
        without ground. `beside_wall`: the cell capping `high` belongs to a
        wall standing on that floor, not to an overhead obstacle."""
        ground = self._ground_under(x, y, z, local_only=local_only)
        if ground is None:
            return None
        low, high = self._base_height_band()
        low += ground + SCOUT_BAND_MARGIN_M
        high += ground - SCOUT_BAND_MARGIN_M
        # Count cells intersecting the footprint, not only their centres.
        # Their bottom faces bound the ceiling, keeping the body's top and
        # the same safety margin below even a cell at the footprint's edge.
        cell = self.obstacles.cell_m
        cells = self.obstacles.near(
            x,
            y,
            ground,
            self._footprint_radius() + cell / math.sqrt(2),
            high
            - ground
            + self.flight_config.base_height_m
            + SCOUT_BAND_MARGIN_M
            + cell,
        )
        bottoms = cells[:, 2] - cell / 2
        floor_clutter = ground + 0.3
        ceilings = bottoms[bottoms > floor_clutter]
        # A capping cell within one cell of the clutter cut-off belongs to a
        # wall standing on this floor beside or ahead of the goal, not to an
        # overhead obstacle: the goal is too close to that wall.
        beside_wall = False
        if len(ceilings):
            lowest = float(ceilings.min())
            beside_wall = lowest <= floor_clutter + cell + 1e-9
            high = min(
                high,
                lowest - self.flight_config.base_height_m - SCOUT_BAND_MARGIN_M,
            )
        return low, high, beside_wall

    def _navigate_goal_z(self, goal) -> float:
        """Clamp over mapped ground at the endpoint, never the drone's floor.
        Without ground there, only an explicit 3-D altitude may go to MGG
        for body certification. A 2-D click is refused, not guessed.
        """
        frame = str(goal.get("frame_id") or self.navigation_frame).lstrip("/")
        if frame != str(self.navigation_frame).lstrip("/"):
            raise ValueError(f"drone goal in frame {frame!r}, not its navigation frame")
        x, y = float(goal["x"]), float(goal["y"])
        z = float(goal["z"]) if "z" in goal else float(self.map_pose()["z"])
        if not all(math.isfinite(v) for v in (x, y, z)):
            raise ValueError(NO_SAFE_HEIGHT_AT_GOAL)
        band = self._goal_height_band(x, y, z, local_only=True)
        if band is None:
            # An explicit 3-D endpoint supplies its own altitude. MGG must
            # certify the goal body; an unseen column is not a local floor.
            if "z" in goal:
                return z
            raise ValueError(
                "no mapped ground or free space at that point yet; "
                "explore closer or pick a mapped point"
            )
        if not all(math.isfinite(v) for v in band[:2]):
            raise ValueError(NO_SAFE_HEIGHT_AT_GOAL)
        low, high, _beside_wall = band
        if low > high:
            raise ValueError(NO_SAFE_HEIGHT_AT_GOAL)
        return min(max(z, low), high)

    def objective_goal_refusal(self, objective: str, goal) -> str | None:
        """Session pre-claim hook, under the goal lock: a navigate endpoint
        with no safe height at its xy is refused before it is claimed, so
        the route being flown is kept. A malformed goal is left to the
        planner's own checks."""
        if objective != "navigate" or not isinstance(goal, dict):
            return None
        try:
            self._navigate_goal_z(goal)
        except (KeyError, TypeError):
            return None
        except ValueError as exc:
            reason = str(exc)
            self.supervisor._alert("objective_refused", "warn", reason)
            return reason
        return None

    def flight_navigate_goal(self, goal):
        """Objective-planning hook, at every resolve of a navigate goal (a
        replan's fresh transform included): the endpoint's xy is kept and
        its z held into the safe band there. ValueError, and the alert,
        when there is none: the objective fails."""
        try:
            z = self._navigate_goal_z(goal)
        except ValueError as exc:
            self.supervisor._alert("objective_refused", "warn", str(exc))
            raise
        requested = float(goal.get("z", self.map_pose()["z"]))
        if abs(z - requested) > NAVIGATE_CLAMP_LOG_M:
            self.node.get_logger().info(
                f"[{self.id}] navigate endpoint at ({goal['x']:.2f}, "
                f"{goal['y']:.2f}) flown at z={z:.2f}, not {requested:.2f}: "
                "held into the safe height band there"
            )
        return {**goal, "z": z}

    def navigation_ready(self) -> bool:
        planner = getattr(self, "objective_planner", None)
        client = getattr(planner, "client", None)
        return self._ego_state is not None and (
            client is None or client.service_is_ready()
        )

    def recover_nav_if_down(self) -> bool:
        return False  # No Nav2 to recover on a drone.

    def capabilities(self) -> list[str]:
        return [*super().capabilities(), "battery", "flight"]

    def flight_counters(self) -> dict:
        """Counters the judge flags (diag-drone4 §5 G3), cumulative since
        the adapter started: occupied starts handled, and seconds EGO
        waited short of a route's goal."""
        route = self._goal_handle
        return {
            "occupied_starts": self._occupied_starts,
            "short_of_goal_s": round(self._short_of_goal_s, 1),
            "settling_s": round(self._settling_s, 1),
            "scouting_exclusion_publications": getattr(
                getattr(self, "_scouting_exclusions", None), "publications", 0
            ),
            **self._route_counters,
            "ego_restarts": getattr(self, "_ego_restarts", 0),
            "scan_clearing_skipped": getattr(self, "_scan_clearing_skipped", 0),
            "min_wall_clearance_m": _finite_or_none(
                getattr(self, "_min_wall_clearance_m", math.inf)
            ),
            "wall_refusals": list(getattr(self, "_wall_refusals", ())),
            "wall_evidence_dropped": getattr(self, "_wall_evidence_dropped", 0),
            "last_ego_event": self._last_ego_event,
            "ego_endpoint": (
                {
                    "point": route.target(),
                    "frame_id": route.frame_id,
                    "final": route.is_final(),
                }
                if isinstance(route, EgoRoute)
                else None
            ),
        }

    def _current_space_above_clear(self, now: float) -> bool:
        if (
            self.supervisor.state == LANDED
            and self._last_landed_clear is not None
            and now - self._last_landed_clear[0] <= 0.5
        ):
            return self._last_landed_clear[1]
        inputs = self._flight_inputs(now)
        clear = self._space_above_clear(inputs)
        if self.supervisor.state == LANDED:
            self._last_landed_clear = (now, clear)
        return clear

    def state(self):
        state = super().state()
        pose = self.map_pose()
        now = time.monotonic()
        clear = self._current_space_above_clear(now)
        state["battery"] = round(self.battery_model.charge, 3)
        state["flight"] = {
            **self.supervisor.telemetry(now, pose.get("z"), space_above_clear=clear),
            **self.flight_counters(),
        }
        return state
