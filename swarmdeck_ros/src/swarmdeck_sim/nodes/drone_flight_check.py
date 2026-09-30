#!/usr/bin/env python3
"""Fly the simulated drone through a scripted check and report as JSON.

Runs in the `drone` container of a `sim-up --scenario drone_subt` stack (the
drone alone in the SubT hangar, facing the tunnel):

    docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash \
      && source /opt/ego/install/setup.bash \
      && python3 /app/swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py \
         --robot robot_0 --speeds 3 5'

Phases: record the EGO planner's subscriptions (it must read the drone's
odometry and its odom-frame cloud); arm and take off to 1.2 m; hover 5 s; for
each speed, a straight PositionCommand line through the gate into the tunnel
(the setpoint bridge in `ego` mode, with its configured lead) and back; into
the hangar wall at 1 m/s (a crash must be reported); land and disarm. Sensor
rates are counted per simulated second. Coordinates are the drone's odometry
frame, which starts at its spawn pose (world x = -14.5, y = 0, facing +x); the
hangar wall is at world y = +5.5.

With --ego, EGO-Planner flies instead of the scripted lines and wall: after
the hover, the bridge switches to `ego` and the check sends EGO_LEGS as goals
on /<robot>/ego/goal (through the gate into the tunnel and back), recording
traj_server's command rate, gaps and ages, EGO's replan rate and FSM states,
and collisions; then the adapter takes over again for the landing. A leg
timeout, a collision, an exception or Ctrl-C anywhere from handing the drone
to EGO until handing it back stops the goals and runs the failure path
instead, with Ctrl-C deferred: cancel EGO, switch the bridge to the adapter
and hold at the current pose, land vertically in place, and disarm once
fresh odometry confirms touchdown or the landing times out. Every stage runs
even if an earlier one fails. The report names the failure and the check
exits 2.

--ego publishes on EGO's legacy `goal` and `cancel` topics, so it needs a
session with `fleet.drone.ego_commands: legacy` (configs/1drone_subt.yaml).
EGO launched for ordered commands (the default; `fsm/ordered_commands`)
subscribes only its ordered `command` topic and would ignore every goal: the
check sees that in EGO's subscriptions and refuses before take-off.

The wall counts as hit when ARGoS reports a contact or when ground truth shows
the drone stalled at the wall with its setpoint beyond it: ARGoS's contact
flag reports penetration only, and Jolt holds a drone resting against a wall
at zero separation, so the flag alone misses most resting contacts.

Run it once per freshly started stack: the setpoint bridge ignores trajectory
ids it has already seen, and the check numbers its lines from 1.

Exit status 0 when every check passes, 2 otherwise. Tracking error is
reported, not gated.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from collections import deque

import numpy as np

TAKEOFF_HEIGHT_M = 1.2
HOVER_DRIFT_MAX_M = 0.2
HOVER_Z_STD_MAX_M = 0.05
WALL_WORLD_Y = 5.5
WALL_PENETRATION_MAX_M = 0.05
# The drone's centre stops about 0.25 m short of the wall face (ARGoS's
# jolt_drone_mesh_subt: max y 5.24); its reach bound is 4.5, as there.
WALL_REACH_WORLD_Y = 4.5
WALL_SPEED_MPS = 1.0
WALL_TARGET_OFFSET_M = 7.0  # odom +y: world y = 7, beyond the wall
# A stall: ground-truth |dy/dt| below this for this long, at or past the reach.
STALL_SPEED_MAX_MPS = 0.05
STALL_HOLD_S = 1.0
LANDED_HEIGHT_MAX_M = 0.05
# Nominal rates: every exchange (10 Hz) for odometry, IMU and lidar, 5 Hz for
# the camera; 90 % of it is healthy.
SENSOR_RATE_MIN_HZ = {"odom": 9.0, "imu": 9.0, "lidar": 9.0, "camera": 4.5}
LINE_START = (2.0, 0.0)  # odom: world x = -12.5, in front of the gate
LINE_LENGTH_M = 24.0  # to world x = 11.5, inside the first tunnel tile
EGO_NODE = "ego_planner"
EGO_NAMESPACE_TEMPLATE = "/{robot}/ego"  # deploy/drone/drone.launch.py
EGO_INPUT_TEMPLATES = (
    "/{robot}/scan/points_odom",
    "/{robot}/scan/origin_odom",
    "/{robot}/odom",
)
# EGO's command topics: the legacy pair --ego publishes on, or the ordered
# topic EGO subscribes instead with fsm/ordered_commands (adapters/ego_link.py).
EGO_LEGACY_COMMAND_TEMPLATES = ("/{robot}/ego/goal", "/{robot}/ego/cancel")
EGO_ORDERED_COMMAND_TEMPLATE = "/{robot}/ego/command"


class FlightCheckAborted(RuntimeError):
    """Stop publishing flight commands after a safety or acquisition failure."""


class FlightArmGuard:
    """Retry only initial acquisition; a later disarm is authoritative."""

    def __init__(self, disarm_on_timeout=None, wait_for_disarm=None):
        self.disarm_on_timeout = disarm_on_timeout
        self.wait_for_disarm = wait_for_disarm
        self.deadline = None
        self.acknowledged = False
        self.landing = False
        self.error = None

    def begin(self, now):
        self.deadline = now + 10.0

    def feedback(self, armed):
        if self.deadline is None:
            return
        if armed:
            self.acknowledged = True
        elif self.acknowledged and not self.landing:
            self.error = "drone unexpectedly disarmed; aborting flight commands"

    def disarm(self):
        self.landing = True

    def command(self, now):
        if self.error:
            raise FlightCheckAborted(self.error)
        if self.landing:
            return False
        if self.deadline is None or self.acknowledged:
            return None
        if now >= self.deadline:
            self.error = "arming timed out; aborting flight commands"
            # Feedback may have been lost after a successful arm. Revoke it
            # once, before aborting, rather than leaving the drone climbing.
            if self.disarm_on_timeout is not None:
                self.disarm_on_timeout()
                if self.wait_for_disarm is not None:
                    self.wait_for_disarm()
            raise FlightCheckAborted(self.error)
        return True


def line_command(start, speed, length, t):
    """(x, y, vx, vy, done): a constant-speed line along +x, then a stop."""
    travelled = speed * t
    if travelled >= length:
        return start[0] + length, start[1], 0.0, 0.0, True
    return start[0] + travelled, start[1], speed, 0.0, False


def tracking_summary(errors):
    if not errors:
        nan = float("nan")
        return {"mean_m": nan, "p95_m": nan, "max_m": nan, "samples": 0}
    values = np.asarray(errors, dtype=float)
    return {
        "mean_m": float(values.mean()),
        "p95_m": float(np.percentile(values, 95)),
        "max_m": float(values.max()),
        "samples": int(values.size),
    }


def rate_hz(count, span_s):
    return count / span_s if span_s > 0.0 else 0.0


def stalled_at_wall(track):
    """Whether ground truth `track`, (simulated stamp, world y) pairs taken
    while the setpoint moves toward and then beyond the wall, holds at or past
    the reach with |dy/dt| below STALL_SPEED_MAX_MPS for STALL_HOLD_S."""
    held_since = None
    for (t0, y0), (t1, y1) in zip(track, track[1:]):
        if t1 <= t0:
            continue
        if y1 >= WALL_REACH_WORLD_Y and abs(y1 - y0) / (t1 - t0) < STALL_SPEED_MAX_MPS:
            if held_since is None:
                held_since = t0
            if t1 - held_since >= STALL_HOLD_S - 1e-9:
                return True
        else:
            held_since = None
    return False


def missing_ego_inputs(robot, subscriptions):
    """The EGO inputs absent from `subscriptions` (None: the node was not
    found, so all of them)."""
    wanted = [template.format(robot=robot) for template in EGO_INPUT_TEMPLATES]
    return [topic for topic in wanted if topic not in (subscriptions or [])]


def ego_command_mode(robot, subscriptions):
    """How EGO takes goals, from its subscriptions: "legacy" (goal and
    cancel, what --ego publishes), "ordered" (the ordered command topic
    only), or None (neither seen)."""
    topics = subscriptions or []
    legacy = [template.format(robot=robot) for template in EGO_LEGACY_COMMAND_TEMPLATES]
    if all(topic in topics for topic in legacy):
        return "legacy"
    if EGO_ORDERED_COMMAND_TEMPLATE.format(robot=robot) in topics:
        return "ordered"
    return None


def check_failures(report):
    failures = []
    missing = report["ego_inputs"]["missing"]
    if missing:
        failures.append(f"EGO planner does not subscribe {', '.join(missing)}")
    if not report["takeoff_reached"]:
        failures.append("take-off height not reached")
    hover = report["hover"]
    if not hover["drift_m"] <= HOVER_DRIFT_MAX_M:
        failures.append(f"hover drifted {hover['drift_m']:.2f} m")
    if not hover["z_std_m"] <= HOVER_Z_STD_MAX_M:
        failures.append(f"hover height varied by {hover['z_std_m']:.3f} m")
    for speed, line in report["speeds"].items():
        if not line["ego_engaged"]:
            failures.append(f"the bridge never flew the {speed} m/s line in ego mode")
    wall = report.get("wall")
    if wall is not None:
        if not wall["collided"]:
            failures.append("no collision (contact or stall) at the hangar wall")
        if not wall["max_world_y"] <= WALL_WORLD_Y + WALL_PENETRATION_MAX_M:
            failures.append(f"passed the wall to y = {wall['max_world_y']:.2f}")
        if not wall["max_world_y"] >= WALL_REACH_WORLD_Y:
            failures.append(
                f"stopped short of the wall at y = {wall['max_world_y']:.2f}"
            )
    landed = report["landed"]
    if not (landed["disarmed"] and landed["height_m"] <= LANDED_HEIGHT_MAX_M):
        failures.append("did not land and disarm")
    for sensor, minimum in SENSOR_RATE_MIN_HZ.items():
        rate = report["rates_hz"][sensor]
        if not rate >= minimum:
            failures.append(f"{sensor} at {rate:.1f} Hz < {minimum}")
    return failures


# The healthy flight chain (as in deploy/drone/ego_dds_probe.py), measured in
# the full stack: traj_server at about 100 Hz with no long gaps and fresh
# commands, and EGO replanning at least every two seconds while flying.
EGO_THRESHOLDS = {
    "rate_hz_min": 90.0,
    "gap_p99_s_max": 0.03,
    "age_p99_s_max": 0.02,
    "replan_rate_hz_min": 0.5,
}
# Odometry-frame goals: through the gate into the tunnel and back.
EGO_LEGS = [(26.0, 0.0), (2.0, 0.0)]
EGO_ARRIVAL_M = 0.5
EGO_LEG_TIMEOUT_S = 60.0
# The EGO failure path: an adapter hold at the current pose, then a vertical
# landing in place, the setpoint descending at the landing speed but never
# more than LANDING_SETPOINT_BELOW_MAX_M below the drone.
EGO_RECOVERY_HOLD_S = 2.0
LANDING_SPEED_MPS = 0.3
LANDING_SETPOINT_BELOW_MAX_M = 0.5
LANDING_TIMEOUT_S = 30.0
DISARM_REPEAT_S = 3.0
# Touchdown: for TOUCHDOWN_HOLD_S the height stays within TOUCHDOWN_Z_BAND_M,
# at most TOUCHDOWN_HEIGHT_MAX_M above the start height, while the setpoint
# sits at least TOUCHDOWN_SETPOINT_BELOW_M below the drone: it rests on
# something rather than hovering.
TOUCHDOWN_HOLD_S = 1.0
TOUCHDOWN_Z_BAND_M = 0.02
TOUCHDOWN_HEIGHT_MAX_M = 0.3
TOUCHDOWN_SETPOINT_BELOW_M = 0.3
# Only fresh, distinct odometry confirms it: the newest sample at most
# TOUCHDOWN_FRESH_S old, at least TOUCHDOWN_MIN_SAMPLES over the window and no
# gap longer than TOUCHDOWN_MAX_GAP_S (odometry is 10 Hz).
TOUCHDOWN_FRESH_S = 0.3
TOUCHDOWN_MIN_SAMPLES = 5
TOUCHDOWN_MAX_GAP_S = 0.3
LANDING_STEP_S = 0.05


def command_stats(arrivals, stamps):
    arrivals = np.asarray(arrivals, dtype=float)
    ages = arrivals - np.asarray(stamps, dtype=float)
    gaps = np.diff(arrivals)
    span = arrivals[-1] - arrivals[0] if arrivals.size > 1 else 0.0
    nan = float("nan")
    return {
        "count": int(arrivals.size),
        "rate_hz": (arrivals.size - 1) / span if span > 0 else 0.0,
        "gap_p99_s": float(np.percentile(gaps, 99)) if gaps.size else nan,
        "age_p99_s": float(np.percentile(ages, 99)) if ages.size else nan,
    }


def ego_failures(ego):
    failures = []
    if ego["legs_reached"] < ego["legs"]:
        failures.append(f"EGO reached {ego['legs_reached']} of {ego['legs']} goals")
    if ego["collided"]:
        failures.append("collision during the EGO flight")
    commands = ego["commands"]
    if not commands["rate_hz"] >= EGO_THRESHOLDS["rate_hz_min"]:
        failures.append(f"command rate {commands['rate_hz']:.1f} Hz")
    if not commands["gap_p99_s"] <= EGO_THRESHOLDS["gap_p99_s_max"]:
        failures.append(f"command gap p99 {commands['gap_p99_s']:.3f} s")
    if not commands["age_p99_s"] <= EGO_THRESHOLDS["age_p99_s_max"]:
        failures.append(f"command age p99 {commands['age_p99_s']:.3f} s")
    if not ego["replan_rate_hz"] >= EGO_THRESHOLDS["replan_rate_hz_min"]:
        failures.append(f"replan rate {ego['replan_rate_hz']:.2f} Hz")
    if ego.get("failure"):
        failures.append(f"EGO flight stopped: {ego['failure']}")
    recovery = ego.get("recovery")
    if recovery is not None:
        if not recovery["touchdown"]:
            failures.append("landing timed out; disarmed without a confirmed touchdown")
        for error in recovery.get("errors", []):
            failures.append(f"EGO recovery error: {error}")
        if recovery.get("deferred_interrupts"):
            failures.append("interrupted during the EGO recovery (deferred)")
    return failures


class DeferredSigint:
    """Within the block, SIGINT (Ctrl-C) is counted in `received` instead of
    raising KeyboardInterrupt; the previous handler returns afterwards. Off
    the main thread, where Python cannot install handlers, nothing changes."""

    def __enter__(self):
        self.received = 0
        self.previous = None
        try:
            self.previous = signal.signal(signal.SIGINT, self._record)
        except ValueError:
            pass
        return self

    def _record(self, _signum, _frame):
        self.received += 1

    def __exit__(self, *_exc):
        if self.previous is not None:
            signal.signal(signal.SIGINT, self.previous)
        return False


def describe_exception(exc):
    return ": ".join(filter(None, (type(exc).__name__, str(exc))))


def fly_ego_phase(
    legs, activate, fly_leg, summarize, hand_over, recover, defer=DeferredSigint
):
    """The EGO phase, from handing the drone to EGO to handing it back.

    - `activate()` hands the drone to EGO.
    - `fly_leg(goal)` returns "reached", "timeout" or "collision". The first
      failure stops the legs; no further goals are sent.
    - `summarize(legs_reached)` builds the report's EGO entry.
    - `hand_over()` returns the drone to adapter setpoints.

    A failed leg, or an exception or interruption (KeyboardInterrupt)
    anywhere from `activate()` through `hand_over()`, runs `recover()` with
    SIGINT deferred. Returns (summary, failure or None, recovery or None),
    the recovery with the SIGINTs deferred during it in
    "deferred_interrupts". After a failure the summary is rebuilt once the
    drone is down. Anything other than Exception and KeyboardInterrupt
    propagates after `recover()`.
    """
    reached, failure, recovery, summary = 0, None, None, None
    where = "during activation"
    completed = False
    try:
        activate()
        for number, goal in enumerate(legs, start=1):
            where = f"on leg {number}"
            outcome = fly_leg(goal)
            if outcome != "reached":
                failure = f"{outcome} on leg {number}"
                break
            reached += 1
        where = "while summarizing"
        summary = summarize(reached)
        if failure is None:
            where = "during the hand-over"
            hand_over()
            completed = True
    except (Exception, KeyboardInterrupt) as exc:
        failure = f"interrupted {where}: {describe_exception(exc)}"
    finally:
        if not completed:
            with defer() as deferred:
                recovery = recover()
            recovery["deferred_interrupts"] = deferred.received
    if not completed:
        summary = summarize(reached)
    return summary, failure, recovery


def recover_from_ego(
    cancel,
    adapter_hold,
    land_until,
    disarm,
    clock=time.monotonic,
    pause=time.sleep,
    log=lambda message: print(message, file=sys.stderr),
    sleep=time.sleep,
):
    """The EGO failure path, in order: cancel EGO; switch the bridge to the
    adapter and hold at the current pose; land vertically in place; disarm.

    Every stage runs even when an earlier one raised. `land_until(deadline)`
    returns True on a confirmed touchdown and False at the deadline,
    LANDING_TIMEOUT_S after the landing starts. A landing that raises is
    retried, after `pause`, until that one deadline, so disarm is attempted
    only after a confirmed touchdown or the deadline. When `pause` raises,
    a plain `sleep` of at most LANDING_STEP_S, bounded by the deadline, paces
    the retries instead; if that raises too, the retries stop and the
    recovery goes on to disarm rather than retry unthrottled.

    Errors from any stage or from `pause` are recorded and continue the
    recovery; each distinct error is logged once, best-effort (a failing
    `log` is ignored), and counted rather than repeated. Returns
    {"touchdown", "landing_timed_out", "errors"}.
    """
    counts = {}  # error -> occurrences, in first-seen order

    def record(name, exc):
        error = f"{name}: {describe_exception(exc)}"
        counts[error] = counts.get(error, 0) + 1
        if counts[error] == 1:
            try:
                log(f"EGO recovery: {error}")
            except (Exception, KeyboardInterrupt):
                pass

    failed = object()

    def stage(name, action):
        try:
            return action()
        except (Exception, KeyboardInterrupt) as exc:
            record(name, exc)
            return failed

    stage("cancel", cancel)
    stage("adapter hold", adapter_hold)
    deadline = clock() + LANDING_TIMEOUT_S
    touchdown = False
    while True:
        landed = stage("landing", lambda: land_until(deadline))
        if landed is not failed or clock() >= deadline:
            touchdown = landed is True
            break
        if stage("retry pause", lambda: pause(LANDING_STEP_S)) is failed:
            wait = max(0.0, min(LANDING_STEP_S, deadline - clock()))
            if stage("retry wait", lambda: sleep(wait)) is failed:
                break
    stage("disarm", disarm)
    return {
        "touchdown": touchdown,
        "landing_timed_out": not touchdown,
        "errors": [
            error if count == 1 else f"{error} (x{count})"
            for error, count in counts.items()
        ],
    }


def touchdown_confirmed(samples, now, setpoint_z, z0):
    """Whether odometry `samples`, (receipt time, stamp or None, z) in arrival
    order, show the drone resting on the ground now.

    Only distinct samples count: a sample's time is its stamp, or its receipt
    time without one, and a sample no newer than the one before is dropped.
    The newest retained sample must have arrived at most TOUCHDOWN_FRESH_S
    ago; the history must reach back TOUCHDOWN_HOLD_S from it with at least
    TOUCHDOWN_MIN_SAMPLES samples, no gap over TOUCHDOWN_MAX_GAP_S and only
    finite heights. Over that window the height stays within TOUCHDOWN_Z_BAND_M, at most
    TOUCHDOWN_HEIGHT_MAX_M above `z0`, with the setpoint at least
    TOUCHDOWN_SETPOINT_BELOW_M below the drone. Stale, sparse or non-finite
    odometry is never a touchdown.
    """
    distinct = []  # (sample time, receipt time, z)
    for receipt, stamp, z in samples:
        t = stamp if stamp is not None else receipt
        if not distinct or t > distinct[-1][0]:
            distinct.append((t, receipt, z))
    # Freshness is that of the newest retained sample: a duplicate or
    # out-of-order arrival must not refresh a stale history.
    if not distinct or now - distinct[-1][1] > TOUCHDOWN_FRESH_S:
        return False
    newest_t, _receipt, z = distinct[-1]
    start = None
    for i, (t, _receipt, _z) in enumerate(distinct):
        if t <= newest_t - TOUCHDOWN_HOLD_S + 1e-9:
            start = i
    if start is None:
        return False
    window = distinct[start:]
    times = [t for t, _receipt, _z in window]
    heights = [height for _t, _receipt, height in window]
    return (
        len(window) >= TOUCHDOWN_MIN_SAMPLES
        and all(math.isfinite(height) for height in heights)
        and max(b - a for a, b in zip(times, times[1:])) <= TOUCHDOWN_MAX_GAP_S
        and max(heights) - min(heights) <= TOUCHDOWN_Z_BAND_M
        and z - z0 <= TOUCHDOWN_HEIGHT_MAX_M
        and z - setpoint_z >= TOUCHDOWN_SETPOINT_BELOW_M
    )


def land_in_place(z_start, z0, deadline, clock, odometry, publish_height, spin):
    """Descend in place until a confirmed touchdown (True) or the deadline
    (False). The setpoint falls at LANDING_SPEED_MPS but never more than
    LANDING_SETPOINT_BELOW_MAX_M below the latest height. `odometry()` returns
    the samples received so far (see touchdown_confirmed); only those that
    arrive during this landing count."""
    since = clock()
    target = z_start
    while clock() < deadline:
        fresh = [s for s in odometry() if s[0] >= since]
        target -= LANDING_SPEED_MPS * LANDING_STEP_S
        if fresh and math.isfinite(fresh[-1][2]):
            target = max(target, fresh[-1][2] - LANDING_SETPOINT_BELOW_MAX_M)
        publish_height(target)
        spin(LANDING_STEP_S)
        fresh = [s for s in odometry() if s[0] >= since]
        if touchdown_confirmed(fresh, clock(), target, z0):
            return True
    return False


def run_check(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", default="robot_0")
    ap.add_argument("--speeds", type=float, nargs="+", default=[3.0, 5.0])
    ap.add_argument(
        "--ego",
        action="store_true",
        help="fly EGO_LEGS with EGO-Planner instead of the scripted lines and "
        "wall; needs a session with fleet.drone.ego_commands: legacy "
        "(configs/1drone_subt.yaml): EGO ignores these legacy goals otherwise",
    )
    args = ap.parse_args(argv)

    import rclpy
    from rclpy.duration import Duration
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from quadrotor_msgs.msg import PositionCommand
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, Imu, PointCloud2
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Bool, Empty, String
    from traj_utils.msg import Bspline

    # rclpy's SIGINT handler shuts the context down, and the EGO failure path
    # could then not publish: keep Python's KeyboardInterrupt instead.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("drone_flight_check")
    r = args.robot
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_source = node.create_publisher(String, f"/{r}/flight/setpoint_source", latched)
    pub_setpoint = node.create_publisher(
        PoseStamped, f"/{r}/flight/adapter_setpoint", 10
    )
    pub_arm = node.create_publisher(Bool, f"/{r}/flight/arm", 10)
    pub_command = node.create_publisher(
        PositionCommand, f"/{r}/flight/position_cmd", 10
    )
    state = {
        "odom": None,
        "truth": None,
        "truth_stamp": None,
        "collided": False,
        "armed": False,
        "status": None,
        "sim": 0.0,
        "counts": {"odom": 0, "imu": 0, "lidar": 0, "camera": 0},
    }

    arm_guard = FlightArmGuard(
        disarm_on_timeout=lambda: pub_arm.publish(Bool(data=False)),
        wait_for_disarm=lambda: pub_arm.wait_for_all_acked(Duration(seconds=0.2)),
    )

    def on_armed(msg):
        state["armed"] = bool(msg.data)
        arm_guard.feedback(state["armed"])

    odom_samples = deque(maxlen=200)  # (receipt, stamp or None, z)

    def on_odom(msg):
        p = msg.pose.pose.position
        state["odom"] = (p.x, p.y, p.z, msg.twist.twist.linear.z)
        state["counts"]["odom"] += 1
        # Timestamped on receipt, with the message stamp when it has one, so
        # touchdown is confirmed from fresh samples only.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        odom_samples.append((time.monotonic(), stamp or None, p.z))

    def on_truth(msg):
        p = msg.pose.pose.position
        state["truth"] = (p.x, p.y, p.z)
        state["truth_stamp"] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def counter(name):
        def count(_msg):
            state["counts"][name] += 1

        return count

    node.create_subscription(Odometry, f"/{r}/odom", on_odom, 10)
    node.create_subscription(Odometry, f"/{r}/ground_truth", on_truth, 10)
    node.create_subscription(
        Bool,
        f"/{r}/flight/collision",
        lambda m: state.__setitem__("collided", state["collided"] or m.data),
        10,
    )
    node.create_subscription(Bool, f"/{r}/flight/armed", on_armed, 10)
    node.create_subscription(
        String,
        f"/{r}/flight/setpoint_status",
        lambda m: state.__setitem__("status", m.data),
        latched,
    )
    node.create_subscription(Imu, f"/{r}/imu", counter("imu"), 10)
    node.create_subscription(PointCloud2, f"/{r}/scan/points", counter("lidar"), 10)
    node.create_subscription(
        Image, f"/{r}/camera/image", counter("camera"), qos_profile_sensor_data
    )
    node.create_subscription(
        Clock,
        "/clock",
        lambda m: state.__setitem__("sim", m.clock.sec + m.clock.nanosec * 1e-9),
        10,
    )
    pub_goal = node.create_publisher(PoseStamped, f"/{r}/ego/goal", 10)
    pub_cancel = node.create_publisher(Empty, f"/{r}/ego/cancel", 10)
    ego_log = {"arrivals": [], "stamps": [], "bsplines": [], "states": []}

    def on_ego_command(msg):
        ego_log["arrivals"].append(time.time())
        ego_log["stamps"].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    node.create_subscription(
        PositionCommand, f"/{r}/flight/position_cmd", on_ego_command, 100
    )
    node.create_subscription(
        Bspline,
        f"/{r}/ego/planning/bspline",
        lambda _m: ego_log["bsplines"].append(time.time()),
        10,
    )
    node.create_subscription(
        String,
        f"/{r}/ego/planning/fsm_state",
        lambda m: ego_log["states"].append(m.data),
        latched,
    )

    def spin_for(seconds, until=None, guarded=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            if guarded:
                arm_guard.command(time.monotonic())  # abort even during an ego line
            if until is not None and until():
                return True
        return False

    def publish_setpoint(x, y, z):
        msg = PoseStamped()
        msg.header.frame_id = f"{r}/odom"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w = 1.0
        pub_setpoint.publish(msg)

    def setpoint(x, y, z):
        arm = arm_guard.command(time.monotonic())
        publish_setpoint(x, y, z)
        # Discovery can lose the initial arm, but never undo a later disarm.
        if arm is not None:
            pub_arm.publish(Bool(data=arm))

    def hold(x, y, z, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            setpoint(x, y, z)
            spin_for(0.05)

    def ego_subscriptions():
        """The EGO planner's subscribed topics (`ros2 node info`), or None."""
        namespace = EGO_NAMESPACE_TEMPLATE.format(robot=r)
        seen = [None]

        def complete():
            # A node's name is discovered before its endpoints (measured: an
            # empty list 2 s into a young stack), so wait for the inputs.
            if (EGO_NODE, namespace) not in node.get_node_names_and_namespaces():
                return False
            seen[0] = sorted(
                topic
                for topic, _types in node.get_subscriber_names_and_types_by_node(
                    EGO_NODE, namespace
                )
            )
            if missing_ego_inputs(r, seen[0]):
                return False
            return not args.ego or ego_command_mode(r, seen[0]) is not None

        spin_for(15.0, until=complete)
        return seen[0]

    spin_for(20.0, until=lambda: state["odom"] is not None and state["truth"])
    if state["odom"] is None or state["truth"] is None:
        print(json.dumps({"error": f"no odometry or ground truth for {r}"}))
        return 2
    subscriptions = ego_subscriptions()
    if args.ego and ego_command_mode(r, subscriptions) == "ordered":
        print(
            json.dumps(
                {
                    "error": f"EGO for {r} takes ordered commands only "
                    "(fleet.drone.ego_commands: ordered) and would ignore the "
                    "legacy goals --ego sends: run it in a legacy session "
                    "(configs/1drone_subt.yaml)"
                }
            )
        )
        return 2
    report = {
        "robot": r,
        "ego_inputs": {
            "subscriptions": subscriptions,
            "missing": missing_ego_inputs(r, subscriptions),
        },
        "speeds": {},
    }
    x0, y0, z0, _ = state["odom"]
    cruise_z = z0 + TAKEOFF_HEIGHT_M
    sim_start = state["sim"]
    for name in state["counts"]:
        state["counts"][name] = 0
    pub_source.publish(String(data="adapter"))
    arm_guard.begin(time.monotonic())
    setpoint(x0, y0, cruise_z)
    reached = False
    end = time.monotonic() + 15.0
    while time.monotonic() < end and not reached:
        setpoint(x0, y0, cruise_z)
        spin_for(0.05)
        reached = abs(state["odom"][2] - cruise_z) < 0.1
    report["takeoff_reached"] = reached

    samples = []
    end = time.monotonic() + 5.0
    while time.monotonic() < end:
        setpoint(x0, y0, cruise_z)
        spin_for(0.05)
        samples.append(state["odom"][:3])
    xy = np.asarray([s[:2] for s in samples])
    report["hover"] = {
        "drift_m": float(np.max(np.hypot(xy[:, 0] - x0, xy[:, 1] - y0))),
        "z_std_m": float(np.std([s[2] for s in samples])),
    }

    # The EGO flight window, for the report's command and replan statistics.
    ego_window = {"start": None, "end": None}

    def activate_ego():
        ego_window["start"], ego_window["end"] = time.time(), None
        state["collided"] = False
        ego_log["arrivals"].clear()
        ego_log["stamps"].clear()
        pub_source.publish(String(data="ego"))

    def fly_ego_leg(goal_xy):
        gx, gy = goal_xy
        goal = PoseStamped()
        goal.header.frame_id = f"{r}/odom"
        goal.pose.position.x, goal.pose.position.y = gx, gy
        goal.pose.position.z = cruise_z
        goal.pose.orientation.w = 1.0
        pub_goal.publish(goal)
        arrived = spin_for(
            EGO_LEG_TIMEOUT_S,
            until=lambda: state["collided"]
            or math.hypot(state["odom"][0] - gx, state["odom"][1] - gy) < EGO_ARRIVAL_M,
        )
        ego_window["end"] = time.time()
        if state["collided"]:
            return "collision"
        return "reached" if arrived else "timeout"

    def summarize_ego(reached):
        end = ego_window["end"] or time.time()
        start = ego_window["start"] or end  # None: interrupted before activation
        commands = [
            (arrival, stamp)
            for arrival, stamp in zip(ego_log["arrivals"], ego_log["stamps"])
            if arrival <= end
        ]
        replans = sum(1 for t in ego_log["bsplines"] if start <= t <= end)
        return {
            "legs": len(EGO_LEGS),
            "legs_reached": reached,
            "collided": state["collided"],
            "commands": command_stats(
                [arrival for arrival, _ in commands], [stamp for _, stamp in commands]
            ),
            "replan_rate_hz": rate_hz(replans, end - start),
            "states_seen": sorted(set(ego_log["states"])),
        }

    def hand_over_to_adapter():
        setpoint(*state["odom"][:2], cruise_z)
        pub_source.publish(String(data="adapter"))

    # The failure path publishes without the arm guard, which raises once it
    # has aborted: after an unexpected disarm, holding and landing setpoints
    # and a disarm are harmless.
    def adapter_hold_here():
        x, y, z = state["odom"][:3]
        publish_setpoint(x, y, z)
        pub_source.publish(String(data="adapter"))
        end = time.monotonic() + EGO_RECOVERY_HOLD_S
        while time.monotonic() < end:
            publish_setpoint(x, y, z)
            spin_for(0.05, guarded=False)

    landing = {"xyz": None}

    def land_until(deadline):
        x, y, z = state["odom"][:3]

        def publish_height(target):
            landing["xyz"] = (x, y, target)
            publish_setpoint(x, y, target)

        return land_in_place(
            z,
            z0,
            deadline,
            clock=time.monotonic,
            odometry=lambda: list(odom_samples),
            publish_height=publish_height,
            spin=lambda seconds: spin_for(seconds, guarded=False),
        )

    def disarm_in_place():
        arm_guard.disarm()
        end = time.monotonic() + DISARM_REPEAT_S
        while time.monotonic() < end:
            publish_setpoint(*(landing["xyz"] or state["odom"][:3]))
            pub_arm.publish(Bool(data=False))
            spin_for(0.05, guarded=False)

    def recover():
        ego_window["end"] = time.time()
        return recover_from_ego(
            cancel=lambda: pub_cancel.publish(Empty()),
            adapter_hold=adapter_hold_here,
            land_until=land_until,
            disarm=disarm_in_place,
            pause=lambda seconds: spin_for(seconds, guarded=False),
        )

    ego_failed = False
    if args.ego:
        ego, failure, recovery = fly_ego_phase(
            EGO_LEGS,
            activate=activate_ego,
            fly_leg=fly_ego_leg,
            summarize=summarize_ego,
            hand_over=hand_over_to_adapter,
            recover=recover,
        )
        report["ego"] = dict(ego, failure=failure, recovery=recovery)
        ego_failed = failure is not None
        if not ego_failed:
            hold(x0, y0, cruise_z, 15.0)

    if not args.ego:
        trajectory = 0
        for speed in args.speeds:
            hold(*LINE_START, cruise_z, 6.0)
            trajectory += 1
            pub_source.publish(String(data="ego"))
            # The bridge gates ego on trajectories newer than any seen before
            # the switch, so a command that overtook the switch would void the
            # line.
            spin_for(5.0, until=lambda: state["status"] == "waiting")
            engaged = False
            start = time.monotonic()
            errors = []
            done = False
            while not done:
                t = time.monotonic() - start
                x, y, vx, vy, done = line_command(LINE_START, speed, LINE_LENGTH_M, t)
                command = PositionCommand()
                command.header.stamp = node.get_clock().now().to_msg()
                command.position.x, command.position.y = x, y
                command.position.z = cruise_z
                command.velocity.x, command.velocity.y = vx, vy
                command.trajectory_id = trajectory
                pub_command.publish(command)
                spin_for(0.01)
                engaged = engaged or state["status"] == "ego"
                if t > 1.0 and not done:
                    ox, oy = state["odom"][:2]
                    errors.append(math.hypot(ox - x, oy - y))
            report["speeds"][str(speed)] = dict(
                tracking_summary(errors), ego_engaged=engaged
            )
            end_x = LINE_START[0] + LINE_LENGTH_M
            setpoint(end_x, LINE_START[1], cruise_z)
            pub_source.publish(String(data="adapter"))
            hold(end_x, LINE_START[1], cruise_z, 3.0)
            hold(*LINE_START, cruise_z, 12.0)

        hold(x0, y0, cruise_z, 8.0)
        state["collided"] = False
        max_y = -math.inf
        track = []
        start = time.monotonic()
        while time.monotonic() - start < 15.0:
            offset = min(
                WALL_TARGET_OFFSET_M, WALL_SPEED_MPS * (time.monotonic() - start)
            )
            setpoint(x0, y0 + offset, cruise_z)
            spin_for(0.05)
            max_y = max(max_y, state["truth"][1])
            if not track or state["truth_stamp"] > track[-1][0]:
                track.append((state["truth_stamp"], state["truth"][1]))
        contact = state["collided"]
        stalled = stalled_at_wall(track)
        report["wall"] = {
            "collided": contact or stalled,
            "contact": contact,
            "stalled": stalled,
            "max_world_y": max_y,
        }
        hold(x0, y0, cruise_z, 10.0)

    if not ego_failed:  # the EGO failure path has landed in place
        z = cruise_z
        while z > z0 - 0.3:
            z -= 0.3 * 0.05
            setpoint(x0, y0, z)
            spin_for(0.05)
        hold(x0, y0, z0 - 0.3, 2.0)
        arm_guard.disarm()
        hold(x0, y0, z0 - 0.3, 3.0)
    report["landed"] = {
        "disarmed": not state["armed"],
        "height_m": float(state["odom"][2] - z0),
    }
    span = state["sim"] - sim_start
    report["rates_hz"] = {
        name: rate_hz(count, span) for name, count in state["counts"].items()
    }
    report["sim_span_s"] = span
    failures = check_failures(report)
    if args.ego:
        failures += ego_failures(report["ego"])
    report["failures"] = failures
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.try_shutdown()
    return 2 if failures else 0


def main(argv=None) -> int:
    try:
        return run_check(argv)
    except FlightCheckAborted as exc:
        print(json.dumps({"error": str(exc), "failures": [str(exc)]}))
        return 2


if __name__ == "__main__":
    sys.exit(main())
