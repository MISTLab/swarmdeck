#!/usr/bin/env python3
"""The drone adapter's ordered EGO commands against a real EGO-Planner.

Not a pytest module: it needs two images and ROS. Run it with
tests/integration/ego_ordered_commands.sh, which starts EGO from the drone
image the way the sim stack does (deploy/drone/drone.launch.py with
configs/5robot_subt_drone.yaml, so `fsm/ordered_commands` comes from the
config), and runs this script in the sim image, the adapter's runtime, whose
`traj_utils` is the messages-only build (deploy/docker/build-ego-msgs.sh).

The link to EGO is the adapter's own: `DroneBridge._create_ego_link` (its
topics, QoS and SequenceStore in $SWARMDECK_ADAPTER_STATE_DIR) and
`OrderedEgoLink`. This script plays the drone: static odometry at
(0, 0, 1.2) and a lidar cloud of a closed room around it.

    --phase incident   diag-drone3 §1.2 replayed: EGO grinds an unreachable
                       goal A; the adapter sends goal B, the cancel meant for
                       A and goal C while it does. C must be taken, the
                       cancel must not erase it (not even delivered again
                       late), and every CommandState must name the goal it
                       is about.
    --phase restart    a new adapter process against the same EGO: its first
                       sequence is above every sequence issued before
                       (recorded in the state directory), EGO applies it, and
                       a sequence restarted from 1 would have been dropped.
                       --clock-rollback starts the store's clock at 1 ns, so
                       only the persisted watermark keeps it above.
    --phase respawn    lane ego-health: with a goal under way, the runner
                       kills EGO (SIGKILL, as the OOM killer does) once this
                       prints KILL_EGO_NOW. The adapter's EgoHealth, fed as
                       the bridge feeds it, must see EGO down, then the
                       respawned EGO's new session (the link's session
                       reset) and its steady heartbeat back; the new EGO
                       holds no goal, and a fresh goal is applied and flown.
    --phase legacy     EGO launched from configs/1drone_subt.yaml (robot_0,
                       legacy): no ordered subscription; the adapter's
                       LegacyEgoLink goal is flown and its cancel stops EGO.

Exit status 0 when every check passes, 1 otherwise; the last line is PASS or
FAIL with the notes and failures.
"""

from __future__ import annotations

import argparse
from functools import partial
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np

# The drone of configs/5robot_subt_drone.yaml (ordered) and of
# configs/1drone_subt.yaml (legacy).
ORDERED_ROBOT = "robot_4"
LEGACY_ROBOT = "robot_0"
START = (0.0, 0.0, 1.2)
# Outside the closed room: no trajectory reaches them, EGO's A* fails.
GOAL_A = (8.0, 0.0, 1.2)
GOAL_B = (0.0, 8.0, 1.2)
# Inside it: reachable.
GOAL_C = (3.0, 2.0, 1.2)
GOAL_D = (-3.0, -2.0, 1.2)
ROOM_HALF_M = 4.0
ROOM_CEILING_M = 3.0
CLOUD_SPACING_M = 0.15
ISSUED = "ego-integration-issued.json"
ACTIVE = {"GEN_NEW_TRAJ", "EXEC_TRAJ", "REPLAN_TRAJ"}
REPO = Path(os.environ.get("SWARMDECK_REPO", "/app"))


def room_points() -> np.ndarray:
    """Four walls, a floor at z 0 and a ceiling, around START."""
    axis = np.arange(-ROOM_HALF_M, ROOM_HALF_M + 1e-9, CLOUD_SPACING_M)
    heights = np.arange(0.0, ROOM_CEILING_M + 1e-9, CLOUD_SPACING_M)
    a, h = np.meshgrid(axis, heights)
    a, h = a.ravel(), h.ravel()
    walls = [
        np.column_stack((np.full(a.size, x), a, h)) for x in (-ROOM_HALF_M, ROOM_HALF_M)
    ]
    walls += [
        np.column_stack((a, np.full(a.size, y), h)) for y in (-ROOM_HALF_M, ROOM_HALF_M)
    ]
    u, v = np.meshgrid(axis, axis)
    u, v = u.ravel(), v.ravel()
    walls += [
        np.column_stack((u, v, np.full(u.size, z))) for z in (0.0, ROOM_CEILING_M)
    ]
    return np.vstack(walls).astype("<f4")


def wait_for(predicate, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return bool(predicate())


class Drone:
    """The drone EGO plans for, and the adapter's link to that EGO."""

    def __init__(
        self, ego_commands: str = "ordered", clock_rollback=False, health=None
    ) -> None:
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from geometry_msgs.msg import PointStamped
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import PointCloud2, PointField
        from std_msgs.msg import String
        from traj_utils.msg import Bspline

        sys.path.insert(0, str(REPO / "adapters/adapter_sim"))
        sys.path.insert(0, str(REPO))
        import drone_bridge
        from adapters import ego_link

        if clock_rollback:
            # A wall clock set back to 1 ns: the SequenceStore's clock seed
            # is then below every earlier sequence.
            drone_bridge.SequenceStore = partial(
                ego_link.SequenceStore, clock=lambda: 1
            )
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node("ego_ordered_integration")
        self.lock = threading.Lock()
        self.states: list[tuple[float, int, int, str]] = []
        self.bsplines: list[tuple[float, object]] = []
        self.sent: list = []
        self.fsm_states: list[tuple[float, str]] = []
        self.robot = ORDERED_ROBOT if ego_commands == "ordered" else LEGACY_ROBOT
        self.state_dir = Path(os.environ["SWARMDECK_ADAPTER_STATE_DIR"])
        # Fed as DroneBridge feeds it (_on_command_state, _on_ego_state).
        self.health = health
        self.session_resets = 0
        holder = {}

        def on_command_state(msg):
            holder["link"].on_command_state(msg)
            if self.health is not None:
                now = time.monotonic()
                self.health.beat(now)
                if holder["link"].take_session_reset():
                    self.session_resets += 1
                    self.health.restarted(now)
            with self.lock:
                self.states.append(
                    (
                        time.monotonic(),
                        int(msg.command_sequence),
                        int(msg.goal_sequence),
                        str(msg.state),
                    )
                )

        bridge = SimpleNamespace(
            id=self.robot,
            flight_config=SimpleNamespace(ego_commands=ego_commands),
            _on_command_state=on_command_state,
        )
        ns = f"/{self.robot}"
        self.link = drone_bridge.DroneBridge._create_ego_link(bridge, self.node, ns)
        holder["link"] = self.link
        if ego_commands == "ordered":
            self.publisher = self.link._publish.__self__
            publish = self.link._publish

            def record(msg):
                self.sent.append(msg)
                self._record_issued(int(msg.sequence))
                publish(msg)

            self.link._publish = record
        else:
            self.publisher = self.link._publish_goal.__self__
        # The bridge's own subscription (DroneBridge.__init__), latched.
        self.node.create_subscription(
            String,
            f"{ns}/ego/planning/fsm_state",
            self.on_fsm_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.odom_pub = self.node.create_publisher(Odometry, f"{ns}/odom", 10)
        self.cloud_pub = self.node.create_publisher(
            PointCloud2, f"{ns}/scan/points_odom", 10
        )
        self.origin_pub = self.node.create_publisher(
            PointStamped, f"{ns}/scan/origin_odom", 10
        )
        self.node.create_subscription(
            Bspline,
            f"{ns}/ego/planning/bspline",
            lambda m: self.bsplines.append((time.monotonic(), m)),
            10,
        )
        self.points = room_points()
        self.fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, n in enumerate("xyz")
        ]
        self.Odometry, self.PointCloud2, self.PointStamped = (
            Odometry,
            PointCloud2,
            PointStamped,
        )
        self.node.create_timer(0.01, self.publish_odometry)
        self.node.create_timer(0.1, self.publish_cloud)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def on_fsm_state(self, msg) -> None:
        if self.health is not None:
            self.health.beat(time.monotonic(), str(msg.data))
        self.link.on_fsm_state(msg.data)
        with self.lock:
            self.fsm_states.append((time.monotonic(), str(msg.data)))

    # -- the drone
    def publish_odometry(self) -> None:
        msg = self.Odometry()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = f"{self.robot}/odom"
        msg.child_frame_id = f"{self.robot}/base_link"
        p = msg.pose.pose.position
        p.x, p.y, p.z = START
        msg.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(msg)

    def publish_cloud(self) -> None:
        cloud = self.PointCloud2()
        cloud.header.stamp = self.node.get_clock().now().to_msg()
        cloud.header.frame_id = f"{self.robot}/odom"
        cloud.height, cloud.width = 1, len(self.points)
        cloud.fields = self.fields
        cloud.is_bigendian = False
        cloud.point_step, cloud.row_step = 12, 12 * len(self.points)
        cloud.is_dense = True
        cloud.data = self.points.tobytes()
        self.cloud_pub.publish(cloud)
        origin = self.PointStamped()
        origin.header = cloud.header
        origin.point.x, origin.point.y, origin.point.z = START
        self.origin_pub.publish(origin)

    # -- the adapter
    def pose(self, goal):
        from geometry_msgs.msg import PoseStamped

        msg = PoseStamped()
        msg.header.frame_id = f"{self.robot}/odom"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = goal
        msg.pose.orientation.w = 1.0
        return msg

    def issued(self) -> list[int]:
        path = self.state_dir / ISSUED
        return json.loads(path.read_text()) if path.exists() else []

    def _record_issued(self, sequence: int) -> None:
        path = self.state_dir / ISSUED
        path.write_text(json.dumps(self.issued() + [sequence]))

    def ready(self, timeout: float = 90.0) -> bool:
        return wait_for(
            lambda: self.publisher.get_subscription_count() > 0 and self.states,
            timeout,
        )

    def latest(self):
        with self.lock:
            return self.states[-1] if self.states else None

    def states_since(self, since: float):
        with self.lock:
            return [s for s in self.states if s[0] >= since]

    def applied(self, command: int, goal: int | None = None, states=None):
        """The first CommandState that applied `command` (with `goal`)."""
        with self.lock:
            for state in self.states:
                if state[1] == command and (goal is None or state[2] == goal):
                    if states is None or state[3] in states:
                        return state
        return None

    def trajectory_to(self, goal, since: float, tolerance: float = 0.6):
        """A moving trajectory published after `since` that ends near `goal`."""
        for stamp, msg in list(self.bsplines):
            if stamp < since or not msg.pos_pts:
                continue
            points = np.array([[p.x, p.y, p.z] for p in msg.pos_pts])
            if float(np.abs(points - points[0]).max()) < 1e-6:
                continue
            if math.dist(points[-1], goal) <= tolerance:
                return msg
        return None

    def close(self) -> None:
        self.executor.shutdown()
        self.thread.join(timeout=5.0)
        self.node.destroy_node()
        self.rclpy.shutdown()


class Checks:
    def __init__(self) -> None:
        self.failures: list[str] = []
        self.notes: list[str] = []

    def check(self, ok, what: str) -> bool:
        if not ok:
            self.failures.append(what)
        return bool(ok)

    def note(self, text: str) -> None:
        self.notes.append(text)
        print(text, flush=True)


def incident(drone: Drone, c: Checks) -> None:
    from std_msgs.msg import Empty

    link = drone.link
    legacy_cancel = drone.node.create_publisher(Empty, f"/{drone.robot}/ego/cancel", 10)
    if not c.check(drone.ready(), "EGO's command topic or CommandState not seen"):
        return
    c.note(f"first CommandState {drone.latest()[1:]}")
    # fsm/ordered_commands from the config: EGO has no legacy subscriptions.
    time.sleep(1.0)
    c.check(
        legacy_cancel.get_subscription_count() == 0,
        "EGO subscribes the legacy cancel topic: not in ordered mode",
    )
    # Goal A, unreachable: EGO takes it and grinds failing plans.
    a = link.send_goal(drone.pose(GOAL_A))
    if not c.check(
        wait_for(lambda: drone.applied(a.sequence, a.sequence, {"GEN_NEW_TRAJ"}), 15),
        "goal A was not applied as GEN_NEW_TRAJ",
    ):
        return
    a_applied = drone.applied(a.sequence, a.sequence)[0]
    time.sleep(3.0)
    grinding = drone.states_since(a_applied)
    c.check(
        all(s[1:3] == (a.sequence, a.sequence) for s in grinding)
        and drone.latest()[3] == "GEN_NEW_TRAJ",
        f"EGO is not busy planning A: {grinding[-3:]}",
    )
    c.note(f"A: {len(grinding)} states in {time.monotonic() - a_applied:.1f} s")
    c.check(link.current(a), "A's GEN_NEW_TRAJ was not attributed to A")
    # While EGO grinds A: route B's goal, then the cancel meant for A
    # (published late, after B, as in run drone-3mps), then route C's goal.
    burst = time.monotonic()
    b = link.send_goal(drone.pose(GOAL_B))
    cancel = link.cancel()
    stale_cancel = drone.sent[-1]
    c_goal = link.send_goal(drone.pose(GOAL_C))
    c.note(
        f"sequences A {a.sequence} B {b.sequence} cancel {cancel} C {c_goal.sequence}"
    )
    c.check(
        a.sequence < b.sequence < cancel < c_goal.sequence,
        "the link's sequences are not strictly increasing",
    )
    taken = wait_for(
        lambda: drone.applied(c_goal.sequence, c_goal.sequence, ACTIVE), 10
    )
    if not c.check(taken, "goal C was not taken"):
        c.note(f"states since the burst {drone.states_since(burst)[-10:]}")
        return
    applied_at = drone.applied(c_goal.sequence, c_goal.sequence)[0]
    c.note(f"C applied {applied_at - burst:.3f} s after the burst")
    # The cancel meant for A, delivered again late: its sequence is below
    # C's. Then a legacy Empty cancel. EGO must drop both.
    late = time.monotonic()
    drone.publisher.publish(stale_cancel)
    legacy_cancel.publish(Empty())
    after = drone.states_since(burst)
    order = [s for s in dict.fromkeys(s[1] for s in after) if s != a.sequence]
    c.check(
        order[:3] == [b.sequence, cancel, c_goal.sequence],
        f"commands not applied in publication order: {order}",
    )
    # Attribution: B's state is B's, the cancel keeps B's goal identity and
    # stops it, C's states are C's.
    for s in after:
        if s[1] == b.sequence:
            c.check(s[2] == b.sequence, f"B's command with goal {s[2]}: {s}")
        if s[1] == cancel:
            c.check(
                s[2] == b.sequence and s[3] == "WAIT_TARGET",
                f"the cancel's state is not B's WAIT_TARGET: {s}",
            )
        if s[1] == c_goal.sequence:
            c.check(s[2] == c_goal.sequence, f"C's command with goal {s[2]}: {s}")
    c.check(drone.applied(cancel, b.sequence, {"WAIT_TARGET"}), "cancel not applied")
    c.check(link.cancel_applied(cancel), "the link did not see the cancel applied")
    c.check(
        wait_for(lambda: drone.trajectory_to(GOAL_C, applied_at), 10),
        "no trajectory to C was published",
    )
    c.check(link.current(c_goal), "C's states are not attributed to C")
    c.check(not link.current(a) and not link.current(b), "A or B still current")
    # Neither late cancel was applied: every state since is still C's
    # command. (C may complete meanwhile, WAIT_TARGET as C's command; a
    # cancel applied would carry its own sequence.)
    wait_for(lambda: time.monotonic() - late > 2.0, 3.0)
    since = drone.states_since(late)
    c.check(
        all(s[1:3] == (c_goal.sequence, c_goal.sequence) for s in since)
        and drone.latest()[1:3] == (c_goal.sequence, c_goal.sequence),
        f"a late cancel was applied after C: {since[-5:]}",
    )
    c.note(f"C's states after the late cancels: {[s[3] for s in since]}")
    c.check(not link.take_session_reset(), "a spurious planner session reset")
    c.note(f"after the stale cancel: {drone.latest()[1:]}")


def restart(drone: Drone, c: Checks) -> None:
    link = drone.link
    before = drone.issued()
    if not c.check(before, "no sequences recorded by an earlier adapter"):
        return
    watermark = int((drone.state_dir / f"{drone.robot}-ego-sequence").read_text())
    if not c.check(drone.ready(), "EGO's command topic or CommandState not seen"):
        return
    # The retained CommandState history of the running EGO.
    time.sleep(1.0)
    last = drone.latest()
    c.note(f"retained CommandState {last[1:]}; highest issued {max(before)}")
    c.check(last[1] == max(before), "EGO's retained state is not the last one")
    c.check(not link.take_session_reset(), "the retained history read as a restart")
    since = time.monotonic()
    d = link.send_goal(drone.pose(GOAL_D))
    c.note(f"restarted adapter's first sequence {d.sequence}, watermark {watermark}")
    c.check(d.sequence > max(before), "the restarted adapter reused a sequence")
    c.check(d.sequence >= watermark, "below the persisted watermark")
    if not c.check(
        wait_for(lambda: drone.applied(d.sequence, d.sequence, ACTIVE), 10),
        "EGO did not apply the restarted adapter's goal",
    ):
        return
    c.check(link.current(d), "D's states are not attributed to D")
    c.check(
        wait_for(lambda: drone.trajectory_to(GOAL_D, since), 10),
        "no trajectory to D was published",
    )
    # A counter restarted from 1 (what the watermark prevents) is dropped.
    fresh = type(drone.sent[-1])()
    fresh.sequence, fresh.command = 1, fresh.GOAL
    fresh.goal = drone.pose(GOAL_C)
    drone.publisher.publish(fresh)
    time.sleep(1.5)
    c.check(
        drone.latest()[1:3] == (d.sequence, d.sequence),
        f"EGO applied a sequence below its watermark: {drone.latest()}",
    )
    stop = link.cancel()
    c.check(
        wait_for(lambda: drone.applied(stop, d.sequence, {"WAIT_TARGET"}), 10),
        "the restarted adapter's cancel was not applied",
    )
    c.note(f"after the restart: {drone.latest()[1:]}")


def respawn(drone: Drone, c: Checks) -> None:
    link, health = drone.link, drone.health
    if not c.check(drone.ready(), "EGO's command topic or CommandState not seen"):
        return
    goal = link.send_goal(drone.pose(GOAL_C))
    if not c.check(
        wait_for(lambda: drone.applied(goal.sequence, goal.sequence, ACTIVE), 10),
        "the goal before the kill was not taken",
    ):
        return
    c.check(
        wait_for(lambda: health.down(time.monotonic()) is None, 10),
        "EGO down before the kill",
    )
    outages = health.outages
    print("KILL_EGO_NOW", flush=True)
    killed = time.monotonic()
    down = wait_for(lambda: health.down(time.monotonic()) is not None, 30)
    if not c.check(down, "EGO's death was not seen"):
        return
    c.note(
        f"down {time.monotonic() - killed:.1f} s after the kill: "
        f"{health.down(time.monotonic())}"
    )
    back = wait_for(
        lambda: drone.session_resets >= 1 and health.down(time.monotonic()) is None,
        60,
    )
    if not c.check(back, "the respawned EGO's session was not seen back"):
        c.note(f"latest {drone.latest()}, resets {drone.session_resets}")
        return
    c.note(
        f"back {time.monotonic() - killed:.1f} s after the kill; "
        f"restarts {health.restarts}, outages {health.outages}"
    )
    c.check(
        health.outages == outages + 1,
        f"{health.outages - outages} outages for one kill",
    )
    latest = drone.latest()
    c.check(
        latest[1:3] == (0, 0),
        f"the new session holds a goal it was never sent: {latest}",
    )
    c.check(not link.current(goal), "the dead EGO's goal reads as current")
    since = time.monotonic()
    fresh = link.send_goal(drone.pose(GOAL_D))
    c.check(
        wait_for(lambda: drone.applied(fresh.sequence, fresh.sequence, ACTIVE), 15),
        "the respawned EGO did not apply a fresh goal",
    )
    c.check(
        wait_for(lambda: drone.trajectory_to(GOAL_D, since), 15),
        "the respawned EGO flew no trajectory to the fresh goal",
    )
    c.check(link.current(fresh), "the fresh goal's states are not attributed to it")
    c.note(f"after the respawn: {drone.latest()[1:]}")


def legacy(drone: Drone, c: Checks) -> None:
    """configs/1drone_subt.yaml: EGO on its goal and cancel topics, and the
    adapter's LegacyEgoLink, which still works for sessions that ask."""
    from traj_utils.msg import PlannerCommand

    link = drone.link
    ordered = drone.node.create_publisher(
        PlannerCommand, f"/{drone.robot}/ego/command", 10
    )
    if not c.check(
        wait_for(
            lambda: drone.publisher.get_subscription_count() > 0 and drone.fsm_states,
            90,
        ),
        "EGO's goal topic or fsm_state not seen",
    ):
        return
    time.sleep(1.0)
    c.check(
        ordered.get_subscription_count() == 0,
        "EGO subscribes the ordered command topic in a legacy session",
    )
    c.note(f"first fsm_state {drone.fsm_states[-1][1]}")
    since = time.monotonic()
    goal = link.send_goal(drone.pose(GOAL_C))

    def reached(state, after):
        with drone.lock:
            return any(s == state for t, s in drone.fsm_states if t >= after)

    c.check(wait_for(lambda: reached("EXEC_TRAJ", since), 10), "legacy goal not taken")
    c.check(link.current(goal), "the legacy link does not see its goal current")
    c.check(
        wait_for(lambda: drone.trajectory_to(GOAL_C, since), 10),
        "no trajectory to the legacy goal",
    )
    stop = time.monotonic()
    link.cancel()

    def stopped():
        for stamp, msg in list(drone.bsplines):
            points = np.array([[p.x, p.y, p.z] for p in msg.pos_pts])
            if stamp >= stop and len(points):
                if float(np.abs(points - points[0]).max()) < 1e-6:
                    return True
        return False

    c.check(
        wait_for(lambda: stopped() and reached("WAIT_TARGET", stop), 10),
        "the legacy cancel did not stop EGO",
    )
    with drone.lock:
        c.note(
            f"fsm_state since the goal: {[s for t, s in drone.fsm_states if t >= since]}"
        )


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument(
        "--phase", choices=("incident", "restart", "respawn", "legacy"), required=True
    )
    ap.add_argument("--clock-rollback", action="store_true")
    args = ap.parse_args(argv)
    checks = Checks()
    health = None
    if args.phase == "respawn":
        sys.path.insert(0, str(REPO))
        from adapters.ego_health import EgoHealth

        health = EgoHealth(time.monotonic())
    drone = Drone(
        "legacy" if args.phase == "legacy" else "ordered",
        args.clock_rollback,
        health=health,
    )
    name = args.phase + (" (clock rolled back)" if args.clock_rollback else "")
    try:
        {
            "incident": incident,
            "restart": restart,
            "respawn": respawn,
            "legacy": legacy,
        }[args.phase](drone, checks)
    except Exception as error:  # a crash is a failure with its reason
        checks.check(False, f"{type(error).__name__}: {error}")
    finally:
        drone.close()
    verdict = "FAIL" if checks.failures else "PASS"
    print(verdict, name, json.dumps(checks.notes), json.dumps(checks.failures))
    return 1 if checks.failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
