#!/usr/bin/env python3
"""Fly MGG's local paths (fleet.drone.planner: mgg): a FollowPath action
server, as Nav2's controller is for the ground robots, whose output is the
drone's PositionCommand on /<robot>/flight/follower_cmd.

    python3 drone_path_follower.py --robot robot_0 --cruise-mps 1.5

The adapter hands it only a path's commitment (adapters/local_path.py
committed_route), so stopping at a path's end is stopping within it. A path
cut there (goal_checker_id "commitment") is held at its end, never
succeeded: only a path's own end finishes it, as Nav2's controller does. The
command is a carrot on the path, `lead_s` of the commanded speed ahead of
the drone's progress and never past the end: the simulated position
controller (proportional on position) flies at about that speed, round the
path's bends rather than along a tangent, and slows into the end on its own.
The setpoint relay forwards the command as sent (drone_setpoint.py).
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time


class PathFollower:
    """The carrot along one path at a time. No ROS here."""

    def __init__(self, cruise_mps, accel_mps2, lead_s, arrive_m=0.2):
        self.cruise, self.accel, self.lead = cruise_mps, accel_mps2, lead_s
        self.arrive = arrive_m
        self.points: list[tuple[float, float, float]] = []
        self.arcs: list[float] = []
        self.index = 0  # segment the drone's progress is on
        self.progress = 0.0
        self.speed = 0.0  # commanded, kept across paths: a splice never stops it
        self.yaw = 0.0

    def start(self, points, pose) -> None:
        self.points = [tuple(map(float, p)) for p in points]
        self.arcs = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.arcs.append(self.arcs[-1] + math.dist(a, b))
        self.index, self.progress = 0, 0.0
        self._project(pose, everywhere=True)

    def _project(self, pose, everywhere=False) -> None:
        if len(self.points) < 2:
            return
        last = len(self.points) - 2
        low, high = (0, last) if everywhere else (self.index, min(last, self.index + 3))
        best = None
        for i in range(low, high + 1):
            a, b = self.points[i], self.points[i + 1]
            ab = [q - p for p, q in zip(a, b)]
            length2 = sum(c * c for c in ab)
            t = 0.0
            if length2 > 0:
                t = sum((pose[k] - a[k]) * ab[k] for k in range(3)) / length2
                t = min(1.0, max(0.0, t))
            near = [a[k] + t * ab[k] for k in range(3)]
            distance = math.dist(near, pose)
            if best is None or distance < best[0] - 1e-9:
                best = (distance, i, self.arcs[i] + t * math.sqrt(length2))
        if everywhere or best[2] >= self.progress:
            _, self.index, self.progress = best

    def _interp(self, s: float) -> tuple[float, float, float]:
        s = min(max(s, 0.0), self.arcs[-1])
        i = max(0, min(len(self.points) - 2, self.index))
        while i + 1 < len(self.arcs) - 1 and self.arcs[i + 1] < s:
            i += 1
        a, b = self.points[i], self.points[min(i + 1, len(self.points) - 1)]
        length = self.arcs[min(i + 1, len(self.arcs) - 1)] - self.arcs[i]
        t = (s - self.arcs[i]) / length if length > 0 else 1.0
        return tuple(a[k] + t * (b[k] - a[k]) for k in range(3))

    def _safe_lookahead(self, s_end: float, max_cut: float = 0.20) -> float:
        """Cap the carrot arc length so the straight chord from progress to
        carrot never cuts inside any intermediate bend by more than max_cut."""
        if len(self.points) < 3 or s_end <= self.progress:
            return s_end
        start = self._interp(self.progress)
        verts = [
            (self.arcs[k], self.points[k])
            for k in range(self.index + 1, len(self.points) - 1)
            if self.progress + 1e-6 < self.arcs[k] < s_end - 1e-6
        ]
        if not verts:
            return s_end
        limit = s_end
        for arc_v, v in verts:
            if arc_v >= limit:
                break
            end = self._interp(limit)
            ab = (end[0] - start[0], end[1] - start[1], end[2] - start[2])
            len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]
            t = (
                (
                    (v[0] - start[0]) * ab[0]
                    + (v[1] - start[1]) * ab[1]
                    + (v[2] - start[2]) * ab[2]
                )
                / len2
                if len2 > 1e-12
                else 0.0
            )
            t = min(1.0, max(0.0, t))
            proj = (
                start[0] + t * ab[0],
                start[1] + t * ab[1],
                start[2] + t * ab[2],
            )
            if math.dist(v, proj) > max_cut:
                limit = arc_v
                break
        return limit

    def point_at(self, s: float) -> tuple[float, float, float]:
        s = min(max(s, 0.0), self.arcs[-1])
        i = max(0, min(len(self.points) - 2, self.index))
        while i + 1 < len(self.arcs) - 1 and self.arcs[i + 1] < s:
            i += 1
        a, b = self.points[i], self.points[min(i + 1, len(self.points) - 1)]
        length = self.arcs[min(i + 1, len(self.arcs) - 1)] - self.arcs[i]
        t = (s - self.arcs[i]) / length if length > 0 else 1.0
        if length > 0:
            dx, dy = b[0] - a[0], b[1] - a[1]
            if math.hypot(dx, dy) > 1e-3:
                self.yaw = math.atan2(dy, dx)
        return tuple(a[k] + t * (b[k] - a[k]) for k in range(3))

    def step(self, pose, dt: float):
        """The command for the drone at `pose`: (carrot, yaw, arrived)."""
        self._project(pose)
        self.speed = min(self.cruise, self.speed + self.accel * max(0.0, dt))
        # The carrot stops at the end: so does the speed it stands for.
        self.speed = min(self.speed, (self.arcs[-1] - self.progress) / self.lead)
        s_target = self._safe_lookahead(self.progress + self.speed * self.lead)
        carrot = self.point_at(s_target)
        end = self.points[-1]
        arrived = (
            self.arcs[-1] - self.progress <= self.arrive
            and math.dist(pose, end) <= self.arrive
        )
        return carrot, self.yaw, arrived

    def stop(self, pose):
        """Where to hold when the path is withdrawn: where the drone is.

        A withdrawn path is no longer certified ahead of the drone (a map
        change, Stop, the end of a session), so the drone stops within what
        it has already flown, braking as hard as its controller does, as a
        ground robot's fence zeroes its command. The stop point ahead on the
        withdrawn line (progress + v^2 / 2a) took db-b1r 0.4 m on toward the
        wall that withdrew it, to 0.35 m of it (lane dronebox).
        """
        self.speed = 0.0
        return tuple(map(float, pose))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", required=True)
    ap.add_argument("--cruise-mps", type=float, default=1.5)
    ap.add_argument("--accel-mps2", type=float, default=1.5)
    ap.add_argument(
        "--lead-s",
        type=float,
        default=float(os.environ.get("SWARMDECK_DRONE_LEAD_S") or 1.0),
    )
    ap.add_argument("--rate", type=float, default=50.0)
    args = ap.parse_args(argv)

    import rclpy
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Odometry
    from quadrotor_msgs.msg import PositionCommand
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = rclpy.create_node(f"{args.robot}_path_follower")
    group = ReentrantCallbackGroup()
    follower = PathFollower(args.cruise_mps, args.accel_mps2, args.lead_s)
    lock = threading.Lock()
    state = {"goal": None, "pose": None, "frame": None, "hold": None,
             "arrived": False, "tick": None}
    # Above any id an earlier process used: the relay flies only goals newer
    # than those it saw before switching to the follower.
    ids = iter(range(int(time.time() * 100) % 2**32, 2**32))
    trajectory = [0]
    pub = node.create_publisher(
        PositionCommand, f"/{args.robot}/flight/follower_cmd", 10
    )

    def publish(point, yaw) -> None:
        msg = PositionCommand()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = state["frame"] or f"{args.robot}/odom"
        msg.position.x, msg.position.y, msg.position.z = point
        msg.yaw = yaw
        msg.trajectory_id = trajectory[0]
        msg.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        pub.publish(msg)

    def on_odom(msg) -> None:
        p = msg.pose.pose.position
        with lock:
            state["pose"] = (p.x, p.y, p.z)
            state["frame"] = msg.header.frame_id

    def tick() -> None:
        now = time.monotonic()
        with lock:
            dt = 0.0 if state["tick"] is None else now - state["tick"]
            state["tick"] = now
            if state["goal"] is not None and state["pose"] is not None:
                carrot, yaw, arrived = follower.step(state["pose"], dt)
                state["hold"] = (carrot, yaw)
                state["arrived"] = arrived
            if state["hold"] is not None:
                # Held after a path ends too, as traj_server holds its end.
                publish(*state["hold"])

    def on_goal(request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def on_cancel(handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute(handle):
        poses = handle.request.path.poses
        frame = handle.request.path.header.frame_id
        with lock:
            refusal = None
            if not poses:
                refusal = "empty path"
            elif state["pose"] is None:
                refusal = "no odometry"
            elif frame and frame != state["frame"]:
                refusal = f"path in {frame}, odometry in {state['frame']}"
            if refusal is None:
                # The newest goal preempts: the older one's loop ends below.
                state["goal"] = handle
                state["arrived"] = False
                trajectory[0] = next(ids)
                points = [(p.pose.position.x, p.pose.position.y, p.pose.position.z)
                          for p in poses]
                follower.start(points, state["pose"])
        if refusal is not None:
            node.get_logger().warn(f"[{args.robot}] path refused: {refusal}")
            handle.abort()
            return FollowPath.Result()
        while rclpy.ok():
            with lock:
                if state["goal"] is not handle:
                    handle.abort()
                    break
                if handle.is_cancel_requested:
                    state["goal"] = None
                    state["hold"] = (follower.stop(state["pose"]), follower.yaw)
                    handle.canceled()
                    break
                if state["arrived"] and handle.request.goal_checker_id != "commitment":
                    state["goal"] = None
                    handle.succeed()
                    break
            time.sleep(1.0 / args.rate)
        return FollowPath.Result()

    node.create_subscription(
        Odometry, f"/{args.robot}/odom", on_odom, 10, callback_group=group
    )
    ActionServer(
        node,
        FollowPath,
        f"/{args.robot}/follow_path",
        execute_callback=execute,
        goal_callback=on_goal,
        cancel_callback=on_cancel,
        callback_group=group,
    )
    node.create_timer(1.0 / args.rate, tick, callback_group=group)
    node.get_logger().info(
        f"[{args.robot}] path follower, cruise {args.cruise_mps} m/s, lead {args.lead_s} s"
    )
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
