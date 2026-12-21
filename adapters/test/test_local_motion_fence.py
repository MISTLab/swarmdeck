"""The local motion fence: braking-aware caps within the committed prefix."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import pytest

from adapters.exploration import PlannerPath, PlannerPose
from adapters.local_motion_fence import (
    FenceBounds,
    LocalMotionFence,
    bridge_local_fence,
    fence_bounds,
    local_fence_command,
    local_fence_tick,
)
from adapters.local_path import EXTEND, START, LocalPath


@dataclass
class Vector3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class Twist:
    """geometry_msgs/Twist with value equality, for asserting relayed output."""

    linear: Vector3 = field(default_factory=Vector3)
    angular: Vector3 = field(default_factory=Vector3)


def twist(linear=0.0, angular=0.0) -> Twist:
    return Twist(Vector3(x=linear), Vector3(z=angular))


ZERO = Twist()


def local_path_for(
    points,
    *,
    commit_m,
    session="s1",
    sequence=1,
    parent=0,
    kind=START,
    reaches_goal=False,
    frame="r0/odom",
    prefix_length=1,
    speed_cap=0.0,
    cap_from=0.0,
) -> LocalPath:
    poses = tuple(PlannerPose(x, y, 0.0, 0.0, 0.0, 0.0, 1.0) for x, y in points)
    return LocalPath(
        session_id=session,
        request_id="req-1",
        epoch=1,
        sequence_id=sequence,
        extends_sequence_id=parent,
        map_revision=1,
        guidance_sequence_id=0,
        kind=kind,
        prefix_length=prefix_length,
        commit_length_m=commit_m,
        poses=poses,
        reverse=(False,) * len(poses),
        reaches_goal=reaches_goal,
        plan=PlannerPath(frame, sequence, poses),
        speed_cap_mps=speed_cap,
        speed_cap_from_m=cap_from,
    )


def straight(start=0.0, end=6.0, step=0.25):
    count = int(round((end - start) / step)) + 1
    return [(start + i * step, 0.0) for i in range(count)]


def test_the_fence_brakes_to_the_paths_speed_cap_by_where_it_starts():
    """MGG's 0.4 m/s over a crest from 3 m along: full speed far from it, the
    braking curve before it (as for the commitment's end, to 0.4 instead of a
    stop), the cap from there on. One cap held over a whole path crossed
    dome1 at 0.77-1.03 m/s (cs2-after-dome1). A turn on the spot and a path
    without a cap are untouched."""
    bounds = fence_bounds(1.5, 1.5, 0.2, qualified=True)
    fence = LocalMotionFence(bounds)
    fence.arm(
        "s1",
        local_path_for(straight(end=10.0), commit_m=8.0, speed_cap=0.4, cap_from=3.0),
    )
    assert fence.limit(twist(1.5, 0.3), 0.0, 1.5, 0.0) == twist(1.5, 0.3)
    near = fence.limit(twist(1.5, 0.3), 2.5, 1.5, 0.0)
    v = near.linear.x
    assert 0.4 < v < 1.5
    assert (v * v - 0.4 * 0.4) / (2 * 1.5) + v * 0.2 == pytest.approx(
        0.5 - bounds.margin_m
    )
    assert near.angular.z == pytest.approx(0.3 * v / 1.5)
    for progress in (3.0, 4.5):
        assert fence.limit(
            twist(1.5, 0.3), progress, 0.4, 0.0
        ).linear.x == pytest.approx(0.4)
    assert fence.speed_cap_mps == pytest.approx(0.4)
    assert fence.limit(twist(0.0, 0.6), 3.5, 0.0, 0.0) == twist(0.0, 0.6)
    assert fence.missed_count == 0
    fence.arm("s1", local_path_for(straight(end=10.0), commit_m=8.0, sequence=2))
    assert fence.limit(twist(1.5, 0.3), 0.0, 1.5, 0.0) == twist(1.5, 0.3)
    assert fence.speed_cap_mps == pytest.approx(1.5)


def set_ros_clock(node, seconds: float) -> None:
    """Make a MagicMock node's clock read ``seconds``."""
    node.get_clock.return_value.now.return_value.nanoseconds = int(round(seconds * 1e9))


def _stamp(seconds: float):
    sec = int(seconds // 1)
    return NS(sec=sec, nanosec=int(round((seconds - sec) * 1e9)))


def odom_tf(robot: str, x: float, stamp_s: float, y: float = 0.0):
    """A TFMessage carrying one stamped odom -> base_link transform."""
    return NS(
        transforms=[
            NS(
                header=NS(frame_id=f"{robot}/odom", stamp=_stamp(stamp_s)),
                child_frame_id=f"{robot}/base_link",
                transform=NS(
                    translation=NS(x=x, y=y, z=0.0),
                    rotation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
                ),
            )
        ]
    )


def odometry(frame: str, x: float, stamp_s: float, speed: float = 0.0):
    """A stamped nav_msgs/Odometry with a forward twist."""
    return NS(
        header=NS(frame_id=frame, stamp=_stamp(stamp_s)),
        pose=NS(
            pose=NS(
                position=NS(x=x, y=0.0, z=0.0),
                orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        ),
        twist=NS(twist=NS(linear=NS(x=speed, y=0.0, z=0.0))),
    )


QUALIFIED = FenceBounds(
    deceleration_mps2=1.0, latency_s=0.15, max_speed_mps=1.0, qualified=True
)


def test_brakes_before_prefix_boundary():
    """A late extension: the robot stops inside the committed prefix.

    Simulated actuator: commands take effect 0.1 s later (inside the 0.15 s
    bound) and speed changes at most 1 m/s² either way. The controller keeps
    asking for 0.5 m/s until its goal is cancelled, 0.2 s after the miss.
    """
    fence = LocalMotionFence(QUALIFIED)
    path = local_path_for(straight(end=6.0), commit_m=2.0)
    fence.arm("s1", path)
    commit_m = path.commit_length_m
    dt = 0.02
    in_flight = deque([0.5] * 5)  # 0.1 s of actuator latency
    x, v = 0.0, 0.5
    max_progress = 0.0
    cancelled_at = None
    for step in range(400):  # 8 s
        now = step * dt
        if fence.missed_count and cancelled_at is None:
            cancelled_at = now + 0.2
        requested = 0.0 if cancelled_at is not None and now >= cancelled_at else 0.5
        out = fence.limit(twist(requested), fence.observe((x, 0.0)), v, now)
        in_flight.append(out.linear.x)
        target = in_flight.popleft()
        v = min(v + dt, target) if target > v else max(v - dt, target)
        x += v * dt
        max_progress = max(max_progress, x)
    missed_count = fence.missed_count
    assert max_progress <= commit_m
    assert missed_count == 1
    assert max_progress > commit_m - 0.35, "it stops near the boundary, not early"
    assert fence.missed_at is not None


def test_unqualified_uses_conservative_nonzero_cap():
    configured_vmax = 0.6
    bounds = fence_bounds(configured_vmax, 2.5, 0.05, qualified=False)
    fence = LocalMotionFence(bounds)
    fence.arm("s1", local_path_for(straight(end=10.0), commit_m=8.0))

    cap = fence.limit(twist(configured_vmax), 0.0, 0.0, 0.0).linear.x

    assert 0 < cap <= configured_vmax / 2
    assert fence.speed_cap_mps == pytest.approx(cap)
    assert bounds.qualified is False
    assert bounds.deceleration_mps2 == pytest.approx(1.25)
    assert bounds.latency_s == pytest.approx(0.2)
    qualified = fence_bounds(configured_vmax, 2.5, 0.05, qualified=True)
    assert qualified.max_speed_mps == configured_vmax
    assert qualified.latency_s == pytest.approx(0.05)


def test_unqualified_fence_is_flagged_once_per_bridge():
    bridge = NS(id="r0", cfg={}, node=MagicMock(), local_motion_fence_watchdog=print)
    fence = bridge_local_fence(bridge)
    assert bridge_local_fence(bridge) is fence
    warnings = [str(c.args[0]) for c in bridge.node.get_logger().warn.call_args_list]
    assert len(warnings) == 1 and "unqualified" in warnings[0]
    bridge.node.create_timer.assert_called_once_with(
        0.02, bridge.local_motion_fence_watchdog
    )
    assert fence.bounds.max_speed_mps == pytest.approx(0.3)

    qualified = NS(
        id="r1",
        cfg={
            "local_motion_fence": {
                "qualified": True,
                "max_speed_mps": 0.8,
                "deceleration_mps2": 1.5,
                "latency_s": 0.12,
            }
        },
        node=MagicMock(),
    )
    bounds = bridge_local_fence(qualified).bounds
    qualified.node.get_logger().warn.assert_not_called()
    assert (bounds.max_speed_mps, bounds.deceleration_mps2, bounds.latency_s) == (
        0.8,
        1.5,
        0.12,
    )


def test_braking_root_satisfies_the_stopping_envelope():
    for remaining in (0.06, 0.2, 0.5, 1.0, 3.0):
        v = QUALIFIED.braking_speed(remaining)
        assert v > 0
        assert QUALIFIED.stopping_distance(v) == pytest.approx(remaining)
    assert QUALIFIED.braking_speed(QUALIFIED.margin_m) == 0.0
    assert QUALIFIED.braking_speed(-1.0) == 0.0


def test_fence_holds_zero_until_armed_and_after_invalidation():
    fence = LocalMotionFence(QUALIFIED)
    path = local_path_for(straight(end=10.0), commit_m=8.0)
    assert fence.limit(twist(0.4, 0.2), 0.0, 0.0, 0.0) == ZERO
    fence.arm("s1", path)
    assert fence.limit(twist(0.4, 0.2), 0.0, 0.0, 0.0) == twist(0.4, 0.2)
    fence.invalidate()
    assert fence.limit(twist(0.4, 0.2), 0.0, 0.0, 0.0) == ZERO
    fence.arm("s1", path)
    assert fence.limit(twist(0.4, 0.2), None, 0.0, 0.0) == ZERO, "no pose: zero"
    with pytest.raises(ValueError):
        fence.arm("s2", path)


def test_fence_zeroes_angular_motion_at_the_prefix_boundary():
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", local_path_for(straight(end=6.0), commit_m=2.0))

    near = fence.limit(twist(0.5, 0.4), 1.8, 0.0, 0.0)
    assert 0 < near.linear.x < 0.5
    # Curvature is kept while the speed is capped.
    assert near.angular.z / near.linear.x == pytest.approx(0.4 / 0.5)
    assert fence.limit(twist(0.0, 0.6), 1.96, 0.0, 1.0) == ZERO
    assert fence.missed_count == 1


def test_fence_zeroes_when_the_measured_speed_cannot_stop_in_time():
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", local_path_for(straight(end=6.0), commit_m=2.0))
    assert fence.limit(twist(0.1), 1.6, 1.0, 0.0) == ZERO


def test_terminal_path_stops_at_its_end_without_a_missed_deadline():
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", local_path_for(straight(end=3.0), commit_m=3.0, reaches_goal=True))
    assert fence.limit(twist(0.5), 1.5, 0.5, 0.0) == twist(0.5)
    assert fence.limit(twist(0.5), 2.97, 0.0, 0.0) == ZERO
    assert fence.missed_count == 0


def test_goal_path_is_held_to_its_commitment_like_any_other():
    """MGG re-certifies only the commitment; beyond it the suffix of a goal
    path may already be withdrawn (v2-motionfix: no full-length bypass)."""
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", local_path_for(straight(end=3.0), commit_m=1.0, reaches_goal=True))
    assert fence.boundary_m == pytest.approx(1.0)
    assert fence.limit(twist(0.5), 0.2, 0.0, 0.0) != ZERO
    assert fence.limit(twist(0.5), 1.5, 0.5, 0.0) == ZERO
    assert fence.missed_count == 1


def test_observed_progress_follows_the_armed_path_in_spatial_arc_length():
    fence = LocalMotionFence(QUALIFIED)
    poses = [(0.0, 0.0, 0.0), (3.0, 0.0, 4.0), (6.0, 0.0, 8.0)]
    path = local_path_for([(x, y) for x, y, _ in poses], commit_m=10.0)
    path = LocalPath(
        **{
            **path.__dict__,
            "poses": tuple(
                PlannerPose(x, y, z, 0.0, 0.0, 0.0, 1.0) for x, y, z in poses
            ),
        }
    )
    fence.arm("s1", path)
    # Halfway up a 3-4-5 slope: 2.5 m of path, 1.5 m in plan.
    assert fence.observe((1.5, 0.0)) == pytest.approx(2.5)
    # Monotone: backing off does not give distance back.
    assert fence.observe((0.5, 0.0)) == pytest.approx(2.5)


def test_extension_rearms_the_fence_and_restores_speed():
    fence = LocalMotionFence(QUALIFIED)
    first = local_path_for(straight(end=6.0), commit_m=2.0)
    fence.arm("s1", first)
    fence.observe((1.96, 0.0))
    assert fence.limit(twist(0.5), 1.96, 0.0, 0.0) == ZERO
    second = local_path_for(
        straight(start=1.75, end=8.0),
        commit_m=4.0,
        sequence=2,
        parent=1,
        kind=EXTEND,
    )
    fence.arm("s1", second)
    progress = fence.observe((1.96, 0.0))
    assert progress == pytest.approx(0.21)
    assert fence.limit(twist(0.5), progress, 0.0, 0.0) == twist(0.5)


class _FenceBridge:
    """The two hooks a bridge gives the fence, with a settable pose."""

    def __init__(self, fence):
        self._local_fence = fence
        self.sample = ((0.0, 0.0), 0.0, 0.0)
        self._nav_execution_enabled = True
        self.nav_status = "active"
        self.published = []
        self.pub_cmd = NS(publish=self.published.append)

    def _local_motion_sample(self, frame):
        assert frame == "r0/odom"
        return self.sample


def test_relay_and_watchdog_recap_only_downwards():
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", local_path_for(straight(end=6.0), commit_m=2.0))
    bridge = _FenceBridge(fence)

    assert local_fence_command(bridge, twist(0.5), now=0.0) == twist(0.5)
    assert local_fence_tick(bridge, now=0.02) is False, "nothing to reduce"
    bridge.sample = ((1.8, 0.0), 0.0, 0.0)
    assert local_fence_tick(bridge, now=0.04) is True
    assert 0 < bridge.published[-1].linear.x < 0.5
    bridge.sample = None  # the pose went stale
    assert local_fence_tick(bridge, now=0.06) is True
    assert bridge.published[-1] == ZERO
    assert local_fence_tick(bridge, now=0.08) is False, "zero is not repeated"

    # Speed compensates the pose's age: 0.4 s at 0.5 m/s is 0.2 m further on.
    fence.arm("s1", local_path_for(straight(end=6.0), commit_m=1.5, sequence=2))
    bridge.sample = ((1.0, 0.0), None, 0.4)
    fresh = local_fence_command(bridge, twist(1.0), now=1.0).linear.x
    fence.arm("s1", local_path_for(straight(end=6.0), commit_m=1.5, sequence=3))
    bridge.sample = ((1.0, 0.0), 0.5, 0.4)
    aged = local_fence_command(bridge, twist(1.0), now=1.0).linear.x
    assert math.isclose(fresh, QUALIFIED.braking_speed(1.5 - 1.0))
    assert math.isclose(aged, QUALIFIED.braking_speed(1.5 - 1.2))


def test_relay_passes_commands_without_a_fence():
    bridge = _FenceBridge(None)
    command = twist(0.7)
    assert local_fence_command(bridge, command) is command
    assert local_fence_tick(bridge) is False


def test_route_hold_keeps_blocked_commands_from_the_watchdog():
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", local_path_for(straight(end=6.0), commit_m=2.0))
    bridge = _FenceBridge(fence)
    bridge._nav_route_blocked = True
    local_fence_command(bridge, twist(0.5), now=0.0)
    assert fence.last_output is None, "the relay did not publish it"
    bridge._nav_route_blocked = False
    local_fence_command(bridge, twist(0.5), now=0.0)
    bridge._nav_route_blocked = True
    bridge.sample = ((1.8, 0.0), 0.0, 0.0)
    assert local_fence_tick(bridge, now=0.02) is False
    assert bridge.published == []
    bridge._nav_route_blocked = False
    assert local_fence_tick(bridge, now=0.04) is False, "waits for a new command"


def test_fence_enforces_path_direction_blocks_unauthorized_reverse():
    """Forward paths never relay negative linear.x; reverse paths never relay positive linear.x."""
    fence = LocalMotionFence(QUALIFIED)
    fwd = local_path_for(straight(end=6.0), commit_m=4.0)
    fence.arm("s1", fwd)

    blocked_rev = fence.limit(twist(-0.35, -0.4), 0.5, 0.0, 0.0)
    assert blocked_rev.linear.x == pytest.approx(0.0)
    assert blocked_rev.angular.z == pytest.approx(-0.4)
    allowed_fwd = fence.limit(twist(0.45, 0.1), 0.5, 0.45, 0.0)
    assert allowed_fwd.linear.x == pytest.approx(0.45)

    poses = fwd.poses
    rev = LocalPath(
        session_id="s1",
        request_id="req-1",
        epoch=1,
        sequence_id=2,
        extends_sequence_id=0,
        map_revision=1,
        guidance_sequence_id=0,
        kind=START,
        prefix_length=1,
        commit_length_m=4.0,
        poses=poses,
        reverse=(True,) * len(poses),
        reaches_goal=False,
        plan=fwd.plan,
    )
    fence.arm("s1", rev)
    blocked_fwd = fence.limit(twist(0.40, 0.0), 0.5, 0.0, 0.0)
    assert blocked_fwd.linear.x == pytest.approx(0.0)
    allowed_rev = fence.limit(twist(-0.35, 0.0), 0.5, 0.35, 0.0)
    assert allowed_rev.linear.x == pytest.approx(-0.35)
