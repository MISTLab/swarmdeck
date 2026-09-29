"""The attitude guard: fail the active route when the chassis tips.

diag-nav (2026-09-23): robot_1 pushed into a wall for 30 s at 0.05-0.13 m/s
while its pitch climbed 0 -> -34.5 degrees and the body moved 1-5 mm per
0.1 s; robot_0 went over backwards past -31 degrees. These tests cover the
pure guard, both bridges' 20 Hz watchdog tick, and what each failure form
does to exploration: the lower limit and rising tilt get bounded recovery, while the higher
terminal limit stops exploration.
"""

from __future__ import annotations

import math
import re
import threading
from types import SimpleNamespace as NS

import pytest

from adapters.exploration import is_physical_no_progress_failure
from adapters.tilt_guard import (
    RISING_REASON_PATTERN,
    AttitudeSample,
    TiltGuard,
    bridge_tilt_guard,
    roll_pitch_of,
)


def quaternion(roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0):
    r, p, y = (math.radians(v) / 2.0 for v in (roll_deg, pitch_deg, yaw_deg))
    return NS(
        w=math.cos(r) * math.cos(p) * math.cos(y)
        + math.sin(r) * math.sin(p) * math.sin(y),
        x=math.sin(r) * math.cos(p) * math.cos(y)
        - math.cos(r) * math.sin(p) * math.sin(y),
        y=math.cos(r) * math.sin(p) * math.cos(y)
        + math.sin(r) * math.cos(p) * math.sin(y),
        z=math.cos(r) * math.cos(p) * math.sin(y)
        - math.sin(r) * math.sin(p) * math.cos(y),
    )


def sample(pitch_deg=0.0, x=0.0, roll_deg=0.0):
    return AttitudeSample(x, 0.0, math.radians(roll_deg), math.radians(pitch_deg))


def feed(guard, samples, goal, dt=0.05, start=100.0):
    """Observe ``samples`` at 20 Hz; return (tick index, reason) of the first verdict."""
    for tick, attitude in enumerate(samples):
        reason = guard.observe(start + tick * dt, attitude, goal)
        if reason is not None:
            return tick, reason
    return None, None


# ------------------------------------------------------------- pure guard


def test_roll_and_pitch_survive_any_heading():
    for yaw in (0.0, 90.0, -151.0):
        roll, pitch = roll_pitch_of(quaternion(12.0, -31.0, yaw))
        assert math.degrees(roll) == pytest.approx(12.0)
        assert math.degrees(pitch) == pytest.approx(-31.0)
    combined = sample(pitch_deg=20.0, roll_deg=20.0).tilt
    assert math.degrees(combined) == pytest.approx(28.0, abs=0.1)


def test_pitch_past_the_limit_fails_within_one_tick():
    """robot_0's nose-up climb, with no horizontal progress."""
    guard = TiltGuard()
    goal = object()
    ramp = [sample(pitch_deg=-0.5 * i, x=1.0) for i in range(49)]  # to -24
    ramp.append(sample(pitch_deg=-26.0, x=1.0))
    tick, reason = feed(guard, ramp, goal, dt=1.0)  # slow: no rise within 3 s
    assert tick == 49, "the first sample past 25 degrees"
    assert reason == "tilt 26° past the 25° limit (roll 0°, pitch -26°); replanning"
    assert is_physical_no_progress_failure(reason), "the limit is recoverable"
    # Fires once per goal, then a new goal starts clean.
    assert guard.observe(200.0, sample(pitch_deg=-30.0), goal) is None
    assert guard.observe(200.1, sample(pitch_deg=-30.0), object()) is not None


class _RclpyLikeHandle:
    """Compares like rclpy's ClientGoalHandle: ``other.goal_id`` or raise."""

    def __init__(self, goal_id):
        self._goal_id = goal_id

    @property
    def goal_id(self):
        return self._goal_id

    def __eq__(self, other):
        return self._goal_id == other.goal_id

    def __ne__(self, other):
        return self._goal_id != other.goal_id


def test_rclpy_goal_handles_are_supervised_without_comparing_to_none():
    """Live tuf: every tick raised "'NoneType' object has no attribute
    'goal_id'" because the first goal was compared with ``!=`` to None."""
    guard = TiltGuard()
    first, second = _RclpyLikeHandle(1), _RclpyLikeHandle(2)
    ramp = [sample(pitch_deg=-0.5 * i, x=1.0) for i in range(49)]
    ramp.append(sample(pitch_deg=-26.0, x=1.0))
    tick, reason = feed(guard, ramp, first, dt=1.0)
    assert (tick, reason is not None) == (49, True)
    assert guard.observe(200.0, sample(pitch_deg=-30.0), first) is None
    assert guard.observe(200.1, sample(pitch_deg=-30.0), second) is not None


def test_ros1_generations_compare_by_value_beyond_small_int_caching():
    guard = TiltGuard()
    assert guard.observe(1.0, sample(pitch_deg=-30.0), 100_000) is not None
    # An equal generation built at run time is not the same object.
    same = int("100000")
    assert guard.observe(1.1, sample(pitch_deg=-30.0), same) is None, "fires once"


def test_steady_descent_of_a_ramp_with_progress_does_not_fail():
    guard = TiltGuard()
    goal = object()
    level = [sample(0.0, x=0.02 * i) for i in range(20)]
    onto_ramp = [sample(16.0 * i / 20, x=0.4 + 0.02 * i) for i in range(20)]
    down = [sample(16.0, x=0.8 + 0.02 * i) for i in range(400)]
    assert feed(guard, level + onto_ramp + down, goal) == (None, None)


def test_rising_tilt_without_progress_fails_as_a_no_progress_failure():
    """robot_3 rolling up a wall it was turning into: 12 degrees in 2 s."""
    guard = TiltGuard()
    samples = [sample(roll_deg=-0.3 * i, x=0.0005 * i) for i in range(60)]
    tick, reason = feed(guard, samples, object())
    assert tick is not None and tick < 60
    assert reason.startswith("tilt rising 10° in ")
    assert "without progress" in reason
    assert re.search(RISING_REASON_PATTERN, reason)
    assert is_physical_no_progress_failure(reason)


def test_rising_tilt_with_progress_is_a_ramp_not_a_wall():
    guard = TiltGuard()
    samples = [sample(pitch_deg=0.3 * i, x=0.01 * i) for i in range(60)]
    assert feed(guard, samples, object()) == (None, None)


def test_no_goal_or_a_zero_limit_leaves_the_guard_idle():
    guard = TiltGuard()
    assert guard.observe(0.0, sample(pitch_deg=80.0), None) is None
    disabled = TiltGuard(limit_deg=0)
    assert not disabled.enabled
    assert disabled.observe(0.0, sample(pitch_deg=80.0), object()) is None
    assert TiltGuard(limit_deg="nonsense").limit == pytest.approx(math.radians(25))


@pytest.mark.parametrize(
    "configured", [120, 90.5, float("inf"), float("nan"), -5, "steep", True]
)
def test_an_unusable_hardware_limit_warns_and_falls_back_to_25(configured, caplog):
    """The robot YAML path: bridge_tilt_guard builds the guard from cfg."""
    from adapters.tilt_guard import bridge_tilt_guard

    with caplog.at_level("WARNING", logger="adapters.tilt_guard"):
        guard = bridge_tilt_guard(NS(cfg={"tilt_limit_deg": configured}))
    assert guard.enabled
    assert guard.limit == pytest.approx(math.radians(25))
    assert "not in [0, 90] degrees; using 25.0" in caplog.text
    goal = object()
    assert guard.observe(0.0, sample(pitch_deg=-24.0), goal) is None
    assert guard.observe(0.1, sample(pitch_deg=-26.0), goal).startswith(
        "tilt 26° past the 25° limit"
    )


@pytest.mark.parametrize("configured, enabled", [(0, False), (90, True), (35, True)])
def test_hardware_limits_in_range_are_kept(configured, enabled, caplog):
    from adapters.tilt_guard import bridge_tilt_guard

    with caplog.at_level("WARNING", logger="adapters.tilt_guard"):
        guard = bridge_tilt_guard(
            NS(cfg={"tilt_limit_deg": configured, "tilt_terminal_deg": 90})
        )
    assert guard.enabled is enabled
    assert guard.limit == pytest.approx(math.radians(configured))
    assert caplog.text == ""


# ------------------------------------------------------ simulation bridge


@pytest.fixture
def clock(sim_module, monkeypatch):
    clock = [1000.0]
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: clock[0])
    return clock


def _sim_route(sim_module, **cfg):
    from test_route_progress import _plan, _sim_bridge, _submit

    # The route progress watchdog is not under test here.
    bridge = _sim_bridge(sim_module, route_progress_timeout_s=0, **cfg)
    generation, handle = _submit(bridge, _plan(frame="r0/odom"))
    return bridge, generation, handle


def _sim_attitude(bridge, pitch_deg=0.0, x=2.5, roll_deg=0.0, yaw_deg=40.0):
    """One odom -> base_link TF message, as the bridge receives it."""
    transform = NS(
        translation=NS(x=x, y=0.0, z=0.2),
        rotation=quaternion(roll_deg, pitch_deg, yaw_deg),
    )
    stamped = NS(
        header=NS(frame_id=f"{bridge.id}/odom"),
        child_frame_id=f"{bridge.id}/base_link",
        transform=transform,
    )
    bridge._on_tf(NS(transforms=[stamped]))


def _sim_ticks(bridge, clock, attitudes, dt=0.05):
    from test_route_progress import _sim_tick

    for attitude in attitudes:
        clock[0] += dt
        _sim_attitude(bridge, **attitude)
        _sim_tick(bridge)


def test_sim_pitch_ramp_past_the_limit_fails_the_route(sim_module, clock):
    bridge, generation, handle = _sim_route(sim_module)
    _sim_ticks(bridge, clock, [{"pitch_deg": -0.5 * i} for i in range(49)], dt=1.0)
    assert bridge.nav_status == "active"
    handle.cancel_goal_async.assert_not_called()

    _sim_ticks(bridge, clock, [{"pitch_deg": -26.0}])

    assert bridge.nav_status == "failed"
    reason = bridge._nav_failure_reason
    assert reason == "tilt 26° past the 25° limit (roll 0°, pitch -26°); replanning"
    bridge.t0, bridge.battery = 0.0, None
    assert bridge.state()["nav_failure_reason"] == reason, "reaches the operator"
    handle.cancel_goal_async.assert_called_once()
    assert bridge._goal_generation == generation
    assert bridge.mode == "idle", "a tilt failure must never arm blind reverse"
    # The reported pose keeps its fields; attitude is kept beside it.
    assert set(bridge._odom_to_base) == {"x", "y", "z", "yaw"}


def test_sim_steady_ramp_descent_with_progress_keeps_the_route(sim_module, clock):
    bridge, _generation, handle = _sim_route(sim_module)
    descent = [{"pitch_deg": min(16.0, 0.4 * i), "x": 0.01 * i} for i in range(600)]
    _sim_ticks(bridge, clock, descent)
    assert bridge.nav_status == "active"
    handle.cancel_goal_async.assert_not_called()


def test_sim_rising_tilt_against_a_wall_fails_as_no_progress(sim_module, clock):
    bridge, _generation, handle = _sim_route(sim_module)
    climb = [{"roll_deg": -0.3 * i, "x": 2.5 + 0.0005 * i} for i in range(60)]
    _sim_ticks(bridge, clock, climb)
    assert bridge.nav_status == "failed"
    assert is_physical_no_progress_failure(bridge._nav_failure_reason)
    handle.cancel_goal_async.assert_called_once()


def test_sim_tilt_guard_never_waits_for_a_held_goal_lock(sim_module, clock):
    """The watchdog runs on the ROS thread; a busy lock skips the tick."""
    bridge, _generation, handle = _sim_route(sim_module)
    held, release = threading.Event(), threading.Event()

    def holder():
        with bridge._goal_lock:
            held.set()
            release.wait(5)

    thread = threading.Thread(target=holder)
    thread.start()
    try:
        assert held.wait(5)
        _sim_attitude(bridge, pitch_deg=-30.0)
        bridge.note_link_activity()
        bridge._watchdogs()  # would deadlock the test if it blocked
        assert bridge.nav_status == "active"
    finally:
        release.set()
        thread.join(5)
    bridge._watchdogs()
    assert bridge.nav_status == "failed"
    handle.cancel_goal_async.assert_called_once()


def test_sim_tilt_limit_comes_from_the_session_fleet_config(sim_module):
    limit = sim_module.sim_tilt_limit_deg
    assert limit({}, "spot") is None, "absent: TRANSPORT_DEFAULTS applies"
    assert limit({"tilt_limit_deg": 30}, "bunker") == 30
    assert limit({"tilt_limit_deg": {"spot": 20}}, "spot") == 20
    assert limit({"tilt_limit_deg": {"spot": 20}}, "bunker") is None


def test_sim_unknown_platform_in_the_tilt_limits_fails_config_loading(sim_module):
    from unittest.mock import MagicMock

    fleet = {"tilt_limit_deg": {"spoot": 20, "bunker": 30}}
    with pytest.raises(ValueError) as error:
        sim_module.build_bridges(
            MagicMock(), "http://backend", "robot_", ["bunker", "spot"], fleet, {}
        )
    message = str(error.value)
    assert "fleet.tilt_limit_deg" in message and "'spoot'" in message
    assert "valid platforms: bunker, drone, scout_mini, spot" in message


@pytest.mark.parametrize(
    "limits, where",
    [
        (120, "fleet.tilt_limit_deg"),
        (float("inf"), "fleet.tilt_limit_deg"),
        (float("nan"), "fleet.tilt_limit_deg"),
        ({"spot": 91}, "fleet.tilt_limit_deg.spot"),
        ({"bunker": -5}, "fleet.tilt_limit_deg.bunker"),
        ({"scout_mini": "steep"}, "fleet.tilt_limit_deg.scout_mini"),
        ({"spot": True}, "fleet.tilt_limit_deg.spot"),
    ],
)
def test_sim_tilt_limit_outside_0_to_90_fails_config_loading(sim_module, limits, where):
    from unittest.mock import MagicMock

    with pytest.raises(ValueError, match=r"use degrees in \[0, 90\]") as error:
        sim_module.build_bridges(
            MagicMock(),
            "http://backend",
            "robot_",
            ["bunker"],  # a bad value for a platform not in the fleet fails too
            {"tilt_limit_deg": limits},
            {},
        )
    assert str(error.value).startswith(f"{where}: ")


def test_sim_tilt_limit_zero_disables_and_ninety_is_accepted(sim_module):
    from unittest.mock import MagicMock

    fleet = {"tilt_limit_deg": {"bunker": 0, "spot": 90}}
    bunker, spot = sim_module.build_bridges(
        MagicMock(), "http://backend", "robot_", ["bunker", "spot"], fleet, {}
    )
    assert bunker.cfg["tilt_limit_deg"] == 0.0
    assert not bridge_tilt_guard(bunker).enabled
    assert spot.cfg["tilt_limit_deg"] == 90.0


def test_sim_platform_override_reaches_its_bridge_only(sim_module, clock):
    """Config -> build_bridges -> RobotBridge -> guard, for two platforms."""
    from unittest.mock import MagicMock

    from test_route_progress import _plan, _submit

    fleet = {"tilt_limit_deg": {"spot": 20}}
    bunker, spot = sim_module.build_bridges(
        MagicMock(), "http://backend", "robot_", ["bunker", "spot"], fleet, {}
    )
    assert (bunker.platform, spot.platform) == ("bunker", "spot")
    assert bunker.cfg["tilt_limit_deg"] == 25.0
    assert spot.cfg["tilt_limit_deg"] == 20
    for bridge in (bunker, spot):
        bridge.cfg["route_progress_timeout_s"] = 0
        bridge.path_client.server_is_ready.return_value = True
        _submit(bridge, _plan(frame=f"{bridge.id}/odom"))
        _sim_ticks(bridge, clock, [{"pitch_deg": -22.0}])
    assert bunker.nav_status == "active"
    assert spot.nav_status == "failed"
    assert spot._nav_failure_reason.startswith("tilt 22° past the 20° limit")


# ------------------------------------------------ what exploration does next


def _exploring(sim_module):
    """A simulated robot executing its first exploration route."""
    from concurrent.futures import Future
    from unittest.mock import MagicMock, patch

    from adapters.test.test_exploration import path as planner_msg, rig
    from test_route_progress import _ImmediateFuture, _accepted_handle, _sim_bridge

    bridge = _sim_bridge(sim_module, route_progress_timeout_s=0)
    bridge.node.get_clock().now().nanoseconds = 1_000_000_000
    _mock_bridge, explorer = rig()
    explorer.bridge = bridge
    explorer.frame = "r0/navigation_frame"
    bridge.exploration = explorer
    explorer.replan_client.call_async.return_value = Future()

    def execute(stamp, handle):
        bridge.path_client.send_goal_async.return_value = _ImmediateFuture(handle)
        with patch("adapters.exploration.follow_path_goal", return_value=MagicMock()):
            explorer.on_path(
                planner_msg(
                    frame="r0/navigation_frame",
                    stamp=stamp,
                    points=[(2.5 + 0.5 * i, 0.0, 0.0) for i in range(11)],
                )
            )
        assert bridge._goal_handle is handle and bridge.nav_status == "active"

    explorer.start()
    explorer.pending.set_result(NS(success=True, message=""))
    execute(2, _accepted_handle())
    assert explorer.status == "exploring"
    return bridge, explorer, execute, _accepted_handle


def test_exploration_stops_when_the_terminal_tilt_is_exceeded(sim_module, clock):
    bridge, explorer, _execute, _handle = _exploring(sim_module)
    _sim_ticks(bridge, clock, [{"pitch_deg": -31.0}])
    assert bridge.nav_status == "failed"
    explorer.tick()
    assert not explorer.active
    assert explorer.status == "blocked"
    explorer.replan_client.call_async.assert_not_called()


def test_exploration_replans_after_a_rising_tilt_then_stops_past_the_terminal_limit(
    sim_module, clock
):
    bridge, explorer, execute, new_handle = _exploring(sim_module)
    climb = [{"roll_deg": -0.3 * i, "x": 2.5 + 0.0005 * i} for i in range(60)]
    _sim_ticks(bridge, clock, climb)
    assert bridge._nav_failure_reason.startswith("tilt rising")
    explorer.tick()
    assert explorer.active and explorer.status == "waiting"
    assert explorer.controller_replan_attempts == 1
    explorer.replan_client.call_async.assert_called_once()

    # The replacement route starts while the robot is still over the limit.
    explorer.replan_client.call_async.return_value.set_result(
        NS(success=True, message="")
    )
    execute(3, new_handle())
    _sim_ticks(bridge, clock, [{"roll_deg": -31.0, "x": 2.53}])
    assert bridge._nav_failure_reason.startswith(
        "tilt 31° exceeds the 30° terminal limit"
    )
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"


# -------------------------------------------------------- hardware bridge

from test_adapter_ros2 import (  # noqa: E402
    _route_bridge,
    _route_plan,
    _submit_route,
    mod,  # noqa: F401 - the module-scoped adapter_ros2 fixture
)


def _hw_attitude(bridge, pitch_deg, x=2.5):
    bridge.tf_buffer.lookup_transform.return_value = NS(
        transform=NS(
            translation=NS(x=x, y=0.0, z=0.3),
            rotation=quaternion(0.0, pitch_deg, -151.0),
        )
    )


def test_hardware_pitch_past_the_limit_fails_the_route(mod):
    bridge = _route_bridge(mod)
    generation, handle = _submit_route(bridge, _route_plan())
    _hw_attitude(bridge, -20.0)
    bridge._watchdogs()
    assert bridge.nav_status == "active"

    _hw_attitude(bridge, -26.0)
    bridge._watchdogs()

    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason == (
        "tilt 26° past the 25° limit (roll 0°, pitch -26°); replanning"
    )
    assert bridge._goal_generation == generation
    handle.cancel_goal_async.assert_called_once()
    zero = bridge.pub_cmd.publish.call_args.args[0]
    assert (zero.linear.x, zero.angular.z) == (0.0, 0.0)
    frames = [c.args[:2] for c in bridge.tf_buffer.lookup_transform.call_args_list]
    assert (bridge.navigation_frame, bridge.base_frame) in frames


def test_hardware_without_a_transform_gathers_no_evidence(mod):
    bridge = _route_bridge(mod)
    _generation, handle = _submit_route(bridge, _route_plan())
    bridge.tf_buffer.lookup_transform.side_effect = RuntimeError("no transform")
    for _ in range(20):
        bridge._watchdogs()
    assert bridge.nav_status == "active"
    handle.cancel_goal_async.assert_not_called()


def test_hardware_tilt_limit_comes_from_the_robot_config(mod):
    bridge = _route_bridge(mod)
    bridge.cfg["tilt_limit_deg"] = 35.0
    bridge.cfg["tilt_terminal_deg"] = 40.0
    _submit_route(bridge, _route_plan())
    _hw_attitude(bridge, -30.0)
    bridge._watchdogs()
    assert bridge.nav_status == "active"
    _hw_attitude(bridge, -36.0)
    bridge._watchdogs()
    assert bridge._nav_failure_reason.startswith("tilt 36° past the 35° limit")


# ------------------------------------------------------- ROS 1 hardware bridge

from test_adapter_ros1 import _bridge as _ros1_bridge  # noqa: E402
from test_adapter_ros1 import mod as ros1  # noqa: E402,F401 - module fixture


def _ros1_route(ros1, topics=None, actions=None):
    cfg = {"topics": topics or {}, "actions": actions or {}}
    bridge = _ros1_bridge(ros1, cfg)
    bridge._pending_drive = None
    bridge.navigate_to({"x": 5.0, "y": 0.0})
    assert bridge.nav_status == "active"
    return bridge


def _ros1_attitude(bridge, pitch_deg=0.0, x=2.5, roll_deg=0.0):
    bridge.tf_buffer.lookup_transform.return_value = NS(
        transform=NS(
            translation=NS(x=x, y=0.0, z=0.3),
            rotation=quaternion(roll_deg, pitch_deg, 75.0),
        )
    )


def _ros1_ticks(bridge, clock, attitudes, dt=0.05):
    for attitude in attitudes:
        clock[0] += dt
        bridge._last_link_at = clock[0]
        _ros1_attitude(bridge, **attitude)
        bridge._watchdogs()


@pytest.fixture
def wall_clock(monkeypatch):
    import time as time_module

    clock = [1000.0]
    monkeypatch.setattr(time_module, "monotonic", lambda: clock[0])
    return clock


def test_ros1_move_base_goal_past_the_limit_is_stopped(ros1, wall_clock):
    bridge = _ros1_route(ros1, actions={"navigate_to_pose": "move_base"})
    generation = bridge._goal_generation
    _ros1_ticks(bridge, wall_clock, [{"pitch_deg": -20.0}])
    assert bridge.nav_status == "active"

    _ros1_ticks(bridge, wall_clock, [{"pitch_deg": -26.0}])

    reason = "tilt 26° past the 25° limit (roll 0°, pitch -26°); replanning"
    assert bridge.nav_status == "failed" and bridge.mode == "idle"
    assert bridge._nav_failure_reason == reason
    assert is_physical_no_progress_failure(reason)
    bridge.nav_client.cancel_goal.assert_called_once()
    zero = bridge.pub_cmd.publish.call_args.args[0]
    assert zero is ros1.Twist.return_value
    assert bridge._goal_generation == generation
    # Latest transform only: no timeout argument, so no wait on the timer.
    assert bridge.tf_buffer.lookup_transform.call_args.args[:2] == (
        bridge.navigation_frame,
        bridge.base_frame,
    )
    assert len(bridge.tf_buffer.lookup_transform.call_args.args) == 3

    # move_base's late PREEMPTED result keeps the failure and its reason.
    bridge._on_goal_done(status=2, generation=generation)
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason == reason
    bridge.t0, bridge.battery = 0.0, None
    bridge.map_pose = lambda: {"x": 2.5, "y": 0.0, "yaw": 0.0}
    assert bridge.state()["nav_failure_reason"] == reason

    # The next goal starts clean.
    bridge.navigate_to({"x": 6.0, "y": 0.0})
    assert bridge._nav_failure_reason is None
    _ros1_ticks(bridge, wall_clock, [{"pitch_deg": -5.0}])
    assert bridge.nav_status == "active"


def test_ros1_topic_goal_rising_tilt_is_a_no_progress_failure(ros1, wall_clock):
    bridge = _ros1_route(
        ros1, topics={"nav_goal": "move_base_simple/goal", "nav_stop": "stop"}
    )
    climb = [{"roll_deg": -0.3 * i, "x": 2.5 + 0.0005 * i} for i in range(60)]
    _ros1_ticks(bridge, wall_clock, climb)
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith("tilt rising")
    assert is_physical_no_progress_failure(bridge._nav_failure_reason)
    ros1.Int8.assert_any_call(data=1)
    assert bridge.goal is None


def test_ros1_falls_back_to_odometry_attitude(ros1, wall_clock):
    bridge = _ros1_route(ros1, topics={"nav_goal": "move_base_simple/goal"})
    bridge.tf_buffer.lookup_transform.side_effect = RuntimeError("no transform")
    orientation = quaternion(0.0, 29.0, 10.0)
    bridge._on_odom(
        NS(
            header=NS(frame_id="odom"),
            pose=NS(pose=NS(position=NS(x=1.0, y=0.0, z=0.0), orientation=orientation)),
        )
    )
    assert set(bridge._odom_pose) == {"x", "y", "z", "yaw"}
    bridge._watchdogs()
    assert bridge._nav_failure_reason.startswith("tilt 29° past the 25° limit")


def test_ros1_idle_robot_is_not_supervised(ros1, wall_clock):
    bridge = _ros1_bridge(ros1)
    bridge._pending_drive = None
    _ros1_ticks(bridge, wall_clock, [{"pitch_deg": -80.0}])
    assert bridge.nav_status == "idle"
    assert getattr(bridge, "_nav_failure_reason", None) is None


def test_ros1_goal_replaced_while_sampling_is_not_failed(ros1, wall_clock):
    """Evidence gathered for goal 1 must not fail goal 2 (no goal lock)."""
    bridge = _ros1_route(ros1, topics={"nav_goal": "move_base_simple/goal"})
    assert bridge._goal_generation == 1
    _ros1_attitude(bridge, pitch_deg=-29.0)
    sample = bridge._attitude_sample

    def sample_while_the_operator_sends_a_new_goal():
        attitude = sample()
        bridge.navigate_to({"x": 8.0, "y": 1.0})  # generation 1 -> 2
        return attitude

    bridge._attitude_sample = sample_while_the_operator_sends_a_new_goal
    bridge._last_link_at = wall_clock[0]
    bridge._watchdogs()

    assert bridge._goal_generation == 2
    assert bridge.nav_status == "active", "the replacement goal keeps running"
    assert bridge.goal == {"x": 8.0, "y": 1.0}
    assert bridge._nav_failure_reason is None

    # The rejected failure un-latched the guard: the next tick judges goal 2,
    # which is still past the limit.
    bridge._attitude_sample = sample
    bridge._watchdogs()
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith("tilt 29° past the 25° limit")


def test_ros1_goal_replaced_before_it_is_named_is_judged_as_itself(ros1, wall_clock):
    """The replacement lands between the tick start and the goal read.

    The supervised token is the generation, so the goal the tilt is judged
    for and the goal that fails are the same one (review r2: generation 1 was
    captured, goal 2 was latched, the failure of 1 was rejected, and goal 2
    was never checked again).
    """
    bridge = _ros1_route(ros1, topics={"nav_goal": "move_base_simple/goal"})
    _ros1_attitude(bridge, pitch_deg=-29.0)
    name_goal = bridge._tilt_guard_goal

    def replaced_just_before_the_read():
        if bridge._goal_generation == 1:
            bridge.navigate_to({"x": 8.0, "y": 1.0})  # generation 1 -> 2
        return name_goal()

    bridge._tilt_guard_goal = replaced_just_before_the_read
    bridge._last_link_at = wall_clock[0]
    bridge._watchdogs()

    assert bridge._goal_generation == 2
    assert bridge.nav_status == "failed", "goal 2 is past the limit too"
    assert bridge._nav_failure_reason.startswith("tilt 29° past the 25° limit")


def test_a_rejected_failure_unlatches_the_guard():
    from adapters.tilt_guard import tilt_guard_tick

    attempts = []
    bridge = NS(
        cfg={},
        nav_status="active",
        _goal_handle=object(),
        _goal_generation=7,
        _attitude_sample=lambda: sample(pitch_deg=-30.0),
        _fail_route_progress=lambda generation, reason: attempts.append(generation)
        or len(attempts) > 1,
    )
    assert tilt_guard_tick(bridge, now=0.0) is False, "first failure rejected"
    assert tilt_guard_tick(bridge, now=0.05) is True, "re-evaluated, not latched"
    assert attempts == [7, 7]


@pytest.mark.parametrize("tilt, recoverable", [(27, True), (31, False)])
def test_two_thresholds_classify_recovery(tilt, recoverable):
    reason = TiltGuard().observe(0, sample(roll_deg=tilt), object())
    assert is_physical_no_progress_failure(reason) is recoverable
    assert ("terminal limit" in reason) is not recoverable


def test_zero_terminal_disables_only_the_terminal_rule():
    guard = bridge_tilt_guard(NS(cfg={"tilt_terminal_deg": 0}))
    reason = guard.observe(0, sample(roll_deg=70), object())
    assert is_physical_no_progress_failure(reason)


@pytest.mark.parametrize(
    "terminal", [-1, 91, float("nan"), float("inf"), True, "bad", 20]
)
def test_bad_hardware_terminal_warns_and_falls_back(terminal, caplog):
    guard = bridge_tilt_guard(
        NS(cfg={"tilt_limit_deg": 35, "tilt_terminal_deg": terminal})
    )
    assert math.degrees(guard.terminal) == pytest.approx(35)
    assert "tilt_terminal_deg" in caplog.text
    assert not is_physical_no_progress_failure(guard.observe(0, sample(36), object()))


@pytest.mark.parametrize(
    "terminal",
    [-1, 91, float("nan"), float("inf"), True, "bad", 20, {"spoot": 40}, {"spot": 20}],
)
def test_bad_sim_terminal_is_a_config_error(sim_module, terminal):
    from unittest.mock import MagicMock

    with pytest.raises(ValueError, match="fleet.tilt_terminal_deg"):
        sim_module.build_bridges(
            MagicMock(),
            "http://backend",
            "r",
            ["bunker"],
            {"tilt_terminal_deg": terminal},
            {},
        )


@pytest.mark.parametrize(
    "fleet, expected",
    [
        ({}, [(25, 30), (25, 30), (35, 40)]),
        ({"tilt_limit_deg": 45}, [(45, 45)] * 3),
        ({"tilt_terminal_deg": 0}, [(25, 0), (25, 0), (35, 0)]),
    ],
)
def test_sim_platform_threshold_defaults_and_overrides(sim_module, fleet, expected):
    from unittest.mock import MagicMock

    bridges = sim_module.build_bridges(
        MagicMock(), "http://backend", "r", ["bunker", "scout_mini", "spot"], fleet, {}
    )
    assert [
        (b.cfg["tilt_limit_deg"], b.cfg["tilt_terminal_deg"]) for b in bridges
    ] == expected
    if not fleet:
        spot = bridge_tilt_guard(bridges[-1])
        assert spot.observe(0, sample(34), object()) is None
        assert is_physical_no_progress_failure(spot.observe(1, sample(36), object()))
        assert not is_physical_no_progress_failure(
            spot.observe(2, sample(41), object())
        )


def test_recoverable_tilt_exhausts_bounded_exploration_replans(sim_module, clock):
    from concurrent.futures import Future

    bridge, explorer, execute, new_handle = _exploring(sim_module)
    for attempt in range(explorer.controller_replan_max_attempts + 1):
        explorer.replan_client.call_async.return_value = Future()
        _sim_ticks(bridge, clock, [{"roll_deg": 27}])
        explorer.tick()
        if attempt < explorer.controller_replan_max_attempts:
            assert explorer.active and explorer.status == "waiting"
            explorer.replan_client.call_async.return_value.set_result(
                NS(success=True, message="")
            )
            execute(3 + attempt, new_handle())
    assert not explorer.active and explorer.status == "blocked"
    assert (
        explorer.replan_client.call_async.call_count
        == explorer.controller_replan_max_attempts
    )


@pytest.mark.parametrize(
    "roll,pitch,escape", [(0, 0, True), (7.9, 0, True), (-9, 0, False), (0, 9, False)]
)
@pytest.mark.parametrize("reason", ["Failed to make progress", "error_code=104"])
def test_sim_failed_route_escapes_only_when_level(
    sim_module, roll, pitch, escape, reason
):
    bridge, generation, _ = _sim_route(sim_module)
    _sim_attitude(bridge, roll_deg=roll, pitch_deg=pitch)
    bridge._finish_goal("failed", generation, reason=reason)
    assert (bridge._escape_from is not None) is escape
    assert bridge.mode == ("recover" if escape else "idle")
    if not escape:
        assert (
            "skipping wedge escape" in bridge.node.get_logger().warn.call_args.args[0]
        )


@pytest.mark.parametrize(
    "reason",
    [
        "tilt rising 11° in 2.0 s without progress (0.01 m; roll 11°, pitch 0°)",
        "tilt 27° past the 25° limit (roll 27°, pitch 0°); replanning",
        "tilt 31° exceeds the 30° terminal limit (roll 31°, pitch 0°)",
    ],
)
def test_sim_tilt_failure_never_escapes_even_after_leveling(sim_module, reason):
    bridge, generation, _ = _sim_route(sim_module)
    _sim_attitude(bridge)
    bridge._finish_goal("failed", generation, reason=reason)
    assert bridge._escape_from is None
    assert bridge._nav_failure_reason == reason


@pytest.mark.parametrize("roll,physical", [(12, True), (0, False)])
def test_sim_controller_error_104_replans_without_blind_escape(
    sim_module, clock, roll, physical
):
    from test_route_progress import _ImmediateFuture

    bridge, explorer, _, _ = _exploring(sim_module)
    _sim_attitude(bridge, roll_deg=roll)
    outcome = NS(status=sim_module.GoalStatus.STATUS_ABORTED, result=NS(error_code=104))
    bridge._goal_result(
        _ImmediateFuture(outcome), bridge._goal_generation, bridge._goal_handle
    )
    assert is_physical_no_progress_failure(bridge._nav_failure_reason) is physical
    assert "error_code=104" in bridge._nav_failure_reason
    assert bridge._escape_from is None
    explorer.tick()
    assert explorer.active
    assert explorer.status == "waiting"
    assert explorer.controller_replan_attempts == 1
    assert explorer.replan_client.call_async.call_count == 1
    assert explorer.terrain_exclusions.record_trip.call_count == int(physical)


def test_sim_typed_invalid_path_replans_without_escape_or_terrain_zone(
    sim_module, clock
):
    """Run 12's Scout: a message-less Jazzy INVALID_PATH on level ground."""
    from test_route_progress import _ImmediateFuture

    bridge, explorer, _, _ = _exploring(sim_module)
    _sim_attitude(bridge)
    outcome = NS(
        status=sim_module.GoalStatus.STATUS_ABORTED,
        result=NS(error_msg="", error_code=103, INVALID_PATH=103),
    )
    bridge._goal_result(
        _ImmediateFuture(outcome), bridge._goal_generation, bridge._goal_handle
    )
    assert bridge._nav_failure_reason == "Invalid path; error_code=103"
    assert not is_physical_no_progress_failure(bridge._nav_failure_reason)
    assert bridge._escape_from is None and bridge.mode == "idle"
    explorer.tick()
    assert explorer.active and explorer.status == "waiting"
    assert explorer.controller_replan_attempts == 1
    assert explorer.replan_client.call_async.call_count == 1
    explorer.terrain_exclusions.record_trip.assert_not_called()


def test_sim_controller_error_104_at_terminal_tilt_records_trip_and_stops(
    sim_module, clock
):
    from test_route_progress import _ImmediateFuture

    bridge, explorer, _, _ = _exploring(sim_module)
    _sim_attitude(bridge, roll_deg=32)
    outcome = NS(status=sim_module.GoalStatus.STATUS_ABORTED, result=NS(error_code=104))
    bridge._goal_result(
        _ImmediateFuture(outcome), bridge._goal_generation, bridge._goal_handle
    )
    assert "terminal limit" in bridge._nav_failure_reason
    assert bridge._escape_from is None

    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"
    explorer.terrain_exclusions.record_trip.assert_called_once()
    explorer.replan_client.call_async.assert_not_called()


@pytest.mark.parametrize("unknown", [False, True])
def test_sim_tilt_does_not_downgrade_terminal_or_unknown_ownership(
    sim_module, clock, unknown
):
    bridge, explorer, _, _ = _exploring(sim_module)
    _sim_attitude(bridge, roll_deg=32)
    bridge._nav_quiet_unknown = unknown
    reason = (
        "error_code=104"
        if unknown
        else "tilt 32° exceeds the 30° terminal limit (roll 32°, pitch 0°)"
    )
    bridge._finish_goal("failed", bridge._goal_generation, reason=reason)
    assert bridge._escape_from is None
    assert "terminal limit" in bridge._nav_failure_reason
    explorer.tick()
    assert not explorer.active
    explorer.terrain_exclusions.record_trip.assert_called_once()
    explorer.replan_client.call_async.assert_not_called()


def test_sim_escape_stops_if_attitude_becomes_tilted(sim_module, clock, monkeypatch):
    monkeypatch.setattr(
        sim_module, "Twist", lambda: NS(linear=NS(x=0.0), angular=NS(z=0.0))
    )
    bridge, generation, _ = _sim_route(sim_module)
    bridge._clear_escape = sim_module.RobotBridge._clear_escape.__get__(bridge)
    _sim_attitude(bridge)
    bridge._finish_goal("failed", generation, reason="Failed to make progress")
    assert bridge._escape_from is not None
    bridge.escape_tick()
    assert bridge.pub_cmd.publish.call_args.args[0].linear.x < 0
    bridge.pub_cmd.publish.reset_mock()
    _sim_attitude(bridge, roll_deg=-12)
    bridge.escape_tick()
    assert bridge._escape_from is None and bridge.mode == "idle"
    assert bridge.pub_cmd.publish.call_args_list
    assert all(c.args[0].linear.x == 0 for c in bridge.pub_cmd.publish.call_args_list)
    assert bridge._nav_failure_reason == "Failed to make progress"


@pytest.mark.parametrize(
    "roll,pitch,detail",
    [
        (0, 0, "against real geometry"),
        (-12, 0, "traction loss on a slope"),
        (0, 12, "traction loss on a slope"),
        (8, 8, "traction loss on a slope"),
    ],
)
def test_sim_escape_stall_diagnostic_distinguishes_slope_traction(
    sim_module, clock, monkeypatch, roll, pitch, detail
):
    monkeypatch.setattr(
        sim_module, "Twist", lambda: NS(linear=NS(x=0.0), angular=NS(z=0.0))
    )
    bridge, generation, _ = _sim_route(sim_module)
    bridge._clear_escape = sim_module.RobotBridge._clear_escape.__get__(bridge)
    _sim_attitude(bridge)
    bridge._finish_goal("failed", generation, reason="Failed to make progress")
    assert bridge.mode == "recover"
    clock[0] += 2.6
    _sim_attitude(bridge, roll_deg=roll, pitch_deg=pitch)
    bridge.escape_tick()
    message = bridge.node.get_logger().warn.call_args.args[0]
    assert "wedge escape made no progress" in message
    assert detail in message
    if detail == "traction loss on a slope":
        assert "against real geometry" not in message
    assert bridge._escape_from is None
    assert bridge.pub_cmd.publish.call_args.args[0].linear.x == 0


@pytest.mark.parametrize("reason", ["error_code=104", "Failed to make progress"])
@pytest.mark.parametrize(
    "roll,limit,terminal,replan",
    [
        (29, 25, 30, True),
        (30, 25, 30, False),
        (31, 25, 30, False),
        (39, 35, 40, True),
        (41, 35, 40, False),
        (45, 25, 0, True),
        (45, 0, 30, True),
    ],
)
def test_sim_controller_failure_at_terminal_tilt_blocks_without_replan(
    sim_module, clock, reason, roll, limit, terminal, replan
):
    bridge, explorer, _, _ = _exploring(sim_module)
    bridge.cfg.update(tilt_limit_deg=limit, tilt_terminal_deg=terminal)
    _sim_attitude(bridge, roll_deg=roll)
    bridge._finish_goal("failed", bridge._goal_generation, reason=reason)
    assert bridge._escape_from is None
    assert is_physical_no_progress_failure(bridge._nav_failure_reason) is replan
    if not replan:
        assert "terminal limit" in bridge._nav_failure_reason
        assert "tilted recovery; replanning" not in bridge._nav_failure_reason
        assert any(
            reason in call.args[0]
            for call in bridge.node.get_logger().warn.call_args_list
        )
    explorer.tick()
    assert explorer.active is replan
    assert explorer.status == ("waiting" if replan else "blocked")
    assert explorer.replan_client.call_async.call_count == int(replan)


@pytest.mark.parametrize("key", ["tilt_limit_deg", "tilt_terminal_deg"])
def test_sim_bad_threshold_error_explains_zero_scope(sim_module, key):
    from unittest.mock import MagicMock

    with pytest.raises(ValueError) as error:
        sim_module.build_bridges(
            MagicMock(), "http://backend", "robot_", ["bunker"], {key: -1}, {}
        )
    message = str(error.value)
    assert "0 disables this threshold" in message
    assert "tilt_limit_deg=0 disables the whole guard" in message


@pytest.mark.parametrize("tilt, still_exploring", [(27, True), (31, False)])
def test_mgg_records_recoverable_and_terminal_tilt_as_terrain_no_go(
    sim_module, clock, tilt, still_exploring
):
    from unittest.mock import Mock

    bridge, explorer, _, _ = _exploring(sim_module)
    zones = Mock()
    # A terminal trip is recorded before the session stops (run 9: none was).
    zones.record_trip.side_effect = lambda **_pose: seen.append(explorer.active)
    seen = []
    explorer.terrain_exclusions = zones
    _sim_ticks(bridge, clock, [{"roll_deg": tilt}])
    explorer.tick()
    assert seen == [True]
    assert explorer.active is still_exploring
    explorer.tick()
    assert zones.record_trip.call_count == 1  # once per failed controller goal


@pytest.mark.parametrize(
    "reason",
    [
        "Failed to make progress",
        "no progress along the route for 30 s",
        "error_code=104; tilted recovery; replanning",
    ],
)
@pytest.mark.parametrize("roll", [0, 32])
def test_sim_latched_unknown_does_not_retire_physical_exploration_failure(
    sim_module, clock, reason, roll
):
    bridge, explorer, _, _ = _exploring(sim_module)
    _sim_attitude(bridge, roll_deg=roll)
    bridge._nav_quiet_unknown = True
    bridge._finish_goal("failed", bridge._goal_generation, reason=reason)

    explorer.tick()

    assert explorer.active
    assert explorer.status == "waiting"
    assert explorer.controller_replan_attempts == 1
    assert bridge._nav_failure_reason == reason


@pytest.mark.parametrize("roll", [0, 32])
def test_sim_stale_unknown_result_only_retries_below_terminal_tilt(
    sim_module, clock, roll
):
    from test_route_progress import _ImmediateFuture

    bridge, explorer, _, _ = _exploring(sim_module)
    _sim_attitude(bridge, roll_deg=roll)
    generation = bridge._goal_generation
    bridge._goal_result(_ImmediateFuture(NS(status=0)), generation - 1)
    assert bridge._nav_quiet_unknown is True
    bridge._goal_result(
        _ImmediateFuture(
            NS(status=sim_module.GoalStatus.STATUS_ABORTED, result=NS(error_code=104))
        ),
        generation,
        bridge._goal_handle,
    )

    explorer.tick()

    assert bridge._escape_from is None
    if roll == 32:
        assert not explorer.active
        assert explorer.status == "blocked"
        assert "terminal limit" in bridge._nav_failure_reason
        explorer.terrain_exclusions.record_trip.assert_called_once()
        explorer.replan_client.call_async.assert_not_called()
    else:
        assert explorer.active
        assert explorer.status == "waiting"
        assert explorer.controller_replan_attempts == 1
        assert bridge._nav_failure_reason == "error_code=104"


@pytest.mark.parametrize("roll", [0, 12, 32])
@pytest.mark.parametrize("late_stale_result", [False, True])
def test_sim_same_goal_unknown_result_keeps_controller_failure_terminal(
    sim_module, clock, roll, late_stale_result
):
    from test_route_progress import _ImmediateFuture

    bridge, explorer, _, _ = _exploring(sim_module)
    _sim_attitude(bridge, roll_deg=roll)
    bridge._goal_result(
        _ImmediateFuture(NS(status=0, result=NS(error_code=104))),
        bridge._goal_generation,
        bridge._goal_handle,
    )
    if late_stale_result:
        bridge._goal_result(_ImmediateFuture(NS(status=0)), bridge._goal_generation - 1)

    explorer.tick()

    assert not explorer.active
    assert explorer.status == "blocked"
    if roll == 32:
        assert "terminal limit" in bridge._nav_failure_reason
        explorer.terrain_exclusions.record_trip.assert_called_once()
    else:
        assert bridge._nav_failure_reason == "error_code=104"
        explorer.terrain_exclusions.record_trip.assert_not_called()
    assert bridge._escape_from is None
    explorer.replan_client.call_async.assert_not_called()


def test_sim_level_physical_failure_still_arms_escape_during_exploration(
    sim_module, clock
):
    bridge, explorer, _, _ = _exploring(sim_module)
    _sim_attitude(bridge)
    bridge._finish_goal(
        "failed", bridge._goal_generation, reason="Failed to make progress"
    )

    assert explorer.active
    assert bridge._escape_from is not None
    assert bridge.mode == "recover"
    explorer.tick()
    assert explorer.status == "waiting"
    assert explorer.controller_replan_attempts == 1
