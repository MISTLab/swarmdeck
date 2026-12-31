"""ROS watchdog timers must remain effective while telemetry is stalled."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from test_adapter_sim_goals import _ImmediateFuture


def _twist():
    return SimpleNamespace(
        linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=0.0)
    )


def _timed_bridge(sim_module, monkeypatch):
    clock = {"now": 100.0}
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: clock["now"])
    monkeypatch.setattr(sim_module, "Twist", _twist)
    monkeypatch.delenv("SWARMDECK_DETECTOR_URL", raising=False)
    monkeypatch.setattr(
        "adapters.exploration.configure_exploration", lambda bridge: None
    )
    monkeypatch.setattr(
        "adapters.objective_planning.configure_objective_planning", lambda bridge: None
    )
    node = MagicMock()
    timers = []

    def create_timer(period, callback):
        timer = SimpleNamespace(period=period, callback=callback)
        timers.append(timer)
        return timer

    node.create_timer.side_effect = create_timer
    bridge = sim_module.RobotBridge(node, "robot_0", "http://backend")
    velocities = []
    bridge.pub_cmd = SimpleNamespace(publish=velocities.append)
    # Select the actual registered callback; simply calling _watchdogs directly
    # would miss the bug where sim never schedules it independently of telemetry.
    # The other timer opens depth for camera goals (no detector here).
    (watchdog,) = [t for t in timers if t.callback.__name__ == "_watchdogs"]
    assert watchdog.period == 0.05
    return bridge, watchdog.callback, clock, velocities


def _active_route(bridge):
    bridge.nav_status, bridge.mode = "active", "nav"
    bridge.goal = {"x": 1.0, "y": 2.0}
    handle = MagicMock(accepted=True)
    bridge._goal_response(_ImmediateFuture(handle), 0)
    bridge.note_link_activity()
    return handle


def _moving():
    command = _twist()
    command.linear.x = 0.3
    return command


@pytest.mark.parametrize("elapsed", [0.5, 2.0, 3600.0])
def test_sim_timer_keeps_a_route_running_when_the_link_goes_stale(
    sim_module, monkeypatch, elapsed
):
    """Out of radio contact, the robot keeps doing its part: the route runs on."""
    bridge, tick, clock, velocities = _timed_bridge(sim_module, monkeypatch)
    handle = _active_route(bridge)
    command = _moving()

    clock["now"] += elapsed
    tick()  # session_state_tick and websocket processing remain stalled.

    assert bridge.nav_status == "active"
    assert bridge._goal_handle is handle
    assert bridge._goal_generation == 0
    assert bridge.goal == {"x": 1.0, "y": 2.0}
    assert velocities == []
    bridge._on_nav_cmd_vel(command)
    assert velocities == [command]


def test_sim_timer_stops_teleop_when_the_link_goes_stale(sim_module, monkeypatch):
    bridge, tick, clock, velocities = _timed_bridge(sim_module, monkeypatch)
    # Only the link watchdog can stop this drive: the deadman is far away.
    bridge.cfg = {**bridge.cfg, "drive_timeout_s": 60.0}
    bridge.note_drive_command(0.2, -0.1)
    tick()
    assert bridge.mode == "teleop"
    velocities.clear()

    clock["now"] += 2.0
    tick()

    assert bridge.mode == "idle"
    assert velocities and velocities[-1].linear.x == velocities[-1].angular.z == 0.0


def test_sim_timer_drops_a_drive_latched_before_the_link_went_stale(
    sim_module, monkeypatch
):
    """The link watchdog runs before the latch: nothing moves, not even once."""
    bridge, tick, clock, velocities = _timed_bridge(sim_module, monkeypatch)
    bridge.note_drive_command(0.2, -0.1)

    clock["now"] += 2.0
    tick()

    assert bridge._pending_drive is None
    assert bridge.mode == "idle"
    assert velocities == []


def test_sim_dropped_connection_drops_a_latched_but_unapplied_drive(
    sim_module, monkeypatch
):
    bridge, tick, clock, velocities = _timed_bridge(sim_module, monkeypatch)
    bridge.note_drive_command(0.2, -0.1)

    bridge.stop_teleop()  # The server connection drops before the next tick.
    tick()

    assert bridge._pending_drive is None
    assert bridge.mode == "idle"
    assert velocities == []


def test_sim_stop_delivered_before_the_link_is_lost_still_holds(
    sim_module, monkeypatch
):
    bridge, tick, clock, velocities = _timed_bridge(sim_module, monkeypatch)
    _active_route(bridge)
    bridge.stop()
    velocities.clear()

    clock["now"] += 3600.0
    tick()
    bridge.stop_teleop()  # The server connection drops.
    bridge._on_nav_cmd_vel(_moving())

    assert bridge.mode == "estop"
    assert bridge.nav_status == "idle"
    assert bridge._goal_handle is None
    assert velocities == []


def test_sim_timer_consumes_pending_drive_and_applies_deadman(sim_module, monkeypatch):
    bridge, tick, clock, velocities = _timed_bridge(sim_module, monkeypatch)
    bridge.note_drive_command(0.2, -0.1)

    tick()

    assert bridge._pending_drive is None
    assert bridge.mode == "teleop"
    assert len(velocities) == 1
    assert velocities[0].linear.x == 0.2
    assert velocities[0].angular.z == -0.1
    tick()
    assert len(velocities) == 1
    clock["now"] += 0.5
    tick()
    assert bridge.mode == "idle"
    assert len(velocities) == 2
    assert velocities[-1].linear.x == velocities[-1].angular.z == 0.0


def test_sim_timer_skips_a_held_goal_lock_and_stops_teleop_on_the_next_tick(
    sim_module, monkeypatch
):
    """C1: the timer runs on the executor thread; it must never block on the lock."""
    import threading
    import time as real_time

    bridge, tick, clock, velocities = _timed_bridge(sim_module, monkeypatch)
    bridge.cfg = {**bridge.cfg, "drive_timeout_s": 60.0}
    bridge.note_drive_command(0.2, 0.0)
    tick()
    assert bridge.mode == "teleop"
    velocities.clear()
    clock["now"] += 2.0
    taken, release = threading.Event(), threading.Event()

    def hold():
        with bridge._goal_lock:
            taken.set()
            release.wait(5.0)

    holder = threading.Thread(target=hold, daemon=True)
    holder.start()
    assert taken.wait(1.0)
    try:
        started = real_time.perf_counter()
        tick()
        assert real_time.perf_counter() - started < 0.1
        assert bridge.mode == "teleop"
        assert velocities == []
    finally:
        release.set()
        holder.join(1.0)

    tick()
    assert bridge.mode == "idle"
    assert velocities and velocities[-1].linear.x == 0.0


@pytest.mark.parametrize("command", ["stop", "cancel", "cancel_goal"])
def test_sim_stop_and_cancel_drop_a_latched_drive(sim_module, monkeypatch, command):
    """M1: the timer must not re-apply a drive latched before Stop or cancel."""
    bridge, tick, clock, velocities = _timed_bridge(sim_module, monkeypatch)
    bridge.note_drive_command(0.2, -0.1)

    getattr(bridge, command)()
    velocities.clear()
    tick()

    assert bridge._pending_drive is None
    assert velocities == []
