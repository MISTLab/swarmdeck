"""A stop counts only once the robot has it: reached, then confirmed.

A robot out of contact keeps its autonomous work going, so the operator must
be told when a stop may not have reached it.
"""

from __future__ import annotations

import asyncio
import time

import pytest

from swarmdeck_server.api import state as app_module
from swarmdeck_server.api.adapter_socket import handle_adapter_message
from swarmdeck_server.api.gui_socket import handle_gui_message
from swarmdeck_server.api.state import (
    STOP_CONFIRM_TIMEOUT_S,
    load_config,
    settings_store,
    state_loop_tick,
)
from swarmdeck_server.api.teleop_routes import post_robot_stop
from swarmdeck_server.fleet.registry import OFFLINE_AFTER_S
from swarmdeck_server.fleet.registry import registry as app_registry


class _Sink:
    """An adapter socket that buffers every message, as a half-open one does."""

    def __init__(self):
        self.sent = []

    async def send_json(self, message):
        self.sent.append(message)


@pytest.fixture(autouse=True)
def _clean(monkeypatch, tmp_path):
    load_config()
    monkeypatch.delenv("SWARMDECK_MISSION_ID", raising=False)
    monkeypatch.setattr(settings_store, "path", tmp_path / "settings.json")
    monkeypatch.setattr(settings_store, "value", settings_store.validate({}))
    broadcasts = []

    async def capture(message):
        broadcasts.append(message)

    monkeypatch.setattr(app_module, "broadcast", capture)
    for store in (
        app_registry.robots,
        app_registry._sinks,
        app_module._alerts,
        app_module._alert_suppress_until,
        app_module._state_loop_cache,
    ):
        store.clear()
    yield broadcasts
    for store in (
        app_registry.robots,
        app_registry._sinks,
        app_module._alerts,
        app_module._alert_suppress_until,
        app_module._state_loop_cache,
    ):
        store.clear()


def _robot(robot_id, *, online=True, **reported):
    sink = _Sink()
    robot = app_registry.hello({"robot_id": robot_id}, sink=sink)
    for name, value in reported.items():
        setattr(robot, name, value)
    if not online:
        robot.last_seen = time.monotonic() - OFFLINE_AFTER_S - 1.0
    return robot, sink


def _report(robot_id, sink, **fields):
    message = {"type": "robot_state", "robot_id": robot_id, **fields}
    asyncio.run(handle_adapter_message(message, sink))


def _unconfirmed(robot_id):
    return app_module._alerts.get(f"stop_unconfirmed_{robot_id}")


def _after_the_timeout(robot):
    asyncio.run(state_loop_tick(now=robot.stop_sent_at + STOP_CONFIRM_TIMEOUT_S))


def test_stop_all_counts_a_robot_that_is_not_online_as_undelivered():
    """Its socket still accepts the stop, but the link may be gone."""
    _, near_sink = _robot("near")
    _, far_sink = _robot("far", online=False)

    asyncio.run(handle_gui_message({"type": "stop_all"}))

    assert [m["type"] for m in near_sink.sent] == ["stop"]
    assert [m["type"] for m in far_sink.sent] == ["stop"]
    alert = app_module._alerts["stop_all_undelivered"]
    assert alert["level"] == "critical"
    assert alert["message"] == "STOP did not reach far — they may still be moving"


def test_single_robot_stop_counts_a_robot_that_is_not_online_as_undelivered():
    _, sink = _robot("far", online=False)

    response = asyncio.run(post_robot_stop("far"))

    assert response["undelivered"] == ["far"]
    assert [m["type"] for m in sink.sent] == ["cancel_goal", "drive"]
    assert "far" in app_module._alerts["stop_all_undelivered"]["message"]


def test_single_robot_stop_to_an_online_robot_is_delivered():
    robot, _ = _robot("near")

    response = asyncio.run(post_robot_stop("near"))

    assert response["undelivered"] == []
    assert "stop_all_undelivered" not in app_module._alerts
    assert robot.stop_sent_at is not None


def test_a_later_undelivered_stop_names_its_own_robots():
    _robot("near")
    _robot("far", online=False)
    asyncio.run(post_robot_stop("far"))
    asyncio.run(
        handle_gui_message({"type": "acknowledge_alert", "id": "stop_all_undelivered"})
    )

    asyncio.run(handle_gui_message({"type": "stop_all"}))

    assert "far" in app_module._alerts["stop_all_undelivered"]["message"]


def test_a_stop_the_robot_never_confirms_warns_to_use_the_physical_estop():
    robot, _ = _robot("r0", mode="nav", nav_status="active")
    asyncio.run(handle_gui_message({"type": "stop_all"}))

    asyncio.run(state_loop_tick(now=robot.stop_sent_at + STOP_CONFIRM_TIMEOUT_S - 0.1))
    assert _unconfirmed("r0") is None

    _after_the_timeout(robot)
    alert = _unconfirmed("r0")
    assert alert["level"] == "critical"
    assert alert["robot_id"] == "r0"
    assert alert["message"] == (
        "Stop not confirmed by r0: it may be out of contact and still moving. "
        "Use the physical e-stop."
    )


def test_a_robot_reporting_estop_confirms_the_stop():
    robot, sink = _robot("r0", mode="nav", nav_status="active")
    asyncio.run(handle_gui_message({"type": "stop_all"}))
    sent_at = robot.stop_sent_at

    _report("r0", sink, mode="estop", nav_status="cancelled")
    asyncio.run(state_loop_tick(now=sent_at + STOP_CONFIRM_TIMEOUT_S))

    assert robot.stop_sent_at is None
    assert _unconfirmed("r0") is None


def test_a_robot_reporting_idle_and_stopped_confirms_the_single_robot_stop():
    """cancel_goal and a zero drive leave an adapter idle, not in estop."""
    robot, sink = _robot("r0", mode="nav", nav_status="active")
    asyncio.run(post_robot_stop("r0"))

    _report("r0", sink, mode="idle", nav_status="cancelled")

    assert robot.stop_sent_at is None


@pytest.mark.parametrize(
    "reported",
    [
        {"mode": "teleop", "nav_status": "idle"},
        {"mode": "idle", "nav_status": "active"},
        {"mode": "idle", "nav_status": "idle", "exploration_status": "exploring"},
    ],
    ids=["teleop", "route_running", "exploring"],
)
def test_a_robot_still_moving_does_not_confirm_the_stop(reported):
    """A state sent before the robot took the stop says it is still busy."""
    robot, sink = _robot("r0", mode="nav", nav_status="active")
    asyncio.run(handle_gui_message({"type": "stop_all"}))

    _report("r0", sink, **reported)
    _after_the_timeout(robot)

    assert _unconfirmed("r0") is not None


def test_a_late_confirmation_retires_the_warning():
    robot, sink = _robot("r0", mode="nav", nav_status="active")
    asyncio.run(handle_gui_message({"type": "stop_all"}))
    now = robot.stop_sent_at + STOP_CONFIRM_TIMEOUT_S
    asyncio.run(state_loop_tick(now=now))
    assert _unconfirmed("r0") is not None

    _report("r0", sink, mode="estop", nav_status="cancelled")
    asyncio.run(state_loop_tick(now=now + 1.0))

    assert _unconfirmed("r0") is None


def test_a_newer_motion_command_supersedes_the_unconfirmed_stop():
    robot, _ = _robot("r0", mode="nav", nav_status="active", capabilities=["estop"])
    asyncio.run(handle_gui_message({"type": "stop_all"}))
    sent_at = robot.stop_sent_at

    asyncio.run(
        handle_gui_message(
            {
                "type": "drive",
                "robot_id": "r0",
                "payload": {"linear": 0.3, "angular": 0.0},
            }
        )
    )
    asyncio.run(state_loop_tick(now=sent_at + STOP_CONFIRM_TIMEOUT_S))

    assert robot.stop_sent_at is None
    assert _unconfirmed("r0") is None


def test_an_undelivered_stop_is_not_also_held_for_confirmation():
    robot, _ = _robot("far", online=False, mode="nav", nav_status="active")

    asyncio.run(handle_gui_message({"type": "stop_all"}))

    assert robot.stop_sent_at is None
    assert "stop_all_undelivered" in app_module._alerts


def test_repeated_stops_keep_the_first_unconfirmed_stop_time(monkeypatch):
    """A second Stop cannot postpone the warning about the first."""
    robot, _ = _robot("r0", mode="nav", nav_status="active")
    asyncio.run(handle_gui_message({"type": "stop_all"}))
    first = robot.stop_sent_at

    later = first + 2.0
    monkeypatch.setattr("swarmdeck_server.fleet.registry.time.monotonic", lambda: later)
    robot.last_seen = later  # Still online: the second Stop is delivered.
    asyncio.run(handle_gui_message({"type": "stop_all"}))

    assert "stop_all_undelivered" not in app_module._alerts
    assert robot.stop_sent_at == first
    asyncio.run(state_loop_tick(now=first + STOP_CONFIRM_TIMEOUT_S))
    assert _unconfirmed("r0") is not None


@pytest.mark.parametrize(
    "command, clears",
    [
        ({"type": "body_command", "action": "sit"}, False),
        ({"type": "body_command", "action": "damping"}, False),
        ({"type": "body_command", "action": "release"}, False),
        ({"type": "body_command", "action": "claim"}, False),
        ({"type": "drive", "linear": 0.0, "angular": 0.0}, False),
        ({"type": "explore", "enabled": False}, False),
        ({"type": "drive", "linear": 0.3, "angular": 0.0}, True),
        ({"type": "drive", "linear": 0.0, "angular": -0.5}, True),
        ({"type": "plan_objective", "objective": "return_home"}, True),
        ({"type": "explore", "enabled": True}, True),
    ],
)
def test_only_a_motion_command_supersedes_an_unconfirmed_stop(command, clears):
    """A robot that accepted `sit` may still be out of contact and moving."""
    robot, _ = _robot("r0", mode="nav", nav_status="active")
    asyncio.run(handle_gui_message({"type": "stop_all"}))
    sent_at = robot.stop_sent_at

    assert asyncio.run(app_registry.send("r0", command))

    assert robot.stop_sent_at == (None if clears else sent_at)


def test_single_robot_stop_hovers_a_drone_and_ends_its_return():
    """Task 15 Step 9: cancel_goal plus a zero drive left a returning drone
    returning. A drone gets the stop Stop All sends: supervisor stop, hover."""
    drone, drone_sink = _robot("drone", capabilities=["flight", "estop"])
    _, ground_sink = _robot("ground", capabilities=["navigate", "estop"])

    response = asyncio.run(post_robot_stop("drone"))
    asyncio.run(post_robot_stop("ground"))

    assert response["undelivered"] == []
    assert [m["type"] for m in drone_sink.sent] == ["stop"]
    assert drone.stop_sent_at is not None
    assert [m["type"] for m in ground_sink.sent] == ["cancel_goal", "drive"]
