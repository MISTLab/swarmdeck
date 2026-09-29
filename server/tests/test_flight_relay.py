"""Drone flight telemetry, commands and alerts through the server."""

import asyncio

from swarmdeck_server.api import gui_socket
from swarmdeck_server.api import state as app
from swarmdeck_server.fleet.registry import Registry


class Sink:
    async def send_json(self, msg):
        pass


def test_flight_telemetry_is_kept_and_forwarded():
    registry = Registry()
    registry.hello({"robot_id": "robot_4", "capabilities": ["flight"]}, Sink())
    robot = registry.update_state(
        {"robot_id": "robot_4", "flight": {"state": "flying", "battery_pct": 80.0}}
    )
    assert robot.flight["state"] == "flying"
    assert robot.to_state()["flight"]["battery_pct"] == 80.0
    registry.update_state({"robot_id": "robot_4", "flight": "junk"})
    assert registry.robots["robot_4"].flight is None


def test_only_known_flight_actions_are_relayed():
    assert gui_socket.flight_command_message({"action": "takeoff"})["action"] == (
        "takeoff"
    )
    assert gui_socket.flight_command_message({"action": "land"})["type"] == (
        "flight_command"
    )
    assert gui_socket.flight_command_message({"action": "disarm"}) is None


def test_a_drive_keeps_its_vertical_speed_only_for_a_drone():
    msg = {"payload": {"linear": 0.3, "angular": 0.0, "vertical": 5.0}}
    assert gui_socket.drive_message(msg, flight=True) == {
        "type": "drive",
        "linear": 0.3,
        "angular": 0.0,
        "vertical": gui_socket.VERTICAL_LIMIT_MPS,
    }
    assert "vertical" not in gui_socket.drive_message(msg, flight=False)
    down = {"payload": {"linear": 0, "angular": 0, "vertical": -0.4}}
    assert gui_socket.drive_message(down, flight=True)["vertical"] == -0.4
    junk = {"payload": {"linear": 0, "angular": 0, "vertical": float("nan")}}
    assert gui_socket.drive_message(junk, flight=True)["vertical"] == 0.0
    assert gui_socket.drive_message({"payload": {"linear": "x"}}, flight=True) is None


def test_a_vertical_only_drive_is_a_moving_command():
    registry = Registry(command_guard=lambda robot_id: True)
    registry.hello({"robot_id": "robot_4", "capabilities": ["flight"]}, Sink())
    climb = {"type": "drive", "linear": 0.0, "angular": 0.0, "vertical": 0.5}
    hover = {"type": "drive", "linear": 0.0, "angular": 0.0, "vertical": 0.0}
    assert asyncio.run(registry.send("robot_4", climb)) is False
    assert asyncio.run(registry.send("robot_4", hover)) is True


def test_flight_alerts_follow_the_robot(monkeypatch):
    raised, cleared = [], []

    async def raise_alert(alert_id, level, kind, message, robot_id=None, detail=None):
        raised.append((alert_id, level, kind, message, robot_id))

    async def clear_alert(alert_id):
        cleared.append(alert_id)

    monkeypatch.setattr(app, "raise_alert", raise_alert)
    monkeypatch.setattr(app, "clear_alert", clear_alert)
    monkeypatch.setattr(app, "_flight_alerts", {})

    class Robot:
        robot_id = "robot_4"
        flight = {
            "alerts": [
                {"code": "low_battery_return", "level": "warn", "message": "Low"},
                {"code": "bad", "level": "loud", "message": "ignored"},
            ]
        }

    asyncio.run(app.sync_flight_alerts(Robot))
    assert raised == [
        ("flight_robot_4_low_battery_return", "warn", "flight", "Low", "robot_4")
    ]
    Robot.flight = {"alerts": []}
    asyncio.run(app.sync_flight_alerts(Robot))
    assert cleared == ["flight_robot_4_low_battery_return"]


def test_a_vertical_only_drive_supersedes_a_pending_stop():
    """Task 15 carry 4 (6a1bfe5): Move up is a motion command."""
    from swarmdeck_server.fleet.registry import supersedes_stop

    assert supersedes_stop(
        {"type": "drive", "linear": 0, "angular": 0, "vertical": 0.5}
    )
    assert supersedes_stop(
        {"type": "drive", "linear": 0, "angular": 0, "vertical": -0.2}
    )
    assert not supersedes_stop(
        {"type": "drive", "linear": 0, "angular": 0, "vertical": 0.0}
    )
    registry = Registry()
    registry.hello({"robot_id": "robot_4", "capabilities": ["flight"]}, Sink())
    registry.robots["robot_4"].stop_sent_at = 1.0
    climb = {"type": "drive", "linear": 0.0, "angular": 0.0, "vertical": 0.5}
    assert asyncio.run(registry.send("robot_4", climb)) is True
    assert registry.robots["robot_4"].stop_sent_at is None


def test_a_ground_drive_ignores_a_malformed_vertical_field():
    """Task 15 F4: `vertical` means nothing to a ground robot, so a malformed
    one cannot reject its drive, the zero-drive release included."""
    for linear in (0.3, 0.0):
        msg = {"payload": {"linear": linear, "angular": 0.0, "vertical": "unused"}}
        assert gui_socket.drive_message(msg, flight=False) == {
            "type": "drive",
            "linear": linear,
            "angular": 0.0,
        }
    # A drone still refuses a vertical speed it cannot read.
    msg = {"payload": {"linear": 0.3, "angular": 0.0, "vertical": "unused"}}
    assert gui_socket.drive_message(msg, flight=True) is None


def test_resume_scouting_is_a_gui_flight_action():
    assert (
        gui_socket.flight_command_message({"action": "resume_scouting"})["action"]
        == "resume_scouting"
    )
    # "Explore here" goes through the live goal endpoint (Task 20), which
    # converts the clicked point into the robot's frame.
    assert gui_socket.flight_command_message({"action": "explore_region"}) is None


HOVERING = {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}


def test_a_drone_flies_one_metre_above_a_surface_it_clicked_below_it():
    from swarmdeck_server.api.teleop_routes import drone_camera_goal

    goal = drone_camera_goal({"x": 5.0, "y": 0.0, "z": -4.0}, HOVERING, 0.354)
    assert goal == {"x": 5.0, "y": 0.0, "z": -3.0, "yaw": 0.0}


def test_a_drone_stops_short_of_a_wall_at_its_height():
    from swarmdeck_server.api.teleop_routes import drone_camera_goal

    goal = drone_camera_goal({"x": 4.0, "y": 0.0, "z": 1.5}, HOVERING, 0.354)
    assert goal == {"x": 4.0 - (0.354 + 0.2), "y": 0.0, "z": 1.5, "yaw": 0.0}
    assert drone_camera_goal({"x": 0.6, "y": 0.0, "z": 1.3}, HOVERING, 0.354) is None
    assert drone_camera_goal({"x": 4.0, "y": 0.0}, HOVERING, 0.354) is None
