"""Simulation reset, quiescence, and navigation-generation contracts."""

from __future__ import annotations

import math
import threading
import time
from unittest.mock import MagicMock

import pytest


@pytest.fixture
def sim(sim_module):
    sim_module.SLAM_GRAPHS.clear()
    return sim_module


def make_bridge(sim):
    bridge = sim.RobotBridge.__new__(sim.RobotBridge)
    bridge.node = MagicMock()
    bridge.id = "robot_0"
    bridge.t0 = 0.0
    bridge.pub_cmd = MagicMock()
    bridge._goal_handle = None
    bridge._goal_generation = 0
    bridge._goal_lock = threading.RLock()
    bridge._nav_execution_enabled = False
    bridge._nav_quiet_unknown = False
    bridge._last_drive_at = 12.0
    bridge._service_clients = {}
    bridge.http_url = "http://server:8080"
    bridge.platform = "bunker"
    bridge.robot_type = "agilex_bunker"
    bridge.footprint_radius = 0.643
    bridge.goal = {"x": 3.0, "y": 1.0}
    bridge.planned_path = [{"x": 1.0, "y": 1.0}]
    bridge.nav_status = "active"
    bridge.mode = "nav"
    bridge._camera_frame = object()
    bridge._camera_dirty = True
    bridge._camera_depth = object()
    bridge._detections = [{"id": "duck_0"}]
    return bridge


def test_reset_is_left_to_the_supervisor(sim):
    """The adapter advertises `reset` for the supervisor but has no handler."""
    bridge = make_bridge(sim)
    assert "reset" in bridge.capabilities()
    assert not hasattr(bridge, "reset")
    assert bridge.session_state_tick() is None
    bridge.pub_cmd.publish.assert_not_called()


def test_reset_readiness_requires_follow_path_and_planner_service(sim):
    bridge = make_bridge(sim)
    bridge.path_client = MagicMock()
    bridge.objective_planner = MagicMock()
    bridge.path_client.server_is_ready.return_value = True
    bridge.objective_planner.client.service_is_ready.return_value = False

    assert bridge.navigation_ready() is False
    bridge.objective_planner.client.service_is_ready.return_value = True
    assert bridge.navigation_ready() is True


class _Twist:
    def __init__(self):
        self.linear = type("Vec", (), {"x": 0.0, "y": 0.0, "z": 0.0})()
        self.angular = type("Vec", (), {"x": 0.0, "y": 0.0, "z": 0.0})()


@pytest.mark.parametrize("status", ["failed", "succeeded", "cancelled"])
def test_a_finished_goal_leaves_the_robot_standing(sim, status):
    """A failed goal sends the robot nowhere by itself: MGG plans the way
    out (a level stall is reported BLOCKED by the local executor)."""
    bridge = make_bridge(sim)
    bridge.map_pose = lambda: {"x": 1.0, "y": 2.0, "yaw": 0.0}

    bridge._finish_goal(status, bridge._goal_generation)
    bridge.pub_cmd.publish.reset_mock()
    bridge.session_state_tick()

    assert bridge.mode == "idle"
    assert bridge.nav_status == status
    bridge.pub_cmd.publish.assert_not_called()
