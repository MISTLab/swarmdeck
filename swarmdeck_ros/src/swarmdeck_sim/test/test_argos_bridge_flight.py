"""The drone's flight block and odom-frame cloud, without ROS or ARGoS."""

import io
import math
import struct
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
import swarmdeck_argos_bridge as bridge  # noqa: E402


def pose(x, y, z, yaw):
    return (x, y, z, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)) + (0.0,) * 6


def test_without_drift_the_world_target_is_the_odom_target():
    here = pose(1.0, 2.0, 1.2, 0.3)
    x, y, z, yaw = bridge.odom_target_to_world((4.0, 2.0, 1.5, 0.3), here, here, 0.125)
    assert (x, y, yaw) == (pytest.approx(4.0), pytest.approx(2.0), pytest.approx(0.3))
    # The flight system steers the origin anchor, base_height under base_link.
    assert z == pytest.approx(1.5 - 0.125)


def test_drifted_odometry_keeps_the_target_where_the_drone_sees_it():
    """Odometry believes (0, 0) heading 0; the drone is really at (10, 5)
    heading 90 degrees. A target 2 m ahead in odometry is 2 m ahead in the
    world: (10, 7)."""
    est = pose(0.0, 0.0, 1.0, 0.0)
    truth = pose(10.0, 5.0, 1.0, math.pi / 2)
    x, y, z, yaw = bridge.odom_target_to_world((2.0, 0.0, 1.0, 0.0), est, truth, 0.0)
    assert (x, y, z) == (pytest.approx(10.0), pytest.approx(7.0), pytest.approx(1.0))
    assert yaw == pytest.approx(math.pi / 2)


def raw_hits(rows):
    points = np.zeros(len(rows), dtype=bridge.LIDAR_DTYPE)
    for i, (rng, x, y, z, hit) in enumerate(rows):
        points[i] = (rng, x, y, z, 0, hit)
    return points.tobytes()


def test_odom_cloud_applies_the_mount_and_pose_and_drops_self_returns():
    raw = raw_hits(
        [
            (3.0, 3.0, 0.0, 0.0, 1),  # a wall 3 m ahead of the lidar
            (0.3, 0.0, 0.0, 0.3, 1),  # the drone's own rotor
            (30.0, 30.0, 0.0, 0.0, 0),  # no return
        ]
    )
    nav = pose(1.0, 0.0, 2.0, math.pi / 2)
    points, origin = bridge.odom_frame_hits(raw, nav, 0.0, -0.08, 0.45)
    assert points.shape == (1, 3) and points.dtype == np.float32
    # Heading +y: 3 m ahead of a lidar 0.08 m under base_link.
    assert points[0] == pytest.approx([1.0, 3.0, 1.92], abs=1e-5)
    assert origin == pytest.approx([1.0, 0.0, 1.92])


class Socket:
    def __init__(self, data):
        self.data = io.BytesIO(data)

    def recv(self, count):
        return self.data.read(min(count, 3))


def test_flight_observation_reports_collision_and_arming(monkeypatch):
    robot = NS(id="robot_4", pub_collision=Mock(), pub_armed=Mock())
    node = bridge.ArgosBridge.__new__(bridge.ArgosBridge)
    monkeypatch.setattr(bridge, "Bool", lambda data: NS(data=data), raising=False)
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=1_000_000_000))
    node._read_flight(Socket(struct.pack("<BB", 1, 0)), robot)
    assert robot.pub_collision.publish.call_args.args[0].data is True
    assert robot.pub_armed.publish.call_args.args[0].data is False


def test_commands_carry_a_flight_block_for_drones_only():
    ground = NS(velocity_at=lambda now: (0.1, 0.0), pending_teleport=None, aerial=False)
    drone = NS(
        velocity_at=lambda now: (0.0, 0.0),
        pending_teleport=None,
        aerial=True,
        flight_command_world=lambda: (1.0, 2.0, 0.5, 0.25, True),
    )
    node = NS(robots={"g": ground, "d": drone}, world_reset_pending=False)
    sock = Mock()
    bridge.ArgosBridge._send_commands(node, sock, 7, ["g", "d"], 1.0)
    data = sock.sendall.call_args.args[0]
    assert data[:5] == b"SDCM2"
    body = io.BytesIO(data[13:])
    for expected in ("g", "d"):
        (length,) = struct.unpack("<B", body.read(1))
        assert body.read(length).decode() == expected
        body.read(8 + 1)  # velocity, no teleport
        (has_flight,) = struct.unpack("<B", body.read(1))
        if expected == "g":
            assert has_flight == 0
        else:
            assert has_flight == 1
            assert struct.unpack("<4dB", body.read(33)) == (1.0, 2.0, 0.5, 0.25, 1)
    assert body.read(1) == b"\x00"  # no world reset


def test_a_drone_without_poses_or_target_sends_no_flight_block():
    robot = bridge.RobotInterface.__new__(bridge.RobotInterface)
    robot.flight_target = None
    robot.flight_armed = False
    robot.last_odom_pose = pose(0, 0, 0, 0)
    robot.last_truth_pose = pose(0, 0, 0, 0)
    robot.base_height = 0.125
    assert robot.flight_command_world() is None
    robot.flight_target = (1.0, 0.0, 1.0, 0.0)
    robot.last_truth_pose = None
    assert robot.flight_command_world() is None
