"""Local tests for the read-only IDEaS ground truth reader. No ROS required."""

import hashlib
import io
import json
import os
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch
from uuid import uuid4

import yaml

import ideas_ground_truth as truth


def message(robot, ns, x=1.0, y=-1.25):
    sec, nano = divmod(ns, truth.NANOSECONDS)
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=sec, nanosec=nano), frame_id="world"
        ),
        child_frame_id=f"{robot}/base_link",
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y))),
    )


class GroundTruth(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "session.yaml"
        self.env = dict(
            SWARMDECK_MISSION_ID=str(uuid4()),
            SWARMDECK_CONFIG=str(self.path),
            SWARMDECK_ROBOT_COUNT="2",
            RUNTIME_DIR=folder.name,
        )
        self.cfg = dict(
            name="ideas-1-2",
            fleet=dict(robot_count=2, robot_prefix="robot_", robot_type="bunker"),
            map=dict(
                start_poses=dict(robot_0={}, robot_1={}),
                ideas=dict(version=5, layout=1, objects=[dict(model="private")]),
            ),
        )
        self.path.write_bytes(yaml.safe_dump(self.cfg).encode())
        self.stream = truth.FleetSteps(self.env)

    def test_join_exact_ticks_once_emit_only_public_fields_and_flush(self):
        sink = MagicMock()
        at = truth.NANOSECONDS + 100
        with redirect_stdout(sink):
            self.stream.observe("robot_0", message("robot_0", at - 1))
            self.stream.observe("robot_1", message("robot_1", at))
            self.stream.observe("robot_1", message("robot_1", at))
            sink.write.assert_not_called()
            self.stream.observe("robot_0", message("robot_0", at, 0.5, 3))
            self.stream.observe("robot_1", message("robot_1", at - 1))
            self.stream.observe("robot_0", message("robot_0", at))
        sink.flush.assert_called_once_with()
        line = "".join(c.args[0] for c in sink.write.call_args_list)
        self.assertEqual(line.count("\n"), 1)
        self.assertEqual(
            json.loads(line),
            dict(
                mission_id=self.env["SWARMDECK_MISSION_ID"],
                config_sha256=hashlib.sha256(self.path.read_bytes()).hexdigest(),
                sim_s=1.0000001,
                poses=dict(robot_0=[0.5, 3], robot_1=[1, -1.25]),
            ),
        )

    def test_missing_peer_is_bounded_and_late_steps_are_discarded(self):
        with redirect_stdout(io.StringIO()) as output:
            for ns in range(100):
                self.stream.observe("robot_0", message("robot_0", ns))
            self.assertEqual(len(self.stream.pending), truth.MAX_PENDING)
            self.stream.observe("robot_1", message("robot_1", 0))
            self.assertEqual(output.getvalue(), "")
            self.stream.observe("robot_1", message("robot_1", 99))
            self.assertEqual(json.loads(output.getvalue())["sim_s"], 99e-9)
        self.assertFalse(self.stream.pending)

    def test_invalid_pose_or_frame_fails_closed(self):
        odom = message("robot_0", 5)
        odom.header.frame_id = "odom"
        for msg in (
            odom,
            message("robot_1", 5),
            message("robot_0", -1),
            message("robot_0", 5, float("nan")),
            message("robot_0", 5, y=float("inf")),
        ):
            with self.assertRaises(ValueError):
                self.stream.observe("robot_0", msg)
        self.stream.observe("robot_0", message("robot_0", 5))
        with self.assertRaises(ValueError):
            self.stream.observe("robot_0", message("robot_0", 5, 2))

    def test_only_generated_ideas_fleets(self):
        for key, value in (
            ("name", "4robot"),
            ("world", "bistro"),
            ("environment", "subt"),
            ("map", {}),
            ("fleet", dict(self.cfg["fleet"], robot_type="scout")),
            ("fleet", dict(self.cfg["fleet"], robot_prefix="unrelated_")),
            ("fleet", dict(self.cfg["fleet"], robot_count=True)),
        ):
            with self.subTest(key=key), self.assertRaises(ValueError):
                truth.robot_ids(dict(self.cfg, **{key: value}))
        for key in ("SWARMDECK_ROBOT_COUNT", "SWARMDECK_MISSION_ID"):
            with self.subTest(key=key), self.assertRaises(ValueError):
                truth.FleetSteps(dict(self.env, **{key: "3"}))

    def test_needs_running_simulator_and_hides_bad_yaml(self):
        with patch.dict(os.environ, self.env):
            with self.assertRaises(SystemExit):
                truth.main()
            self.path.write_text("private: [")
            with self.assertRaises(SystemExit) as stop:
                truth.main()
            self.assertNotIn("private", str(stop.exception))

    def test_only_ground_truth_subscriptions(self):
        (self.path.parent / "session.argos").touch()
        ros = MagicMock()
        modules = {
            "rclpy": ros,
            "rclpy.executors": MagicMock(),
            "rclpy.qos": MagicMock(),
            "nav_msgs": MagicMock(),
            "nav_msgs.msg": MagicMock(),
        }
        with patch.dict("sys.modules", modules), patch.dict(os.environ, self.env):
            truth.main()
        node = ros.create_node.return_value
        calls = node.create_subscription.call_args_list
        self.assertEqual(
            [c.args[1] for c in calls],
            ["/robot_0/ground_truth", "/robot_1/ground_truth"],
        )
        node.create_publisher.assert_not_called()
        node.create_client.assert_not_called()
        with redirect_stdout(io.StringIO()) as output:
            for i, c in enumerate(calls):
                c.args[2](message(f"robot_{i}", 0))
            self.assertEqual(len(json.loads(output.getvalue())["poses"]), 2)


if __name__ == "__main__":
    unittest.main()
