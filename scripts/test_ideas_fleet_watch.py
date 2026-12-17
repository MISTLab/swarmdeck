import unittest
from unittest.mock import patch

import ideas_fleet_watch as watch


class Observer(unittest.TestCase):
    def setUp(self):
        self.data = dict(
            elapsed_s=900,
            exploration=dict.fromkeys(watch.ROBOTS, "exploring"),
            rgbd_bridge_30s=dict.fromkeys(watch.ROBOTS, ("5", "4", "1", "4")),
            inference_gate_30s=dict.fromkeys(watch.ROBOTS, ("4", "1", "2.3")),
        )

    def test_good(self):
        self.assertFalse(watch.evidence_gaps(self.data))

    def test_late_failure(self):
        self.data["exploration"]["robot_1"] = "idle"
        self.data["rgbd_bridge_30s"]["robot_2"] = ("4", "4", "0", "0")
        del self.data["inference_gate_30s"]["robot_3"]
        self.assertEqual(len(watch.evidence_gaps(self.data)), 3)

    def test_log_streams_and_media(self):
        with patch.object(watch.subprocess, "run") as run:
            run.return_value.stdout = b"ok"
            run.return_value.stderr = b"err"
            self.assertEqual(watch.docker("logs"), "ok\nerr")
            run.return_value.stdout = b"\xff\xfe"
            self.assertEqual(watch.docker("exec", binary=True), b"\xff\xfe")

    def test_invalid_age(self):
        rows = [dict(robot_id=r, online=True, live_mapping=dict(
            telemetry_age_s=float("nan"), component_id=r)) for r in watch.ROBOTS]
        with patch.object(watch, "check_services"), patch.object(watch, "fleet", return_value=rows):
            with self.assertRaisesRegex(RuntimeError, "authority stale"):
                watch.sample({}, 90)
