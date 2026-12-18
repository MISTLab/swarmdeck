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


class Target(unittest.TestCase):
    def test_pairings(self):
        for project, port in [("mist-ideas-soak-verification", 8180), ("mist-ideas-fleet-gate", 8280)]:
            with patch.object(watch, "docker", side_effect=[project, f"0.0.0.0:{port}"]) as command:
                self.assertEqual(watch.verify_target(project), f"http://127.0.0.1:{port}")
                command.assert_called_with("port", project + "-server-1", "8080/tcp")

    def test_wrong_owner_or_port(self):
        project = "mist-ideas-soak-verification"
        for responses in [["other"], [project, "127.0.0.1:8280"]]:
            with patch.object(watch, "docker", side_effect=responses), patch.object(watch, "fleet") as fleet:
                with self.assertRaises(RuntimeError):
                    watch.main(["--project", project])
                fleet.assert_not_called()

    def test_cli_has_no_implicit_target(self):
        with patch.object(watch, "docker") as command, patch.object(watch, "fleet") as fleet, \
                patch("sys.stderr"), patch("sys.stdout"):
            for args, code in [([], 2), (["--project", "swarmdeck"], 2), (["--help"], 0)]:
                with self.assertRaises(SystemExit) as caught:
                    watch.main(args)
                self.assertEqual(caught.exception.code, code)
            command.assert_not_called()
            fleet.assert_not_called()
