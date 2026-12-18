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

    def test_waiting_is_an_active_autonomous_exploration_state(self):
        self.data["exploration"]["robot_1"] = "waiting"
        self.assertFalse(watch.evidence_gaps(self.data))
        self.data["exploration"]["robot_1"] = "paused_teleop"
        self.assertIn(
            "robot_1 not autonomously exploring throughout",
            watch.evidence_gaps(self.data),
        )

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
        rows = [
            dict(
                robot_id=r,
                online=True,
                live_mapping=dict(telemetry_age_s=float("nan"), component_id=r),
            )
            for r in watch.ROBOTS
        ]
        with (
            patch.object(watch, "check_services"),
            patch.object(watch, "fleet", return_value=rows),
        ):
            with self.assertRaisesRegex(RuntimeError, "authority stale"):
                watch.sample({}, 90)


class Target(unittest.TestCase):
    def test_pairings(self):
        for project, port in [
            ("mist-ideas-soak-verification", 8180),
            ("mist-ideas-fleet-gate", 8280),
        ]:
            with patch.object(
                watch, "docker", side_effect=[project, f"0.0.0.0:{port}"]
            ) as command:
                self.assertEqual(
                    watch.verify_target(project), f"http://127.0.0.1:{port}"
                )
                command.assert_called_with("port", project + "-server-1", "8080/tcp")

    def test_wrong_owner_or_port(self):
        project = "mist-ideas-soak-verification"
        for responses in [["other"], [project, "127.0.0.1:8280"]]:
            with (
                patch.object(watch, "docker", side_effect=responses),
                patch.object(watch, "fleet") as fleet,
            ):
                with self.assertRaises(RuntimeError):
                    watch.main(["--project", project])
                fleet.assert_not_called()

    def test_cli_has_no_implicit_target(self):
        with (
            patch.object(watch, "docker") as command,
            patch.object(watch, "fleet") as fleet,
            patch("sys.stderr"),
            patch("sys.stdout"),
        ):
            for args, code in [
                ([], 2),
                (["--project", "swarmdeck"], 2),
                (["--help"], 0),
            ]:
                with self.assertRaises(SystemExit) as caught:
                    watch.main(args)
                self.assertEqual(caught.exception.code, code)
            command.assert_not_called()
            fleet.assert_not_called()


class Closures(unittest.TestCase):
    def test_peer_override(self):
        project = "mist-ideas-soak-verification"
        prefix = "SWARMDECK_INTER_ROBOT_CLOSURES="
        pose = "SWARMDECK_ROBOT_POSES=cslam"
        with patch.object(
            watch, "docker", side_effect=[pose] + [prefix + "true"] * 4
        ) as inspect:
            self.assertEqual(len(watch.peer_settings(project, "true")), 4)
            self.assertEqual(inspect.call_args.args[-1], project + "-peer3-1")
        for last in ("", prefix + "false", prefix + "broken"):
            with patch.object(
                watch, "docker", side_effect=[pose] + [prefix + "true"] * 3 + [last]
            ):
                with self.assertRaises(RuntimeError):
                    watch.peer_settings(project, "true")

    def test_virtual_soak_separates_split_map_from_service_health(self):
        rows = [
            dict(
                robot_id=r,
                online=True,
                exploration_status="exploring",
                live_mapping=dict(telemetry_age_s=1),
            )
            for r in watch.ROBOTS
        ]
        for expected, count in (("true", 4), ("false", 4), ("true", 1)):
            window = dict(
                exploration=dict.fromkeys(watch.ROBOTS, "exploring"),
                rgbd_bridge_30s=dict.fromkeys(watch.ROBOTS, ("5", "4", "1", "4")),
                inference_gate_30s=dict.fromkeys(watch.ROBOTS, ("4", "1", "2.3")),
                elapsed_s=900,
                map_components=count,
            )
            with (
                patch.object(watch, "verify_target", return_value="local"),
                patch.object(watch, "peer_settings", return_value={"peer0": expected}),
                patch.object(watch, "fleet", return_value=rows),
                patch.object(watch, "sample", return_value=window),
                patch.object(watch.time, "monotonic", side_effect=[0, 1, 2, 902]),
                patch("sys.stdout"),
            ):
                args = [
                    "--project",
                    "mist-ideas-soak-verification",
                    "--expect-closures",
                    expected,
                ]
                if expected == "true" and count == 4:
                    with self.assertRaisesRegex(SystemExit, "still split"):
                        watch.main(args)
                else:
                    watch.main(args)
                watch.PROJECT = watch.API = None

    def test_reject_ground_truth(self):
        with patch.object(
            watch, "docker", return_value="SWARMDECK_ROBOT_POSES=ground_truth"
        ):
            with self.assertRaisesRegex(RuntimeError, "planner poses"):
                watch.peer_settings("mist-ideas-soak-verification", "true")

    def test_service_continuity(self):
        names = [f"test-{s}-1" for s in watch.SERVICES]
        state = '{"Status":"running","OOMKilled":false,"StartedAt":"start","Health":{"Status":"healthy"}}'
        output = "\n".join(
            f"/{name}|running|false|id-{name}|start|{state}" for name in names
        )
        with (
            patch.object(watch, "PROJECT", "test"),
            patch.object(watch, "docker") as docker,
        ):
            docker.return_value = output
            before = watch.check_services()
            self.assertEqual(len(before), 13)
            docker.return_value = output.replace("|start|", "|later|", 1)
            with patch.object(watch, "verify_target", return_value=watch.API):
                with self.assertRaisesRegex(RuntimeError, "restarted"):
                    watch.sample({"containers": before}, 90)
            docker.return_value = output.replace(
                '"Status":"healthy"', '"Status":"unhealthy"', 1
            )
            with self.assertRaisesRegex(RuntimeError, "container failure"):
                watch.check_services()

    def test_service_without_healthcheck(self):
        names = [f"test-{s}-1" for s in watch.SERVICES]
        state = '{"Status":"running","OOMKilled":false,"StartedAt":"start"}'
        output = "\n".join(
            f"/{name}|running|false|id-{name}|start|{state}" for name in names
        )
        with (
            patch.object(watch, "PROJECT", "test"),
            patch.object(watch, "docker", return_value=output),
        ):
            self.assertEqual(len(watch.check_services()), 13)
