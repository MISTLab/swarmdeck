"""Simulation-only launcher checks, without starting services or acquiring reset locks."""

import contextlib
import io
import json
import os
import sys
import types
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

if sys.platform == "win32":
    with patch.dict(sys.modules, {"fcntl": types.ModuleType("fcntl")}):
        from deploy import simulation_launch as launch
else:
    from deploy import simulation_launch as launch


class Launch(unittest.TestCase):
    def test_overrides_roundtrip(self):
        key = "SWARMDECK_INTER_ROBOT_CLOSURES"
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.enterContext(patch.object(launch, "STATE_ROOT", Path(tmp.name)))
        template = (launch.REPO / "configs/4robot.yaml").read_text()
        for size in (1, 2, 3, 4, 5, 6):
            scenario = Path(tmp.name) / f"{size}robot.yaml"
            scenario.write_text(
                template.replace("robot_count: 4", f"robot_count: {size}")
            )
            for flag, value in (
                ("--inter-robot-closures", "true"),
                ("--no-inter-robot-closures", "false"),
            ):
                with (
                    self.subTest(size=size, flag=flag),
                    patch.dict(
                        os.environ, {key: "false" if value == "true" else "true"}
                    ),
                ):
                    args = launch.parser().parse_args(
                        [
                            "--scenario",
                            str(scenario),
                            "--robot-poses",
                            "cslam",
                            "--drift",
                            flag,
                        ]
                    )
                    spec = json.loads(json.dumps(launch.build_spec(args, "test")))
                    self.assertEqual(spec["robot_count"], size)
                    self.assertEqual(spec["robot_poses"], "cslam")
                    self.assertEqual(launch.process_environment(spec)[key], value)
                    with contextlib.redirect_stdout(io.StringIO()) as output:
                        launch.print_dry_run(spec, False, True)
                    self.assertIn(
                        "Inter-robot closures: " + ("on" if value == "true" else "off"),
                        output.getvalue(),
                    )

    def test_legacy_reset_preserves_inherited_setting(self):
        key = "SWARMDECK_INTER_ROBOT_CLOSURES"
        with patch.dict(os.environ, {key: "true"}):
            spec = launch.build_spec(launch.parser().parse_args(["--drift"]), "test")
            self.assertIsNone(spec.pop("inter_robot_closures"))
            self.assertEqual(launch.process_environment(spec)[key], "true")
            spec["inter_robot_closures"] = "false"
            with self.assertRaises(ValueError):
                launch.process_environment(spec)
