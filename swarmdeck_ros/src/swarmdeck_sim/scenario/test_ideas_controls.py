import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree
from unittest.mock import patch

from ideas_console import Station
from make_argos_session import generate_argos_xml


class Controls(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.now = 0
        self.station = Station(Path(directory.name), lambda: self.now)
        self.cfg = dict(
            participant="P01",
            duration=100,
            robots=4,
            layout=1,
            width=24,
            depth=24,
            seed=42,
            count=2,
            model="wooden_block",
            positions=[[-7.45, 0.45], [0, 0]],
            furnished=False,
            mode="known",
            battery=10,
            drain=10,
            fault="robot_1",
            at=5,
            recovery=15,
            points=3,
            finish="all",
        )

    def call(self, path, **data):
        with contextlib.redirect_stdout(io.StringIO()):
            return self.station.handle("/" + path, data, True)

    def test_scene(self):
        self.call("prepare", **self.cfg)
        out = self.station.out
        xml = generate_argos_xml(out / "session.yaml")
        self.assertEqual(xml, (out / "session.argos").read_text())
        props = [
            p
            for p in ElementTree.fromstring(xml).findall(".//prop")
            if p.get("model", "").startswith("props/")
        ]
        self.assertEqual(
            [p.get("model") for p in props], ["props/wooden_block.glb"] * 2
        )
        self.assertEqual([p.get("position") for p in props], ["-7.45,0.45,0", "0,0,0"])
        self.call("start")
        self.call("stop")
        self.call(
            "prepare",
            **dict(self.cfg, furnished=True, count=0, positions=None, finish="timer"),
        )
        for name in ("indoor.bin", "indoor_collision.bin"):
            self.assertNotEqual(
                (out / name).read_bytes(), (self.station.out / name).read_bytes()
            )
        self.assertNotIn("props/", (self.station.out / "session.argos").read_text())

    def test_schedule_and_score(self):
        self.call("prepare", **self.cfg)
        self.call("start")
        status = lambda: self.station.handle("/status", {}, False)
        self.assertFalse(
            {"settings", "objects", "participant", "confirmed"} & status().keys()
        )
        self.assertEqual(status()["mode"], "known")
        self.now = 5
        self.assertEqual(status()["fault"], "robot_1")
        self.now = 15
        self.assertIsNone(status()["fault"])
        self.assertEqual(status()["charge"], 7.5)
        self.now = 60
        self.assertEqual(status()["charge"], 0)
        with self.assertRaises(PermissionError):
            self.station.handle("/confirm", {"index": 0}, False)
        self.call("confirm", index=0)
        with self.assertRaises(ValueError):
            self.call("confirm", index=0)
        self.call("confirm", index=1)
        self.assertEqual(status()["scoreboard"], {"confirmed": 2, "score": 6})
        log = json.loads(self.call("export")["body"])
        self.assertEqual(
            [e["kind"] for e in log["events"]],
            [
                "start",
                "fault_start",
                "fault_end",
                "battery_empty",
                "experimenter_confirmed",
                "experimenter_confirmed",
                "stop",
            ],
        )
        self.assertEqual(log["events"][-1]["data"], "all_confirmed")

    def test_validation(self):
        for bad in [
            dict(positions=[[0, 0], [0, 1]]),
            dict(positions=[[0, 0], [13, 0]]),
            dict(positions=[[-9, 0], [0, 0]]),
            dict(positions=[[0, 0], [0, 1.8]]),
            dict(eye=True),
            dict(fault="robot_4"),
            dict(recovery=3),
            dict(battery=101),
            dict(drain=-1),
            dict(points=-1),
            dict(finish="unknown"),
            dict(mode="auto"),
            dict(model="../x"),
            dict(count=11),
        ]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.call("prepare", **dict(self.cfg, **bad))
        self.assertEqual(self.station.phase, "idle")

    @patch("ideas_console.sample")
    def test_clock_choice(self, sample):
        self.station.eye_host = "test"
        sample.side_effect = [
            dict(
                remote_minus_local_ns=v,
                remote_minus_local_min_ns=v - 2,
                remote_minus_local_max_ns=v + 2,
            )
            for v in (10, 16)
        ]
        for toggle in (False, True):
            self.call("prepare", **dict(self.cfg, eye=toggle))
            self.call("start")
            self.call("stop")
            self.assertEqual("smart_eye" in self.station.meta, toggle)
            self.assertEqual(sample.call_count, 2 if toggle else 0)
            self.assertEqual("smart_eye_end" in self.station.meta, toggle)
        self.assertEqual(self.station.meta["smart_eye_offset_change_ns"], 6)
        self.assertEqual(
            self.station.meta["smart_eye_offset_change_bounds_ns"], [2, 10]
        )
        self.assertTrue(all(call.args == ("test",) for call in sample.call_args_list))

    @patch(
        "ideas_console.sample",
        side_effect=[{"remote_minus_local_ns": 10}, TimeoutError()],
    )
    def test_eye_outage_retains_trial(self, sample):
        self.station.eye_host = "test"
        self.call("prepare", **dict(self.cfg, eye=True))
        self.call("start")
        self.call("stop")
        saved = json.loads(self.call("export")["body"])
        self.assertEqual(saved["smart_eye_end"], {"available": False})
        self.assertNotIn("smart_eye_offset_change_ns", saved)


if __name__ == "__main__":
    unittest.main()
