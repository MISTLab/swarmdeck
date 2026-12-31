"""Local-only checks for the experimenter preview, pairing and package trial."""

import contextlib
import http.client
import io
import json
import tempfile
import threading
import unittest
from unittest.mock import Mock
from pathlib import Path
from xml.etree import ElementTree

import yaml

from ideas_console import server
from ideas_session import plan


class Console(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        self.dashboard = "http://localhost:5273"
        self.srv = server(self.directory, self.dashboard)
        self.addCleanup(self.srv.server_close)
        self.thread = threading.Thread(target=self.srv.serve_forever, args=(0.01,))
        self.thread.start()
        self.addCleanup(self.thread.join)
        self.addCleanup(self.srv.shutdown)
        self.cfg = dict(
            participant="demo",
            duration=120,
            robots=4,
            layout=1,
            width=24,
            depth=24,
            seed=20260801,
            furnished=False,
            count=2,
        )

    def post(self, path, data=None, operator=None, expected=200):
        header = {
            "Origin": self.dashboard if operator else "http://" + self.srv.host,
            "Authorization": "Bearer " + (operator or self.srv.station.key),
        }
        conn = http.client.HTTPConnection(self.srv.host, timeout=10)
        with contextlib.closing(conn), contextlib.redirect_stdout(io.StringIO()):
            conn.request("POST", "/" + path, json.dumps(data or {}), header)
            response = conn.getresponse()
            self.assertEqual(response.status, expected)
            return json.loads(response.read())

    def test_admin_reopen_and_operator_rotation(self):
        self.srv.pairing_port = 45443
        self.assertNotIn("operator", self.post("status"))
        canceled = self.post("prepare", self.cfg)
        self.post("cancel")
        self.assertNotIn("operator", self.post("status"))
        self.post("status", operator=canceled["operator"], expected=403)
        self.post("prepare", dict(self.cfg, robots=0), expected=400)
        self.assertNotIn("operator", self.post("status"))
        prepared = self.post("prepare", self.cfg)
        token = prepared["operator"]
        self.assertNotEqual(token, canceled["operator"])
        self.assertEqual(len(token), 43)
        self.post("preview", self.cfg, operator=token, expected=403)
        self.post("preview", self.cfg, expected=400)
        for phase in ("ready", "running"):
            if phase == "running":
                self.post("start")
            status = self.post("status")
            self.assertEqual(status["phase"], phase)
            self.assertEqual(status["operator"], token)
            self.assertEqual(status["pairing_port"], self.srv.pairing_port)
            self.assertEqual(status["dashboard"], self.dashboard + "/?ideas=1")
            self.assertEqual(status["scenario"], prepared["scenario"])
            dashboard = self.post("status", operator=token)
            self.assertEqual(dashboard["event_count"], 0)
            self.assertFalse(
                {"operator", "dashboard", "pairing_port", "setup", "scenario"}
                & dashboard.keys()
            )
        self.post("stop")
        self.assertNotIn("operator", self.post("status"))
        self.assertNotIn(token, self.post("export")["body"])
        self.assertNotIn(self.srv.station.key, self.post("export")["body"])

    def test_map_edits_match_session_and_argos(self):
        original = self.post("preview", self.cfg)
        updated = dict(self.cfg, moves={"robot_0": [-8, 0], "target_1": [0, 0]})
        preview = self.post("preview", updated)
        self.assertEqual(preview["geometry"]["starts"][0], [-8, 0])
        self.assertEqual(preview["objects"][0], original["objects"][0])
        self.assertEqual(
            preview["objects"][1],
            dict(original["objects"][1], x=0, y=0),
        )
        self.assertFalse(list(self.directory.iterdir()))
        path = Path(self.post("prepare", updated)["scenario"])
        cfg = yaml.safe_load(path.read_text())
        self.assertEqual(cfg["map"]["ideas"]["objects"], preview["objects"])
        self.assertEqual(cfg["map"]["start_poses"]["robot_0"]["x"], -8)
        self.assertEqual(
            json.loads(path.with_name("routes.json").read_text()), preview["geometry"]
        )
        xml = ElementTree.parse(path.with_name("session.argos"))
        pose = xml.find(".//bunker[@id='robot_0']/body").get("position")
        self.assertEqual(list(map(float, pose.split(",")[:2])), [-8, 0])
        targets = [
            p for p in xml.findall(".//prop") if p.get("model", "").startswith("props/")
        ]
        self.assertEqual(targets[1].get("position"), "0,0,0")

    def test_seeded_starts_reproduce_and_invalid_edits_are_rejected(self):
        for layout in range(1, 7):
            cfg, preview = plan(layout, robots=6, spawn="seeded")
            self.assertEqual(preview, plan(layout, robots=6, spawn="seeded")[1])
            self.assertEqual(len(cfg["map"]["start_poses"]), 6)
        for moves in (
            {"robot_4": [0, 0]},
            {"target_2": [0, 0]},
            {"robot_0": [0, 9]},
            {"robot_0": [0, 12]},
            {"robot_0": [0, 30]},
            {"robot_0": [True, 0]},
            {"target_0": [9, 0]},
            {"target_0": [1, 0], "target_1": [0, 0]},
        ):
            with self.subTest(moves=moves):
                self.post("preview", dict(self.cfg, moves=moves), expected=400)
        self.assertFalse(list(self.directory.iterdir()))

    def test_medical_settings_stay_private_and_confirmation_is_blocked(self):
        settings = dict(
            packages=[
                dict(decoy=False, value_cents=125),
                dict(decoy=True, value_cents=0),
            ],
            robot_values_cents=[100, 250, 300, 400],
            radius_m=0.7,
            exit_zone=[-10, -1, -8, 1],
        )
        invalid = dict(settings, radius_m=0)
        self.post("prepare", dict(self.cfg, mission=invalid), expected=400)
        self.assertFalse(list(self.directory.iterdir()))
        prepared = self.post("prepare", dict(self.cfg, mission=settings))
        self.assertEqual(self.post("status")["mission_settings"], settings)
        # A console without an authenticated simulator cannot collect packages.
        self.post("start", expected=400)
        runtime = self.srv.station.runtime = Mock()
        runtime.state.return_value = dict(ready=True, busy=False, detail="test")
        self.post("start")
        runtime.begin.assert_called_once_with(self.srv.station)
        self.post("confirm", dict(index=0), expected=400)
        public = self.post("status", operator=prepared["operator"])
        self.assertNotIn("mission_settings", public)
        self.assertNotIn("locations", public["mission"])
        self.assertEqual(public["mission"]["found"], 0)
        self.post("stop")
        result = json.loads(self.post("export")["body"])
        self.assertEqual(result["mission"], settings)
        self.assertIsNone(result["mission_result"]["loss_cents"])


if __name__ == "__main__":
    unittest.main()
