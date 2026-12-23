"""Checks for the editable experimenter map, asset identity and saved geometry."""

import contextlib
import io
import json
import tempfile
import unittest
from itertools import combinations
from math import dist
from pathlib import Path
from xml.etree import ElementTree

import yaml

from ideas_console import Station, scenario_plan
from ideas_mission import Mission
from ideas_routes import GRID, ROBOT_RADIUS, assess
from ideas_session import geo, plan


def xy(point):
    return [point["x"], point["y"]]


class Placement(unittest.TestCase):
    def test_grouped_starts_by_clear_path_for_all_layouts_and_fleets(self):
        for layout in range(1, 7):
            for robots in range(1, 7):
                with self.subTest(layout=layout, robots=robots):
                    cfg, report = plan(layout, robots, spawn="grouped")
                    starts = report["starts"]
                    self.assertEqual(len(starts), robots)
                    self.assertEqual(starts[0], geo.PLAN_STARTS[layout - 1][0])
                    for a, b in combinations(starts, 2):
                        self.assertGreaterEqual(dist(a, b), 2 * ROBOT_RADIUS)
                    grid = assess(cfg, return_grid=True, from_first=True)
                    walks = [grid[round(x / GRID), round(y / GRID)] for x, y in starts]
                    self.assertEqual(walks, sorted(walks))
                    self.assertLessEqual(max(walks) * GRID, 3)
                    self.assertEqual(len(report["approach_m"]), 10)

    def test_start_ids_do_not_depend_on_yaml_order(self):
        cfg, report = plan(2, 6)
        poses = cfg["map"]["start_poses"]
        cfg["map"]["start_poses"] = dict(reversed(list(poses.items())))
        self.assertEqual(assess(cfg), report)
        del cfg["map"]["start_poses"]["robot_3"]
        with self.assertRaisesRegex(ValueError, "one start pose"):
            assess(cfg)

    def test_swapping_positions_keeps_package_and_robot_values_with_ids(self):
        request = dict(
            participant="qa",
            duration=60,
            layout=1,
            seed=77,
            width=24,
            depth=24,
            robots=4,
            count=2,
            spawn="grouped",
            mission=dict(
                packages=[
                    dict(decoy=False, value_cents=1234),
                    dict(decoy=True, value_cents=0),
                ],
                robot_values_cents=[101, 202, 303, 404],
                radius_m=0.2,
                exit_zone=None,
            ),
        )
        original, report = scenario_plan(request)
        targets = original["map"]["ideas"]["objects"]
        request["moves"] = {
            "target_1": xy(targets[0]),
            "target_0": xy(targets[1]),
            "robot_3": list(report["starts"][0]),
            "robot_0": list(report["starts"][3]),
        }
        cfg, preview = scenario_plan(request)
        self.assertEqual(preview["starts"][0], report["starts"][3])
        self.assertEqual(preview["starts"][3], report["starts"][0])
        objects = cfg["map"]["ideas"]["objects"]
        for i, obj in enumerate(objects):
            self.assertEqual(xy(obj), xy(targets[1 - i]))
            self.assertEqual(obj["yaw"], targets[i]["yaw"])
            self.assertEqual(obj["model"], targets[i]["model"])

        with (
            tempfile.TemporaryDirectory() as tmp,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            station = Station(Path(tmp))
            station.prepare(request)
            saved = yaml.safe_load((station.out / "session.yaml").read_text())
            self.assertEqual(saved, cfg)
            self.assertNotIn("mission", saved)
            metadata = json.loads((station.out / "metadata.json").read_text())
            self.assertEqual(metadata["mission"], request["mission"])
            self.assertEqual(metadata["geometry"], json.loads(json.dumps(preview)))
            xml = ElementTree.parse(station.out / "session.argos")
            for i, (x, y) in enumerate(preview["starts"]):
                body = xml.find(f".//bunker[@id='robot_{i}']/body")
                self.assertEqual(
                    list(map(float, body.get("position").split(",")[:2])), [x, y]
                )
            props = [
                p
                for p in xml.findall(".//prop")
                if p.get("model", "").startswith("props/")
            ]
            self.assertEqual(
                [list(map(float, p.get("position").split(",")[:2])) for p in props],
                list(map(xy, objects)),
            )
            mission = Mission(metadata["mission"], saved)
            events = mission.observe(
                1, {"robot_3": xy(targets[0]), "robot_0": xy(targets[1])}
            )
            self.assertEqual(
                [
                    (e["index"], e["robot"], e["decoy"], e["value_cents"])
                    for e in events
                ],
                [(0, "robot_0", False, 1234), (1, "robot_3", True, 0)],
            )

    def test_manual_positions_match_render_precision_and_rejected_edits_leave_input_unchanged(
        self,
    ):
        positions = [[0.123456, 0.123454]]
        settings = dict(count=1, positions=positions, furnished=False)
        cfg, report = plan(1, **settings)
        self.assertEqual(xy(cfg["map"]["ideas"]["objects"][0]), [0.1235, 0.1235])
        for edits in (
            {"target_0": [-9, 0]},
            {"robot_0": [0, 0]},
            {"robot_1": [-9, 0]},
            {"target_0": [float("nan"), 0]},
            {"target_0": [10**330, 0]},
            {"robot_2": [0, None]},
        ):
            with self.subTest(edits=edits), self.assertRaises(ValueError):
                plan(1, **settings, moves=edits)
        self.assertEqual(positions, [[0.123456, 0.123454]])
        self.assertEqual(plan(1, **settings), (cfg, report))

    def test_invalid_package_and_costs_create_no_scenario(self):
        request = dict(
            participant="qa",
            duration=60,
            layout=1,
            robots=1,
            width=24,
            depth=24,
            seed=0,
            count=1,
            furnished=False,
        )
        settings = dict(
            radius_m=1,
            packages=[dict(decoy=False, value_cents=1)],
            robot_values_cents=[100],
            exit_zone=None,
        )
        with tempfile.TemporaryDirectory() as tmp:
            station = Station(Path(tmp))
            for invalid in (
                dict(packages=[dict(decoy=True, value_cents=5)]),
                dict(packages=[dict(decoy=False, value_cents=1.5)]),
                dict(robot_values_cents=[-1]),
                dict(robot_values_cents=[2**49]),
                dict(robot_values_cents=[True]),
                dict(robot_values_cents=[]),
            ):
                with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                    station.prepare(dict(request, mission={**settings, **invalid}))
            self.assertFalse(list(Path(tmp).iterdir()))


if __name__ == "__main__":
    unittest.main()
