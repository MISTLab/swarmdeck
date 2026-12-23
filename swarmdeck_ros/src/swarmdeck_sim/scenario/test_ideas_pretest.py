import contextlib
import csv
import io
from itertools import combinations
import json
from pathlib import Path
import tempfile
import unittest

from ideas_console import Station
from ideas_review import read_export


class Pretest(unittest.TestCase):
    def test_six_accelerated_sessions(self):
        with tempfile.TemporaryDirectory() as directory:
            now = 0
            station = Station(Path(directory), lambda: now)
            geometries, ids, lengths = set(), set(), []
            for layout in range(1, 7):
                with contextlib.redirect_stdout(io.StringIO()):
                    station.prepare(
                        dict(
                            layout=layout,
                            robots=4,
                            width=24,
                            depth=24,
                            seed=20260801,
                            duration=900,
                            participant="synthetic",
                            battery=90,
                            drain=6,
                            fault="robot_2",
                            at=60,
                            recovery=120,
                        )
                    )
                station.handle("/start", {}, True)
                for i in range(90):
                    now += 10 if i else 0
                    data = dict(before=[f"robot_{i%4}"], after=[f"robot_{(i+1)%4}"])
                    event = dict(
                        kind="robot_switch",
                        seq=i,
                        data=data,
                        ms=i * 10000,
                        utc=i * 10000,
                    )
                    station.handle("/event", event, False)
                    station.handle("/event", event, False)
                now += 10
                station.expire()
                trial = read_export(
                    json.loads((station.out / "recording.json").read_bytes())
                )
                self.assertEqual(trial["events"][-1]["ms"], 900000)
                self.assertEqual(trial["events"][-1]["data"], "timeout")
                with (station.out / "events.csv").open(
                    encoding="utf-8-sig", newline=""
                ) as stream:
                    self.assertEqual(
                        sum(int(e["switch"]) for e in csv.DictReader(stream)), 90
                    )
                geometry = trial["geometry"]
                self.assertEqual(len(geometry["approach_m"]), 10)
                # Compare occupied interior cells, excluding the common shell.
                occupied = frozenset(
                    (i, j)
                    for x, y, a, b in geometry["walls"][4:]
                    for i in range(round(x * 10), round(a * 10) + 1)
                    for j in range(round(y * 10), round(b * 10) + 1)
                )
                geometries.add(occupied)
                lengths.append(geometry["total_m"])
                ids.add(trial["id"])
            self.assertEqual(len(geometries), 6)
            for a, b in combinations(geometries, 2):
                self.assertLess(len(a & b) / len(a | b), 0.25)
            self.assertEqual(len(ids), 6)
            print("Static four-robot approach sums in metres", lengths)

    def test_corruption(self):
        with self.assertRaises(ValueError):
            read_export({"body": "{}", "sha256": "bad"})


if __name__ == "__main__":
    unittest.main()
