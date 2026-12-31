import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import ideas_session as trial


class Sessions(unittest.TestCase):
    def test_matrix(self):
        seen = set()
        seeds = set()
        with (
            tempfile.TemporaryDirectory() as tmp,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            for i in range(1, 7):
                for count in range(1, 7):
                    out = Path(tmp) / f"{i}-{count}"
                    cfg = trial.build(out, i, count)
                    seeds.add(cfg["seed"])
                    xml = ET.parse(out / "session.argos")
                    self.assertEqual(
                        [r.get("id") for r in xml.findall(".//bunker")],
                        list(cfg["map"]["start_poses"]),
                    )
                    props = xml.findall(".//prop")
                    targets = [
                        p for p in props if p.get("model", "").startswith("props/")
                    ]
                    self.assertEqual(len(targets), 10)
                    for p in targets:
                        self.assertTrue((out / p.get("model")).is_file())
                    seen.add((out / "indoor_collision.bin").read_bytes())
                    for p in out.glob("*.gltf"):
                        buf = json.loads(p.read_text())["buffers"][0]
                        self.assertEqual(
                            (out / buf["uri"]).stat().st_size, buf["byteLength"]
                        )
            self.assertEqual(len(seen), 6)
            self.assertEqual(len(seeds), 1)

    def test_launch_regeneration(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            out = Path(tmp) / "trial"
            trial.build(out, 3, width=25, depth=26)
            copy = Path(tmp) / "indoor.gltf"
            subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).with_name("make_argos_world.py")),
                    "--ideas-config",
                    str(out / "session.yaml"),
                    "-o",
                    str(copy),
                ],
                check=True,
                capture_output=True,
            )
            for p in out.glob("indoor*"):
                self.assertEqual(p.read_bytes(), (copy.parent / p.name).read_bytes())
            with self.assertRaises(FileExistsError):
                trial.build(out, 1)

    def test_layout_versions_and_reproducibility(self):
        self.assertNotEqual(
            trial.geo.walls(1, 24, 24, 3), trial.geo.walls(1, 24, 24, 4)
        )
        for i in range(1, 7):
            self.assertNotEqual(
                trial.geo.walls(i, 24, 24, 4), trial.geo.walls(i, 24, 24)
            )
        with (
            tempfile.TemporaryDirectory() as tmp,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            for i in range(1, 7):
                a, b = [Path(tmp) / f"{i}-{name}" for name in ("a", "b")]
                cfg = trial.build(a, i, 6, width=26, depth=25, seed=73, furnished=False)
                trial.build(b, i, 6, width=26, depth=25, seed=73, furnished=False)
                self.assertEqual(cfg["map"]["ideas"]["version"], 5)
                for name in (
                    "indoor.bin",
                    "indoor_collision.bin",
                    "routes.json",
                    "session.yaml",
                ):
                    self.assertEqual((a / name).read_bytes(), (b / name).read_bytes())
                self.assertEqual(
                    json.loads((a / "routes.json").read_text())["furniture"], []
                )

    def test_limits(self):
        for args in [(7,), (0,), (1, 7), (1, 0), (1, 4, 23), (1, 4, 24, 27)]:
            with self.assertRaises(ValueError):
                trial.build(Path("invalid"), *args)


if __name__ == "__main__":
    unittest.main()
