"""Only synthetic temporary sessions. Exercise failures before publishing results."""

import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from ideas_console import Station


class Storage(unittest.TestCase):
    def prepared(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        station = Station(Path(tmp.name))
        station.handle(
            "/prepare",
            dict(
                participant="P03",
                duration=100,
                robots=4,
                layout=1,
                width=24,
                depth=24,
                seed=42,
            ),
            True,
        )
        return station

    def test_truncated_and_extra_journal(self):
        for corruption in (b"", b"{}\n"):
            station = self.prepared()
            station.handle("/start", {}, True)
            path = station.out / "events.jsonl"
            path.write_bytes(path.read_bytes() + corruption if corruption else b"")
            with self.assertRaises(ValueError):
                station.handle("/stop", {}, True)
            self.assertEqual(station.phase, "error")
            self.assertFalse((station.out / "recording.json").exists())
            with self.assertRaises(ValueError):
                station.handle("/export", {}, True)

    def test_no_overwrite(self):
        for name in ("events.csv", "recording.json"):
            station = self.prepared()
            station.handle("/start", {}, True)
            path = station.out / name
            path.write_bytes(b"existing")
            with self.assertRaises(FileExistsError):
                station.handle("/stop", {}, True)
            self.assertEqual(path.read_bytes(), b"existing")
            self.assertEqual(station.phase, "error")

    def test_configuration_change(self):
        for filename in ("session.yaml", "metadata.json"):
            station = self.prepared()
            (station.out / filename).write_bytes(b"changed")
            with self.assertRaises(ValueError):
                station.handle("/start", {}, True)
            self.assertFalse((station.out / "events.jsonl").exists())

    def test_storage_permission_failure(self):
        station = self.prepared()
        station.handle("/start", {}, True)
        with patch.object(
            os, "rename" if os.name == "nt" else "link", side_effect=PermissionError
        ):
            with self.assertRaises(PermissionError):
                station.handle("/stop", {}, True)
        self.assertEqual(station.phase, "error")
        self.assertFalse((station.out / "recording.json").exists())
