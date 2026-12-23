"""RTSP snapshot commands must report missing ffmpeg cleanly."""

import os
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize("command", ["snap", "snapshot"])
def test_snapshot_command_reports_missing_ffmpeg_cleanly(command, tmp_path):
    script = Path(__file__).resolve().parents[2] / "scripts" / "robot_tool.py"
    output = tmp_path / "snapshot.jpg"
    empty_path = tmp_path / "empty-bin"
    empty_path.mkdir()
    env = dict(os.environ, PATH=str(empty_path))
    result = subprocess.run(
        [sys.executable, str(script), command, "robot_0", "--save", str(output)],
        capture_output=True,
        text=True,
        timeout=10,
        check=False,
        env=env,
    )
    assert result.returncode == 1
    assert "ffmpeg is not installed" in result.stderr
    assert "Traceback" not in result.stdout + result.stderr
    assert not output.exists()


@pytest.mark.parametrize("command", ["snap", "snapshot"])
def test_snapshot_help_marks_save_as_ignored_compatibility_option(command):
    script = Path(__file__).resolve().parents[2] / "scripts" / "robot_tool.py"
    result = subprocess.run(
        [sys.executable, str(script), command, "--help"],
        capture_output=True,
        text=True,
        timeout=10,
        check=False,
    )
    assert result.returncode == 0
    help_text = " ".join(result.stdout.split())
    assert "--save SAVE" in help_text
    assert "Optional output JPEG file path" in help_text
