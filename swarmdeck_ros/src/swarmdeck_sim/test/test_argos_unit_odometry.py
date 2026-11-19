"""The pinned ARGoS drift odometry reports the distance driven, at any run length."""

from pathlib import Path
import shutil
import subprocess
import sys

import pytest

REPO = Path(__file__).resolve().parents[4]
PATCHES = REPO / "deploy/patches/argos"
SENSOR = "src/plugins/robots/generic/simulator/odometry_default_sensor.cpp"
ARGOS_REF = "90a4c804"
INSTALLED = Path("/usr/local/lib/argos3")

EMPTY_EXPERIMENT = """<?xml version="1.0" ?>
<argos-configuration>
  <framework>
    <system threads="0" />
    <experiment length="0" ticks_per_second="100" random_seed="1" />
  </framework>
  <controllers />
  <arena size="10, 10, 2" center="0, 0, 1" />
  <physics_engines><pointmass3d id="pm3d" /></physics_engines>
  <media />
</argos-configuration>
"""


def test_unit_odometry_patch_is_idempotent_and_rejects_upstream_drift(tmp_path):
    upstream = REPO.parent / "argos3"
    if not upstream.exists():
        pytest.skip("the pinned sibling ARGoS sources are required")
    sensor = tmp_path / "argos3" / SENSOR
    sensor.parent.mkdir(parents=True)
    # Read the pinned file, not a sibling checkout's uncommitted changes.
    pinned = subprocess.check_output(
        ["git", "-C", str(upstream), "show", f"{ARGOS_REF}:{SENSOR}"], text=True
    )
    sensor.write_text(pinned)
    command = [
        sys.executable,
        str(PATCHES / "apply_unit_odometry.py"),
        str(tmp_path / "argos3"),
    ]
    subprocess.run(command, check=True, capture_output=True, text=True)
    patched = sensor.read_text()
    assert patched.count("m_sReading.Orientation.Normalize();") == 1
    assert patched.replace(
        "      m_sReading.Orientation.Normalize(); /* SwarmDeck: unit odometry */\n", ""
    ) == pinned
    subprocess.run(command, check=True, capture_output=True, text=True)
    assert sensor.read_text() == patched
    # A sensor that composes its orientation differently must fail the build
    # rather than keep the growing scale unnoticed.
    sensor.write_text(pinned.replace("* cRelOrientation;", "* cRelative;"))
    rejected = subprocess.run(command, capture_output=True, text=True)
    assert rejected.returncode != 0
    assert "insertion anchor" in rejected.stderr


def test_installed_drift_odometry_reports_the_distance_driven(tmp_path):
    """Against the ARGoS installed in the simulator's build image: 1000 s at
    100 ticks a second with float32 quaternions and no drift configured. The
    unpatched sensor reports 1.0096 of the last 100 m."""
    compiler = shutil.which("c++")
    if compiler is None or not (INSTALLED / "libargos3core_simulator.so").exists():
        pytest.skip("an installed ARGoS and a C++ compiler are required")
    lua = next(Path("/usr/include").glob("lua5.*"), None)
    binary = tmp_path / "test_unit_odometry"
    subprocess.run(
        [
            compiler,
            "-std=c++17",
            "-O2",
            str(PATCHES / "test_unit_odometry.cpp"),
            "-I/usr/local/include",
            *([f"-I{lua}"] if lua else []),
            f"-L{INSTALLED}",
            f"-Wl,-rpath,{INSTALLED}",
            # The empty experiment's physics engine is a plugin nothing references.
            "-Wl,--no-as-needed",
            "-largos3core_simulator",
            "-largos3plugin_simulator_genericrobot",
            "-largos3plugin_simulator_pointmass3d",
            "-o",
            str(binary),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    experiment = tmp_path / "empty.argos"
    experiment.write_text(EMPTY_EXPERIMENT)
    result = subprocess.run(
        [str(binary), str(experiment)],
        capture_output=True,
        text=True,
        env={"LD_LIBRARY_PATH": str(INSTALLED)},
    )
    assert result.returncode == 0, result.stdout.replace("\x1b[0m", "").strip()[-80:]
