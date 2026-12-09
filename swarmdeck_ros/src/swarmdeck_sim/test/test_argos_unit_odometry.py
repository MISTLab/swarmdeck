"""The pinned ARGoS drift odometry reports the distance driven, at any run length."""

import math
from pathlib import Path
import random
import struct
import subprocess
import sys

import pytest

REPO = Path(__file__).resolve().parents[4]
PATCHES = REPO / "deploy/patches/argos"
SENSOR = "src/plugins/robots/generic/simulator/odometry_default_sensor.cpp"
ARGOS_REF = "90a4c804"
sys.path.insert(0, str(PATCHES))
import odometry_replay  # noqa: E402


def f32(value: float) -> float:
    """``value`` rounded as a float32 physics engine holds it."""
    return struct.unpack("f", struct.pack("f", value))[0]


def float32_drive(ticks: int, seed: int = 1):
    """A body driving 1 cm a tick while its yaw rate changes every 5 s, its
    orientation integrated and normalised in float32 as a physics engine does:
    ``[x, y, z, qw, qx, qy, qz]`` a tick, from the identity pose."""
    rng = random.Random(seed)
    q = [1.0, 0.0, 0.0, 0.0]
    x = y = 0.0
    rate = 0.0
    track = []
    for tick in range(ticks):
        track.append([x, y, 0.0, *q])
        if tick % 500 == 0:
            rate = rng.gauss(0.0, 0.3)
        h = f32(0.5 * 0.01 * rate)
        r = [
            f32(q[0] - f32(h * q[3])),
            f32(q[1] - f32(h * q[2])),
            f32(q[2] + f32(h * q[1])),
            f32(q[3] + f32(h * q[0])),
        ]
        n = f32(math.sqrt(f32(sum(f32(c * c) for c in r))))
        q = [f32(c / n) for c in r]
        yaw = 2.0 * math.atan2(q[3], q[0])
        x, y = x + 0.01 * math.cos(yaw), y + 0.01 * math.sin(yaw)
    return track


def path_length(rows) -> float:
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(rows, rows[1:]))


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
    assert (
        patched.replace(
            "      m_sReading.Orientation.Normalize(); /* SwarmDeck: unit odometry */\n",
            "",
        )
        == pinned
    )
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
    if not odometry_replay.available():
        pytest.skip("an installed ARGoS and a C++ compiler are required")
    track = float32_drive(100_000)
    reported = odometry_replay.replay(odometry_replay.build(tmp_path), tmp_path, track)
    assert len(reported) == len(track)
    scale = path_length(reported[-10_000:]) / path_length(track[-10_000:])
    assert scale == pytest.approx(1.0, abs=1e-4)
    # and the reading is the truth from the start pose, to a millimetre in 1 km
    assert math.dist(reported[-1][:2], track[-1][:2]) < 1e-3
