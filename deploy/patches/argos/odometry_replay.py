"""Build and run odometry_replay.cpp against an installed ARGoS."""

from pathlib import Path
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
INSTALLED = Path("/usr/local/lib/argos3")

EXPERIMENT = """<?xml version="1.0" ?>
<argos-configuration>
  <framework>
    <system threads="0" />
    <experiment length="0" ticks_per_second="100" random_seed="{seed}" />
  </framework>
  <controllers />
  <arena size="10, 10, 2" center="0, 0, 1" />
  <physics_engines><pointmass3d id="pm3d" /></physics_engines>
  <media />
</argos-configuration>
"""


def available() -> bool:
    return (
        bool(shutil.which("c++"))
        and (INSTALLED / "libargos3core_simulator.so").exists()
    )


def build(work: Path) -> Path:
    """The replay program, compiled into ``work``."""
    binary = work / "odometry_replay"
    lua = next(Path("/usr/include").glob("lua5.*"), None)
    subprocess.run(
        [
            "c++",
            "-std=c++17",
            "-O2",
            str(HERE / "odometry_replay.cpp"),
            "-I/usr/local/include",
            *([f"-I{lua}"] if lua else []),
            f"-L{INSTALLED}",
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
    return binary


def replay(
    binary: Path, work: Path, track, position_drift=0.0, orientation_drift=0.0, seed=1
):
    """The sensor's readings, one ``[x, y, z, qw, qx, qy, qz]`` a tick, for
    ``track`` (rows of the same form, one a tick at 100 ticks a second)."""
    experiment = work / f"seed{seed}.argos"
    experiment.write_text(EXPERIMENT.format(seed=seed))
    result = subprocess.run(
        [str(binary), str(experiment), repr(position_drift), repr(orientation_drift)],
        input="".join(" ".join(repr(float(v)) for v in row) + "\n" for row in track),
        capture_output=True,
        text=True,
        check=True,
        env={"LD_LIBRARY_PATH": str(INSTALLED)},
    )
    rows = [line.split() for line in result.stdout.splitlines()]
    return [
        [float(v) for v in row]
        for row in rows
        if len(row) == 7 and row[0][0] in "-0123456789"
    ]
