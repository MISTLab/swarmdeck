"""The camera pool reads back only the atlas rows rendered this tick."""

from pathlib import Path
import shutil
import subprocess
import sys

import pytest

REPO = Path(__file__).resolve().parents[4]
PATCHES = REPO / "deploy/patches/argos"
# deploy/docker/Dockerfile.argos: ARGOS_REF.
ARGOS_REF = "90a4c804"


def test_a_camera_frame_reads_back_its_own_shelf_not_every_lidar_face(tmp_path):
    compiler = shutil.which("c++")
    if compiler is None:
        pytest.skip("a C++ compiler is required for the native readback regression")
    source = tmp_path / "rows.cpp"
    source.write_text(r"""
#include "swarmdeck_page_rows.h"
#include <cassert>

int main() {
    // Six robots' float page, 2048 wide: six shelves of four 512x301 lidar
    // faces (rows 0..1806), then one shelf of six 320x240 depth tiles.
    SwarmDeckPageRows none;
    assert(!none.Any());

    SwarmDeckPageRows camera;        // one camera's depth frame is due
    camera.Include(1806, 240);
    assert(camera.Any() && camera.First() == 1806 && camera.Count() == 240);
    assert(camera.ReadPixelsY(2046) == 0);

    SwarmDeckPageRows lidars;        // every lidar face is due, no camera
    for(unsigned shelf = 0; shelf < 6; ++shelf) {
        for(unsigned face = 0; face < 4; ++face) lidars.Include(shelf * 301, 301);
    }
    assert(lidars.First() == 0 && lidars.Count() == 1806);
    assert(lidars.ReadPixelsY(2046) == 240);

    SwarmDeckPageRows both;          // a camera on a lidar tick: the span of both
    both.Include(1806, 240);
    both.Include(301, 301);
    assert(both.First() == 301 && both.Count() == 2046 - 301);
    assert(both.ReadPixelsY(2046) == 0);

    SwarmDeckPageRows middle;        // one middle shelf only
    middle.Include(301, 301);
    assert(middle.First() == 301 && middle.Count() == 301);
    assert(middle.ReadPixelsY(2046) == 2046 - 602);

    SwarmDeckPageRows top;           // a tile at row 0 is not "no rows"
    top.Include(0, 240);
    top.Include(602, 301);
    assert(top.First() == 0 && top.Count() == 903);
    assert(top.ReadPixelsY(2046) == 2046 - 903);

    SwarmDeckPageRows full;          // full page matches yoffset=0
    full.Include(0, 2046);
    assert(full.ReadPixelsY(2046) == 0);
}
""")
    binary = tmp_path / "rows"
    subprocess.run(
        [
            compiler,
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I",
            str(PATCHES),
            str(source),
            "-o",
            str(binary),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    subprocess.run([str(binary)], check=True, capture_output=True, text=True)


def test_readback_patch_is_idempotent_and_rejects_upstream_drift(tmp_path):
    argos = REPO.parent / "argos3"
    if not argos.exists():
        pytest.skip("the pinned sibling ARGoS sources are required")
    files = (
        "CMakeLists.txt",
        "render_core/pr_camera_pool.h",
        "render_core/pr_camera_pool.cpp",
        "sensors/photorealistic_lidar_default_sensor.cpp",
    )
    root = tmp_path / "argos3"
    destination = root / "src/plugins/simulator/photorealism"
    for name in files:
        target = destination / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(
            subprocess.check_output(
                [
                    "git",
                    "-C",
                    str(argos),
                    "show",
                    f"{ARGOS_REF}:src/plugins/simulator/photorealism/{name}",
                ],
                text=True,
            )
        )
    # As the Dockerfile: the parked-lidar patch, then this one.
    for script in ("apply_parked_lidar.py", "apply_due_rows_readback.py"):
        subprocess.run(
            [sys.executable, str(PATCHES / script), str(root)],
            check=True,
            capture_output=True,
            text=True,
        )
    command = [sys.executable, str(PATCHES / "apply_due_rows_readback.py"), str(root)]
    patched = {name: (destination / name).read_text() for name in files}
    subprocess.run(command, check=True, capture_output=True, text=True)
    assert patched == {name: (destination / name).read_text() for name in files}
    pool = patched["render_core/pr_camera_pool.cpp"]
    assert "psPage->Width, psPage->Height,\n" not in pool
    assert (
        "readPixels(psPage->Target, 0, cSwarmDeckDueRows.ReadPixelsY(psPage->Height),\n"
        "                              psPage->Width, cSwarmDeckDueRows.Count(),"
    ) in pool
    assert (destination / "render_core/swarmdeck_page_rows.h").read_bytes() == (
        PATCHES / "swarmdeck_page_rows.h"
    ).read_bytes()
    # A pool whose readback no longer looks like the pinned one must fail
    # before anything is written, not be left half patched.
    for name in files:
        (destination / name).write_text(
            subprocess.check_output(
                [
                    "git",
                    "-C",
                    str(argos),
                    "show",
                    f"{ARGOS_REF}:src/plugins/simulator/photorealism/{name}",
                ],
                text=True,
            ).replace("psPage->Width, psPage->Height,", "psPage->Width, unRows,")
        )
    before = {name: (destination / name).read_bytes() for name in files}
    rejected = subprocess.run(command, capture_output=True, text=True)
    assert rejected.returncode != 0
    assert "insertion anchor" in rejected.stderr
    assert before == {name: (destination / name).read_bytes() for name in files}
