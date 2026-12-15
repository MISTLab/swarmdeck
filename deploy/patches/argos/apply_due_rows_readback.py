"""Read back only the atlas rows rendered this tick in the pinned ARGoS camera pool.

The pool packs every camera's tile into one atlas page per pixel format and,
on any tick where one tile is due, read the WHOLE page back from the GPU. The
float page holds every lidar face and every camera's depth, so a tick on which
only a camera renders (two in every twenty with six robots) read back every
robot's lidar faces with it: 67 MB instead of the 8 MB of the cameras' shelf.
The rows land at the same offsets of the same buffer, so what each sensor
receives is unchanged. Filament's ``readPixels`` takes a bottom-left ``yoffset``
while atlas tiles are packed top-down, so ``ReadPixelsY(psPage->Height)``
converts the due span ``[First, First + Count)`` into ``readPixels`` coordinates.

Measured, six robots in SubT, cameras on (2026-11-14): real-time factor 0.55
before, 0.85 after; scans and odometry at 10.00 Hz in both.
"""

import argparse
from pathlib import Path
import shutil

from apply_parked_lidar import patch_source

PATCHES = {
    "render_core/pr_camera_pool.cpp": [
        (
            '#include "pr_camera_pool.h"',
            '#include "pr_camera_pool.h"\n#include "swarmdeck_page_rows.h"',
        ),
        (
            """         bool bDue = false;
         for(const STile& sTile : psPage->Tiles) {
            if(m_mapCameras.at(sTile.CameraHandle).Due) {
               bDue = true;
               break;
            }
         }
         if(!bDue) {
            continue;
         }
""",
            """         SwarmDeckPageRows cSwarmDeckDueRows;
         for(const STile& sTile : psPage->Tiles) {
            if(m_mapCameras.at(sTile.CameraHandle).Due) {
               cSwarmDeckDueRows.Include(sTile.Y, sTile.Height);
            }
         }
         if(!cSwarmDeckDueRows.Any()) {
            continue;
         }
         const size_t unSwarmDeckRowBytes =
            psPage->Buffer.size() / psPage->Height;
""",
        ),
        (
            "            psPage->Buffer.data(), psPage->Buffer.size(),\n",
            "            psPage->Buffer.data() +\n"
            "               cSwarmDeckDueRows.First() * unSwarmDeckRowBytes,\n"
            "            cSwarmDeckDueRows.Count() * unSwarmDeckRowBytes,\n",
        ),
        (
            "         cRenderer.readPixels(psPage->Target, 0, 0,\n"
            "                              psPage->Width, psPage->Height,\n",
            "         cRenderer.readPixels(psPage->Target, 0, cSwarmDeckDueRows.ReadPixelsY(psPage->Height),\n"
            "                              psPage->Width, cSwarmDeckDueRows.Count(),\n",
        ),
    ],
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("argos_source", type=Path)
    args = parser.parse_args()
    root = args.argos_source / "src/plugins/simulator/photorealism"
    # Validate every upstream anchor before modifying any source file.
    patched = {
        root / name: patch_source((root / name).read_text(), replacements)
        for name, replacements in PATCHES.items()
    }
    for path, source in patched.items():
        path.write_text(source)
    helper = Path(__file__).with_name("swarmdeck_page_rows.h")
    shutil.copyfile(helper, root / "render_core" / helper.name)


if __name__ == "__main__":
    main()
