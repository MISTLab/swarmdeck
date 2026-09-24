"""Read-side map products and transport rendering.

These functions deliberately accept a ``MapService`` collaborator instead of
owning map state.  They take the service's short state lock only while copying
mutable accumulators; PNG/JSON compression happens after the lock is released.
"""

from __future__ import annotations

import base64
import io
import zlib
from typing import Any

import numpy as np

from .grid_meta import GridMeta

UNKNOWN = -1

UNKNOWN_RGB = (214, 218, 224)
FREE_RGB = (255, 255, 255)
OCCUPIED_RGB = (52, 58, 68)


def network_robot_ids(service: Any) -> list[str]:
    with service._state_lock:
        return list(service._network_grids)


def _network_payload(
    robot_id: str,
    meta: GridMeta,
    display: np.ndarray,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    seq: int,
) -> dict[str, Any]:
    sub = np.ascontiguousarray(display[y0:y1, x0:x1])
    return {
        "type": "network_patch",
        "robot_id": robot_id,
        "seq": seq,
        "resolution": meta.resolution,
        "origin": {"x": meta.origin_x, "y": meta.origin_y},
        "width": meta.width,
        "height": meta.height,
        "x0": x0,
        "y0": y0,
        "w": x1 - x0,
        "h": y1 - y0,
        "data": base64.b64encode(zlib.compress(sub.tobytes(), 1)).decode(),
    }


def take_network_patch(service: Any, robot_id: str) -> dict[str, Any] | None:
    """Return the changed top-down heatmap rectangle for one robot."""
    with service._state_lock:
        acc = service._network_grids.get(robot_id)
        if acc is None:
            return None
        revision = acc.revision
        if (
            service._network_sent_revision.get(robot_id) == revision
            and robot_id in service._network_prev
        ):
            return None
        # Accumulators use ordinary Cartesian row order (low y first); browser
        # canvases are top-down, so patches are flipped here.
        display = np.flipud(acc.quality_grid())
        previous = service._network_prev.get(robot_id)
        if previous is None or previous.shape != display.shape:
            y0, x0 = 0, 0
            y1, x1 = display.shape
        else:
            changed = display != previous
            if not changed.any():
                service._network_sent_revision[robot_id] = revision
                return None
            ys, xs = np.where(changed)
            y0, y1 = int(ys.min()), int(ys.max()) + 1
            x0, x1 = int(xs.min()), int(xs.max()) + 1
        service._network_prev[robot_id] = display.copy()
        service._network_sent_revision[robot_id] = revision
        seq = service._network_seq.get(robot_id, 0) + 1
        service._network_seq[robot_id] = seq
        meta = GridMeta(
            acc.meta.resolution,
            acc.meta.width,
            acc.meta.height,
            acc.meta.origin_x,
            acc.meta.origin_y,
        )
    return _network_payload(robot_id, meta, display, x0, y0, x1, y1, seq)


def network_snapshot(service: Any, robot_id: str) -> dict[str, Any] | None:
    """Return a full heatmap without disturbing websocket dirty tracking."""
    with service._state_lock:
        acc = service._network_grids.get(robot_id)
        if acc is None:
            return None
        display = np.flipud(acc.quality_grid())
        height, width = display.shape
        meta = GridMeta(
            acc.meta.resolution,
            acc.meta.width,
            acc.meta.height,
            acc.meta.origin_x,
            acc.meta.origin_y,
        )
        seq = service._network_seq.get(robot_id, 0)
    return _network_payload(robot_id, meta, display, 0, 0, width, height, seq)


def grid_png(meta: GridMeta, cells: np.ndarray) -> bytes:
    """Render one occupancy grid in the frontend's top-down orientation."""
    from PIL import Image

    # A three-colour palette image: it decodes to the same RGB pixels as an
    # RGB image, at a third of the pixel bytes, and encodes in milliseconds
    # where optimize=True over RGB took most of a second for a large map.
    index = np.zeros((meta.height, meta.width), dtype=np.uint8)
    index[cells == 0] = 1
    index[cells >= 50] = 2
    image = Image.fromarray(np.ascontiguousarray(np.flipud(index)), mode="P")
    image.putpalette([*UNKNOWN_RGB, *FREE_RGB, *OCCUPIED_RGB])
    buf = io.BytesIO()
    image.save(buf, format="PNG", compress_level=6)
    return buf.getvalue()
