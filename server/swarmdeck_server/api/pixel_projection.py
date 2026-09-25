"""Ask a robot where a click on its camera view lies on its navigation map.

The backend sends `project_pixel` with a request id and the click as a
normalized point of the video frame; the adapter answers on the same socket
with `pixel_projection`, whose `point` is the ground point in the robot's
navigation frame, or null when it has no valid depth there. The adapter does
the projection because it holds the depth image, the intrinsics and the TF.
"""

from __future__ import annotations

import asyncio
import math
from typing import Any
from uuid import uuid4

from ..bus import stamps

# The adapter waits up to 1 s for a fresh depth frame before it answers.
PROJECTION_TIMEOUT_S = 3.0

# request_id -> (robot_id, future awaiting that robot's answer)
_pending: dict[str, tuple[str, asyncio.Future]] = {}


class ProjectionUndelivered(Exception):
    """The robot has no command connection for the request."""


def ground_point(value: Any) -> dict[str, float] | None:
    """The finite (x, y) of an adapter's answer, or None."""
    if not isinstance(value, dict):
        return None
    try:
        x, y = float(value["x"]), float(value["y"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    return {"x": x, "y": y}


async def project_pixel(
    registry, robot_id: str, u: float, v: float
) -> dict[str, float] | None:
    """The robot's ground point under normalized video point (u, v), or None.

    Raises ProjectionUndelivered when the request cannot be sent and
    TimeoutError when the robot does not answer in time.
    """
    request_id = uuid4().hex
    future = asyncio.get_running_loop().create_future()
    _pending[request_id] = (robot_id, future)
    try:
        sent = await registry.send(
            robot_id,
            {
                "type": "project_pixel",
                "request_id": request_id,
                "u": u,
                "v": v,
                **stamps(),
            },
        )
        if not sent:
            raise ProjectionUndelivered(robot_id)
        return await asyncio.wait_for(future, PROJECTION_TIMEOUT_S)
    finally:
        _pending.pop(request_id, None)


def resolve_pixel_projection(msg: dict[str, Any]) -> None:
    """Hand an adapter's `pixel_projection` to the request waiting for it."""
    request_id = msg.get("request_id")
    entry = _pending.get(request_id) if isinstance(request_id, str) else None
    if entry is None:
        return
    robot_id, future = entry
    if msg.get("robot_id") != robot_id or future.done():
        return
    future.set_result(ground_point(msg.get("point")))
