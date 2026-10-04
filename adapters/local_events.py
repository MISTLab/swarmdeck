"""C4a payloads of the executor's native local events: ``splice`` and ``local_exec``.

The local planner node emits ``local_plan``, ``local_status`` and
``local_request`` itself (MGG ``mgg_ros/local_events.h``). Every payload carries
``session_id``; fields after p0's required ones are optional extras.
"""

from __future__ import annotations

import math


def _xy(point) -> tuple[float, float]:
    if isinstance(point, dict):
        return float(point.get("x", 0.0)), float(point.get("y", 0.0))
    return float(point.x), float(point.y)


def route_length_m(points) -> float:
    """Planar length of a polyline of points with ``x``/``y`` keys or attributes."""
    xy = [_xy(p) for p in points]
    return sum(math.dist(a, b) for a, b in zip(xy, xy[1:]))


def splice_payload(
    session_id: str,
    route_id: str,
    outcome: str,
    *,
    sequence_id: int | None = None,
    reason: str | None = None,
    progress_m: float | None = None,
) -> dict:
    """``outcome``: accepted, rejected, broken or deadline_missed."""
    payload = {
        "session_id": session_id,
        "route_id": route_id,
        "outcome": outcome,
        "deadline_missed": outcome == "deadline_missed",
    }
    for key, value in (
        ("sequence_id", sequence_id),
        ("reason", reason),
        ("progress_m", progress_m),
    ):
        if value is not None:
            payload[key] = value
    return payload


def local_exec_payload(
    session_id: str,
    route_id: str,
    phase: str,
    length_m: float,
    *,
    reason: str | None = None,
) -> dict:
    """``phase``: started, reached, failed or cancelled; ``length_m`` is the
    route's planar length, fixed when it started."""
    payload = {
        "session_id": session_id,
        "route_id": route_id,
        "phase": phase,
        "route_length_m": length_m,
    }
    if reason is not None:
        payload["reason"] = reason
    return payload
