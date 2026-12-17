"""Shared mesh connectivity and comms-mode helpers (zero ROS/adapter dependencies).

Used by both the peer C-SLAM bridge (which mounts ``autonomy/`` without
``adapters/``) and the simulation adapters so connectivity validation and
base-station reachability follow one exact contract.
"""

from __future__ import annotations

import json
import math
from typing import Any

BASE_STATION_ID = "base_station"
CONNECTIVITY_TOPIC = "/swarmdeck/mesh_connectivity"
# Must contain "/mesh/" to preserve the relay's subscriber-isolation invariant.
COMMS_MODE_TOPIC = "/swarmdeck/mesh/comms_mode"
REPLICATION_STATUS_TOPIC_TEMPLATE = "/{robot_id}/replication_status"

SIM_STALE_S = 1.0
WALL_STALE_S = 2.0


def reject_json_constant(token: str) -> Any:
    raise ValueError(f"non-JSON constant {token!r}")


def parse_comms_mode(raw: str) -> bool | None:
    """Parse a ``/swarmdeck/mesh/comms_mode`` payload; returns bool or None."""
    if not isinstance(raw, str):
        return None
    try:
        payload = json.loads(raw, parse_constant=reject_json_constant)
    except (TypeError, ValueError):
        return None
    if not isinstance(payload, dict):
        return None
    value = payload.get("perfect_comms")
    return value if type(value) is bool else None


def _is_nonneg_int(value: Any) -> bool:
    return type(value) is int and value >= 0


def _is_finite_nonneg(value: Any) -> bool:
    return type(value) in (int, float) and math.isfinite(value) and value >= 0.0


def _valid_route(route: Any) -> bool:
    if not isinstance(route, dict):
        return False
    if not isinstance(route.get("source"), str) or not route["source"]:
        return False
    if not isinstance(route.get("destination"), str) or not route["destination"]:
        return False
    reachable = route.get("reachable")
    if type(reachable) is not bool:
        return False
    hops = route.get("hops")
    rate = route.get("rate_mbps")
    if reachable:
        return (
            _is_nonneg_int(hops)
            and type(rate) in (int, float)
            and math.isfinite(rate)
            and rate > 0.0
        )
    return hops is None and _is_finite_nonneg(rate)


def validate_connectivity_snapshot(
    snapshot: Any, previous: dict[str, Any] | None = None
) -> bool:
    """Return True iff ``snapshot`` is a valid version-1 snapshot newer than ``previous``."""
    if not isinstance(snapshot, dict):
        return False
    if snapshot.get("version") != 1:
        return False
    epoch = snapshot.get("epoch")
    tick = snapshot.get("tick")
    sim_s = snapshot.get("sim_s")
    if not (
        _is_nonneg_int(epoch) and _is_nonneg_int(tick) and _is_finite_nonneg(sim_s)
    ):
        return False
    if type(snapshot.get("unlimited")) is not bool:
        return False
    if type(snapshot.get("cap_bandwidth")) is not bool:
        return False
    routes = snapshot.get("routes")
    if not isinstance(routes, list) or not all(_valid_route(r) for r in routes):
        return False
    if previous is not None:
        if epoch < previous["epoch"]:
            return False
        if epoch == previous["epoch"] and tick <= previous["tick"]:
            return False
    return True


def _is_current(
    snapshot: dict[str, Any] | None,
    sim_s: float,
    wall_s: float,
    received_wall_s: float | None,
) -> bool:
    if snapshot is None or received_wall_s is None:
        return False
    if not (
        math.isfinite(sim_s)
        and math.isfinite(wall_s)
        and math.isfinite(received_wall_s)
    ):
        return False
    if abs(sim_s - float(snapshot["sim_s"])) > SIM_STALE_S:
        return False
    wall_age = wall_s - float(received_wall_s)
    return 0.0 <= wall_age <= WALL_STALE_S


def base_station_route(
    snapshot: dict[str, Any] | None,
    robot_id: str,
    sim_s: float,
    wall_s: float,
    received_wall_s: float | None,
) -> dict[str, Any] | None:
    """Return the fresh ``robot_id -> base_station`` route dict, or None if missing/stale."""
    if not _is_current(snapshot, sim_s, wall_s, received_wall_s):
        return None
    for route in snapshot.get("routes", ()):
        if (
            route.get("source") == robot_id
            and route.get("destination") == BASE_STATION_ID
        ):
            return route
    return None


def is_connected_to_base(
    snapshot: dict[str, Any] | None,
    robot_id: str,
    sim_s: float,
    wall_s: float,
    received_wall_s: float | None,
) -> bool:
    """True iff ``robot_id`` currently has a fresh, reachable multi-hop route to ``base_station``."""
    route = base_station_route(snapshot, robot_id, sim_s, wall_s, received_wall_s)
    return bool(
        route is not None
        and route.get("reachable") is True
        and type(route.get("hops")) is int
        and type(route.get("rate_mbps")) in (int, float)
        and math.isfinite(route["rate_mbps"])
        and route["rate_mbps"] > 0.0
    )
