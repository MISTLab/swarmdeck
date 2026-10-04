"""The simulated mesh's settings, from a session config's `simulation.mesh`.

    simulation:
      mesh:
        range_m: 50              # link range in metres (3-D); default 50
        unlimited: false         # every pair one hop at 300 Mbps
        cap_bandwidth: true      # the relay's per-pair byte budget
        base_station: {position: [x, y, z]}   # default: the first robot's start

`range: unlimited` (cross-plan contract C8) is the same as `unlimited: true`
and keeps `range_m` at its default. Turning the budget off is only accepted
with an unlimited range, so an uncapped mesh is always an explicit choice.

The result feeds the `<mesh_medium>` element of the generated experiment
(argos/media/mesh_medium.h).
"""

from __future__ import annotations

import math
from collections.abc import Mapping

BASE_STATION_ID = "base_station"
DEFAULT_RANGE_M = 50.0
MESH_KEYS = frozenset(
    {"range", "range_m", "unlimited", "cap_bandwidth", "base_station"}
)


def _finite(value, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _flag(value, name: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{name} must be true or false")
    return value


def _position(value, name: str) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{name} must be [x, y, z]")
    return [_finite(v, name) for v in value]


def mesh_config(config: dict, start_poses: dict[str, dict]) -> dict:
    """The mesh settings, with defaults, for robots starting at `start_poses`.

    `start_poses` maps robot IDs, in fleet order, to `{x, y, z}` poses; the
    first one places the default base station. Raises ValueError on anything
    the medium would refuse or that would silently change the experiment.
    """
    simulation = config.get("simulation", {})
    if not isinstance(simulation, Mapping):
        raise ValueError("simulation must be a mapping")
    mesh = simulation.get("mesh", {})
    if not isinstance(mesh, Mapping):
        raise ValueError("simulation.mesh must be a mapping")
    unknown = set(mesh) - MESH_KEYS
    if unknown:
        raise ValueError(f"unknown simulation.mesh keys: {sorted(map(str, unknown))}")
    if BASE_STATION_ID in start_poses:
        raise ValueError(f"robot ID {BASE_STATION_ID!r} is reserved for the mesh base")
    if not start_poses:
        raise ValueError("the mesh needs at least one robot")

    range_m = _finite(mesh.get("range_m", DEFAULT_RANGE_M), "simulation.mesh.range_m")
    if range_m <= 0:
        raise ValueError("simulation.mesh.range_m must be positive")
    unlimited = _flag(mesh.get("unlimited", False), "simulation.mesh.unlimited")
    if "range" in mesh:
        if mesh["range"] != "unlimited":
            raise ValueError(
                "simulation.mesh.range may only be 'unlimited'; "
                "set range_m for a finite range"
            )
        if not mesh.get("unlimited", True):
            raise ValueError(
                "simulation.mesh.range: unlimited contradicts unlimited: false"
            )
        unlimited = True
    cap_bandwidth = _flag(
        mesh.get("cap_bandwidth", True), "simulation.mesh.cap_bandwidth"
    )
    if not cap_bandwidth and not unlimited:
        raise ValueError(
            "simulation.mesh.cap_bandwidth: false needs an unlimited range "
            "(range: unlimited)"
        )

    base = mesh.get("base_station", {})
    if not isinstance(base, Mapping) or set(base) - {"position"}:
        raise ValueError("simulation.mesh.base_station takes only a position")
    if "position" in base:
        position = _position(base["position"], "simulation.mesh.base_station.position")
    else:
        first_id, first = next(iter(start_poses.items()))
        position = _position(
            [first.get("x"), first.get("y"), first.get("z", 0.0)],
            f"the start pose of {first_id}",
        )
    return {
        "range_m": range_m,
        "unlimited": unlimited,
        "cap_bandwidth": cap_bandwidth,
        "base_station": {"id": BASE_STATION_ID, "position": position},
    }
