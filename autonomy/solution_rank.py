"""Order of C-SLAM optimizer solutions, shared by every consumer.

A solution is named by its ``solution_order`` ``(clock, optimizer)``. Newer
means a larger solution clock. At an equal clock the optimizer with the
C-SLAM election's priority is newer: the lowest origin robot id, then the
lowest optimizer robot id. Around an optimizer handover the old and the new
owner of a robot can publish at the same clock, for example when the new
owner lacks the older closure that links the old owner and never asks it
for its graph; the new owner (the one the election chose) must win in
either delivery order.

The same rule is applied by the bridge (``autonomy/cslam.py``), by the
adapters' authority readers (``adapters/mapping_authority.py``, used by
MappingAuthority and peer coordination) and by the patched Swarm-SLAM peer
(``deploy/patches/cslam-optimizer-election.patch``,
``optimized_estimates_callback``, which compares
``(origin_robot_id, optimizer_robot_id)`` at an equal clock).

``solution_order`` itself stays ``(clock, optimizer)`` everywhere; it names
a frame and is compared for equality by the server and the goal fences.
"""

from __future__ import annotations

from collections.abc import Mapping


def solution_rank(clock: int, optimizer: int, origin: int) -> tuple[int, int, int]:
    """Comparable rank: a larger rank is a newer solution."""

    return (int(clock), -int(origin), -int(optimizer))


def authority_solution_rank(authority: Mapping) -> tuple[int, int, int] | None:
    """Rank of a mapping authority's solution, or None when it has none.

    ``solution_origin`` is the origin (anchor) robot index of the solution.
    A producer that predates the field omits it; its origin is then taken
    to be the optimizer, which orders a legacy authority as before at a
    distinct clock and by optimizer id at an equal one.
    """

    raw = authority.get("solution_order")
    if raw is None:
        return None
    if (
        not isinstance(raw, (list, tuple))
        or len(raw) != 2
        or any(type(value) is not int for value in raw)
    ):
        raise ValueError("Invalid solution order")
    clock, optimizer = raw
    origin = authority.get("solution_origin", optimizer)
    if "solution_origin" in authority and (type(origin) is not int or origin < 0):
        raise ValueError("Invalid solution origin")
    return solution_rank(clock, optimizer, origin)
