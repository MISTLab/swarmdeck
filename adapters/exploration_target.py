"""MGG's exploration target, one per robot, with an owner.

MGG holds one exploration target (`set_exploration_target`). Two features
set it: exploring toward a goal the planner cannot route to yet
(adapters.goal_exploration) and a drone's "Explore here" (the region task in
adapters/adapter_sim/drone_bridge.py). They hand it over to each other: an
operator command ends one as the other starts, in either order.

So the target has a single writer (a planner_config Reconciler: MGG's
published target is driven to the wanted one, one call at a time, and a
restarted planner is brought back to it), and an owner:
- `set(owner, point)` takes the target, whoever held it;
- `clear(owner)` clears it only if `owner` still holds it, so an ending
  feature never erases the target of the one that took over;
- after a restart only the current owner's value is sent.
"""

from __future__ import annotations

import threading
from typing import Any, Callable

from adapters.planner_config import Reconciler, planner_config_for


class ExplorationTarget:
    def __init__(
        self,
        client,
        build: Callable[[Any], Any],
        snapshot: Callable[[], Any],
        log: Callable[[str], None],
    ) -> None:
        self.client = client
        self._lock = threading.RLock()
        self.owner: str | None = None
        self._request = Reconciler(
            "set_exploration_target", client, build, snapshot, "target", log
        )

    def set(self, owner: str, point, now: float) -> None:
        with self._lock:
            self.owner = owner
            self._request.set(tuple(float(v) for v in point), now)

    def clear(self, owner: str, now: float) -> bool:
        """Clear the target if `owner` holds it; True if it did."""
        with self._lock:
            if self.owner != owner:
                return False
            self.owner = None
            self._request.set(None, now)
            return True

    def tick(self, now: float) -> None:
        self._request.tick(now)

    def is_confirmed(self, owner: str | None, point, snapshot=None) -> bool:
        """`owner` holds the target and MGG's state (`snapshot`, or the
        current one) holds `point` for it (None: cleared)."""
        with self._lock:
            value = None if point is None else tuple(float(v) for v in point)
            if self.owner != owner:
                return False
            if snapshot is None:
                return self._request.is_confirmed(value)
            return self._request.is_confirmed(value, snapshot)

    def released_by(self, owner: str, snapshot) -> bool:
        """`owner` holds the target no more: another feature took it, or it
        is cleared and MGG's state (`snapshot`) shows it cleared. Owner and
        state are judged together, under the target's lock."""
        with self._lock:
            if self.owner not in (None, owner):
                return True
            return self.owner is None and self._request.is_confirmed(None, snapshot)


def exploration_target_for(bridge, namespace: str) -> ExplorationTarget:
    """The robot's one ExplorationTarget, created by whichever feature needs
    it first."""
    existing = getattr(bridge, "exploration_target", None)
    if isinstance(existing, ExplorationTarget):
        return existing
    from mgg_msgs.srv import PlannerSetExplorationTarget

    namespace = namespace.rstrip("/")
    node = bridge.node

    def build(point):
        request = PlannerSetExplorationTarget.Request()
        request.active = point is not None
        if point is not None:
            request.target.x, request.target.y, request.target.z = point
        return request

    def log(text):
        node.get_logger().warning(f"[{bridge.id}] MGG {text}")

    client = node.create_client(
        PlannerSetExplorationTarget, f"{namespace}/set_exploration_target"
    )
    observer = planner_config_for(bridge, namespace)
    target = ExplorationTarget(client, build, observer.snapshot, log)
    bridge.exploration_target = target
    return target
