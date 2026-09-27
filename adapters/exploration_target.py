"""MGG's exploration target, one per robot, with an owner.

MGG holds one exploration target (`set_exploration_target`). Two features
set it: exploring toward a goal the planner cannot route to yet
(adapters.goal_exploration) and a drone's "Explore here" (the region task in
adapters/adapter_sim/drone_bridge.py). They hand it over to each other: an
operator command ends one as the other starts, in either order.

So the target has a single writer (a LatestRequest: one call at a time, the
latest value wins, replayed to a restarted planner), and an owner:
- `set(owner, point)` takes the target, whoever held it;
- `clear(owner)` clears it only if `owner` still holds it, so an ending
  feature never erases the target of the one that took over;
- after a restart only the current owner's value is sent.
"""

from __future__ import annotations

import threading
from typing import Any, Callable

from adapters.latest_request import LatestRequest, publisher_identity


class ExplorationTarget:
    def __init__(
        self,
        client,
        build: Callable[[Any], Any],
        log: Callable[[str], None],
        *,
        restart_key: Callable[[], Any] | None = None,
    ) -> None:
        self.client = client
        self._lock = threading.RLock()
        self.owner: str | None = None
        self._request = LatestRequest(
            "set_exploration_target",
            client,
            build,
            log,
            initial=None,
            restart_key=restart_key,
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

    def is_confirmed(self, owner: str | None, point) -> bool:
        """`owner` holds the target and MGG has confirmed `point` for it
        (None: cleared)."""
        with self._lock:
            value = None if point is None else tuple(float(v) for v in point)
            return self.owner == owner and self._request.is_confirmed(value)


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
    target = ExplorationTarget(
        client, build, log, restart_key=publisher_identity(node, f"{namespace}/tour")
    )
    bridge.exploration_target = target
    return target
