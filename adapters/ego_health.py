"""Whether EGO-Planner is running, as the drone adapter sees it (lane
ego-health, after run drone-r5: EGO was OOM-killed and never came back, and
the adapter retried exploration and the way home for 290 s).

EGO publishes its FSM state at least once a second, idle and while its
planning fails (`planning/fsm_state` and `planning/command_state`, from its
planning thread: EGO_REV 3e5a5e3, swarmdeck_fsm_check.py `heartbeat`, max gap
1.25 s). That heartbeat is the evidence:

- **Down**: no heartbeat for EGO_HEARTBEAT_TIMEOUT_S. Told apart by EGO's
  node in the ROS graph (`node_listed`, read by the bridge only while a beat
  is late): its node gone is a dead process; its node still listed is a
  stall, a planning thread that makes no progress (drone-r5's replan 8399
  hung 32 s before the kill). A dead process stays listed until DDS drops
  it, so a death may read as a stall first. Both are down: no plan comes.
- **Restarted**: a new EGO session (the ordered link's command sequence
  falling, `restarted`), or EGO's state back to INIT after another state
  (EGO is in INIT only before its first odometry). A respawn quicker than
  the timeout leaves no silence to see; the new process holds none of the
  adapter's goals, so it is an outage too.
- **Back**: a steady heartbeat (no gap over EGO_BEAT_GAP_S) for
  EGO_RECOVERED_S after the outage.

A FSM that stays in one state is no stall: an idle EGO in WAIT_TARGET with
no goal keeps its heartbeat. A route EGO does not take, or does not fly,
while its heartbeat lives is the route's business (adapters/ego_route.py,
the bridge's setpoint wait): it fails for a fresh plan.

No ROS here: the bridge feeds the heartbeats, the restarts and the graph.
"""

from __future__ import annotations

import threading

# Four missed beats of EGO's 1 Hz heartbeat (1.25 s apart at most).
EGO_HEARTBEAT_TIMEOUT_S = 5.0
# A heartbeat back is steady after this long without a gap over
# EGO_BEAT_GAP_S: at least two beats of a running planning loop.
EGO_RECOVERED_S = 2.0
EGO_BEAT_GAP_S = 2.5
# EGO's node, as deploy/drone/drone.launch.py starts it
# (tests/deployment/test_drone_launch.py keeps the two equal).
EGO_NODE_NAME = "ego_planner"
EGO_NODE_NAMESPACE_TEMPLATE = "/{robot}/ego"
EGO_INIT = "INIT"
RESTARTED_SINCE = "; restarted since"


def ego_node_namespace(robot: str) -> str:
    return EGO_NODE_NAMESPACE_TEMPLATE.format(robot=robot)


class EgoHealth:
    def __init__(
        self,
        now: float,
        timeout_s: float = EGO_HEARTBEAT_TIMEOUT_S,
        recovered_s: float = EGO_RECOVERED_S,
    ) -> None:
        self.timeout_s = float(timeout_s)
        self.recovered_s = float(recovered_s)
        self._lock = threading.Lock()
        self._started = float(now)
        self._last_beat: float | None = None
        # EGO's node in the ROS graph at the last look; None: not looked.
        self._listed: bool | None = None
        # Seen a state other than INIT since the last INIT.
        self._running = False
        # The outage under way: why, and since when its heartbeat has been
        # steady again (None while silent).
        self._outage: str | None = None
        self._steady_since: float | None = None
        self.outages = 0
        self.restarts = 0

    def beat(self, now: float, state: str | None = None) -> None:
        """A heartbeat: any `planning/fsm_state` or `planning/command_state`
        message; `state`, the String state if it is the former."""
        with self._lock:
            self._open_if_silent(now)
            if state == EGO_INIT and self._running:
                self._restart(now)
            elif state is not None:
                self._running = state != EGO_INIT
            if self._outage is not None:
                last = self._last_beat
                if (
                    self._steady_since is None
                    or last is None
                    or now - last > EGO_BEAT_GAP_S
                ):
                    self._steady_since = now
            self._last_beat = now

    def restarted(self, now: float) -> None:
        """A new EGO session: the ordered link's command sequence fell."""
        with self._lock:
            self._restart(now)

    def node_listed(self, listed: bool | None) -> None:
        with self._lock:
            self._listed = listed

    def silent_s(self, now: float) -> float:
        with self._lock:
            return now - self._last_heard()

    def down(self, now: float) -> str | None:
        """Why EGO cannot plan now, or None while it runs."""
        with self._lock:
            self._open_if_silent(now)
            if self._outage is None:
                return None
            steady = self._steady_since
            if (
                steady is not None
                and now - self._last_heard() < self.timeout_s
                and now - steady >= self.recovered_s
            ):
                self._outage = None
                self._steady_since = None
                return None
            return self._outage

    # ------------------------------------------------------------ internals

    def _last_heard(self) -> float:
        return self._started if self._last_beat is None else self._last_beat

    def _open_if_silent(self, now: float) -> None:
        if now - self._last_heard() < self.timeout_s:
            return
        if self._listed is True:
            why = (
                f"no heartbeat for over {self.timeout_s:.0f} s with its node "
                "still listed: stalled"
            )
        elif self._listed is False:
            why = (
                f"no heartbeat for over {self.timeout_s:.0f} s and its node "
                "has left the ROS graph"
            )
        else:
            why = f"no heartbeat for over {self.timeout_s:.0f} s"
        if self._outage is None:
            self.outages += 1
        self._outage = why
        self._steady_since = None

    def _restart(self, now: float) -> None:
        self.restarts += 1
        self._running = False
        if self._outage is None:
            self.outages += 1
            self._outage = "restarted: a new EGO-Planner session holds no goal"
        elif not self._outage.endswith(RESTARTED_SINCE):
            self._outage += RESTARTED_SINCE
        # The new session's own beats count from now.
        self._steady_since = now
