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
- **Stalled while commanded** (review r1 #4): its heartbeat lives, but a
  route has been commanded for EGO_STALL_S without the drone getting
  EGO_STALL_PROGRESS_M from where it was (stuck in REPLAN_TRAJ, planning
  failing again and again, goals not taken). Breaks between routes of up to
  EGO_STALL_GAP_S (a failed route replanned) do not reset it; a longer one
  (a blocked hold) does. Never while EGO has no goal: an idle EGO in
  WAIT_TARGET is not commanded. Such a stall ends only with a new EGO
  session: the same process gives no evidence it would do better.
- **Back**: received heartbeats spanning EGO_RECOVERED_S, none more than
  EGO_BEAT_GAP_S apart, the last one at most EGO_BEAT_GAP_S old (review r1
  #2: one beat, then silence, is no recovery).

A single route EGO does not take, or does not fly, while its heartbeat lives
is the route's business (adapters/ego_route.py, the bridge's setpoint
wait): it fails for a fresh plan; only a run of them as long as
EGO_STALL_S is EGO's.

No ROS here: the bridge feeds the heartbeats, the restarts and the graph.
"""

from __future__ import annotations

import math
import threading

# Four missed beats of EGO's 1 Hz heartbeat (1.25 s apart at most).
EGO_HEARTBEAT_TIMEOUT_S = 5.0
# A heartbeat back is steady after this long without a gap over
# EGO_BEAT_GAP_S: at least two beats of a running planning loop.
EGO_RECOVERED_S = 2.0
EGO_BEAT_GAP_S = 2.5
# Commanded without progress this long is a stall. Calibrated on this
# detector itself (review r2 #3): runs drone-r3, r4 and r5 (to EGO's hang)
# replayed through observe_command at 10 Hz on their wall clock, the
# bridge's monotonic rate. The longest commanded time without 1 m of
# progress a healthy EGO accumulated was 24.8 s (r3, every active
# nav_status counted), 17.4 s (r4, the bridge's own routes) and 6.9 s (r5);
# r5 replayed past its hang as if EGO had kept beating fires at 60 s
# (/tmp/swarmdeck-lanes/ego-health/evidence/stall_replay.py). 60 s is 2.4
# times the healthy maximum; with the 20 s landing grace a stalled planner
# still lands the drone within 80 s.
EGO_STALL_S = 60.0
EGO_STALL_GAP_S = 10.0
EGO_STALL_PROGRESS_M = 1.0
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
        # The last String state EGO reported.
        self._state: str | None = None
        # An outage only a new session ends (a stall while commanded).
        self._needs_restart = False
        # Commanded progress: where the drone was when progress was last
        # seen, the commanded time since without progress, the last
        # commanded observation, and the previous observation.
        self._anchor: tuple | None = None
        self._stalled_s = 0.0
        self._commanded_at: float | None = None
        self._previous: tuple[float, bool] | None = None

    def beat(self, now: float, state: str | None = None) -> None:
        """A heartbeat: any `planning/fsm_state` or `planning/command_state`
        message; `state`, the String state if it is the former."""
        with self._lock:
            self._open_if_silent(now)
            if state is not None:
                self._state = state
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

    def observe_command(self, now: float, commanded: bool, position) -> None:
        """The bridge's EGO tick: whether a route is commanded (an EGO route
        under way, no retreat of the adapter's own), and where the drone is."""
        with self._lock:
            previous, self._previous = self._previous, (now, bool(commanded))
            if not commanded:
                last = self._commanded_at
                if last is not None and now - last > EGO_STALL_GAP_S:
                    self._reset_progress()
                return
            anchor = self._anchor
            if anchor is None or math.dist(position, anchor) >= EGO_STALL_PROGRESS_M:
                self._anchor = tuple(position)
                self._stalled_s = 0.0
            elif previous is not None and previous[1]:
                self._stalled_s += min(max(0.0, now - previous[0]), 1.0)
            self._commanded_at = now
            if self._stalled_s >= EGO_STALL_S - 1e-6 and self._outage is None:
                self.outages += 1
                self._outage = (
                    f"commanded for over {EGO_STALL_S:.0f} s without progress "
                    f"(state {self._state or 'unknown'}): stalled"
                )
                self._steady_since = None
                self._needs_restart = True
                self._reset_progress()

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
            steady, last = self._steady_since, self._last_beat
            if (
                not self._needs_restart
                and steady is not None
                and last is not None
                and now - last <= EGO_BEAT_GAP_S
                and last - steady >= self.recovered_s - 1e-9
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

    def _reset_progress(self) -> None:
        self._anchor = None
        self._stalled_s = 0.0
        self._commanded_at = None

    def _restart(self, now: float) -> None:
        self.restarts += 1
        self._running = False
        self._needs_restart = False
        self._reset_progress()
        if self._outage is None:
            self.outages += 1
            self._outage = "restarted: a new EGO-Planner session holds no goal"
        elif not self._outage.endswith(RESTARTED_SINCE):
            self._outage += RESTARTED_SINCE
        # The new session's own beats count from now.
        self._steady_since = now
