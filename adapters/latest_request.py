"""One planner service reconciled to the latest value the adapter wants.

The drone adapter tells MGG whether the drone is in the fleet auction
(`leave_fleet`), which region it explores (`set_exploration_region`) and
toward which point (`set_exploration_target`). Each is a state, not an
event: only the latest value matters, and the planner must end up holding
it.

- **One call at a time.** A value set meanwhile waits for the reply and
  replaces anything older. A call that has not answered in `timeout_s` is
  logged and still waited for: it may yet be applied, and a second call
  could overtake it. It is given up only when it cannot matter any more:
  after `dead_after_s`, or after 4 x `timeout_s` once the planner it went
  to is gone (unavailable, or restarted).
- **Confirmation.** Only a reply with `success` from the planner the call
  went to confirms a value. A call left unanswered (late, failed or given
  up) may have been applied: nothing is confirmed until the next reply.
  A refusal is retried after a backoff doubling from `backoff_s[0]` up to
  `backoff_s[1]`; each distinct reason is logged once.
- **Restarts.** Every call and confirmation belongs to the planner
  identity it was made with. `restart_key()` names the running planner (the
  endpoint of a topic it publishes); without one, every return of an
  unavailable service counts as a restart. A restarted planner holds
  `initial` again, so it is sent the wanted value unless that is `initial`,
  and a reply from the old one confirms nothing. The first planner seen is
  told even `initial`: an earlier adapter may have left anything there.

MGG's three handlers are not all idempotent (a repeated target resets the
path scoring's turn-back hysteresis; a repeated leave announces the exit
again), so a confirmed value is never re-sent for its own sake.

No ROS: `client` needs `service_is_ready()` and `call_async(request)`, and
the futures `done()` and `result()`. `tick` is driven by the caller's timer.
"""

from __future__ import annotations

import threading
from typing import Any, Callable

_UNSET = object()
# An unanswered call is given up after this many timeouts once the planner
# it went to is gone.
GONE_TIMEOUTS = 4


class LatestRequest:
    def __init__(
        self,
        name: str,
        client,
        build: Callable[[Any], Any],
        log: Callable[[str], None],
        *,
        initial,
        restart_key: Callable[[], Any] | None = None,
        timeout_s: float = 5.0,
        dead_after_s: float = 30.0,
        backoff_s: tuple[float, float] = (0.5, 8.0),
    ) -> None:
        first, most = backoff_s
        if not 0.0 < first <= most:
            raise ValueError("backoff_s must be (first, most) with 0 < first <= most")
        self.name = name
        self.client = client
        self.build = build
        self.log = log
        self.initial = initial
        self.restart_key = restart_key
        self.timeout_s = float(timeout_s)
        self.dead_after_s = float(dead_after_s)
        self.backoff_s = (float(first), float(most))
        self._lock = threading.RLock()
        self._desired: Any = _UNSET
        # The value the planner holds, and the planner (identity) it is
        # known for; unknown while _confirmed_in is None.
        self._confirmed: Any = _UNSET
        self._confirmed_in = None
        self._in_flight = None  # (future, value, identity, sent_at)
        self._late_logged = False
        self._retry_at = 0.0
        self._delay = self.backoff_s[0]
        self._failures = 0
        self._last_logged: str | None = None
        self._identity = None
        self._last_identity = None
        self._was_ready = None
        self._returns = 0

    def is_confirmed(self, value) -> bool:
        """The running planner holds `value` and it is the wanted one."""
        with self._lock:
            return (
                self._identity is not None
                and self._confirmed_in == self._identity
                and self._desired == value
                and self._confirmed == value
            )

    def set(self, value, now: float) -> None:
        with self._lock:
            self._desired = value
            self.tick(now)

    def tick(self, now: float) -> None:
        with self._lock:
            self._identity = identity = self._current_identity()
            if identity is not None and identity != self._last_identity:
                if self._last_identity is not None:
                    # Restarted: it holds its initial value, nothing else.
                    self._confirmed = self.initial
                    self._confirmed_in = identity
                self._last_identity = identity
            if self._in_flight is not None and not self._settle(now, identity):
                return
            if identity is None or self._desired is _UNSET:
                return
            if self._confirmed_in == identity and self._desired == self._confirmed:
                return
            if now < self._retry_at:
                return
            value = self._desired
            try:
                future = self.client.call_async(self.build(value))
            except Exception as exc:
                self._unknown()
                self._failed(value, str(exc) or type(exc).__name__, now)
                return
            self._in_flight = (future, value, identity, now)
            self._late_logged = False

    def _current_identity(self):
        """Who answers the service now, or None when nobody does."""
        if not self.client.service_is_ready():
            self._was_ready = False
            return None
        if self._was_ready is False:
            self._returns += 1
        self._was_ready = True
        key = None
        if self.restart_key is not None:
            try:
                key = self.restart_key()
            except Exception:
                key = None
        return ("planner", key) if key is not None else ("returns", self._returns)

    def _settle(self, now: float, identity) -> bool:
        """Take the reply of the call in flight; True once none is left."""
        future, value, sent_to, sent_at = self._in_flight
        waited = now - sent_at
        if not future.done():
            if waited > self.timeout_s and not self._late_logged:
                self._late_logged = True
                self._unknown()
                self.log(
                    f"{self.name} {value!r}: no reply in {self.timeout_s:.0f} s; "
                    "waiting for it before sending anything else"
                )
            gone = identity != sent_to
            if waited < self.dead_after_s and not (
                gone and waited >= GONE_TIMEOUTS * self.timeout_s
            ):
                return False
            self._in_flight = None
            self._unknown()
            self.log(f"{self.name} {value!r}: gave up waiting after {waited:.0f} s")
            return True
        self._in_flight = None
        try:
            result = future.result()
        except Exception as exc:
            self._unknown()
            self._failed(value, str(exc) or type(exc).__name__, now)
            return True
        if sent_to != identity:
            # From a planner that is gone: it says nothing of this one.
            if sent_to == self._confirmed_in:
                self._unknown()
            return True
        if not getattr(result, "success", False):
            reason = getattr(result, "message", "") or "refused"
            self._failed(value, reason, now)
            return True
        if self._failures:
            self.log(
                f"{self.name} {value!r} succeeded after {self._failures + 1} attempts"
            )
        self._confirmed = value
        self._confirmed_in = sent_to
        self._failures = 0
        self._delay = self.backoff_s[0]
        self._retry_at = 0.0
        self._last_logged = None
        return True

    def _unknown(self) -> None:
        self._confirmed = _UNSET
        self._confirmed_in = None

    def _failed(self, value, reason: str, now: float) -> None:
        self._failures += 1
        if reason != self._last_logged:
            self._last_logged = reason
            self.log(
                f"{self.name} {value!r} failed: {reason}; retrying with a backoff "
                f"of up to {self.backoff_s[1]:.0f} s"
            )
        self._retry_at = now + self._delay
        self._delay = min(self._delay * 2.0, self.backoff_s[1])


def publisher_identity(node, topic: str) -> Callable[[], Any]:
    """A `restart_key`: the endpoints publishing `topic`, a topic only the
    planner publishes (a restarted planner has new ones); None when none is
    known."""

    def key():
        infos = node.get_publishers_info_by_topic(topic)
        endpoints = tuple(sorted(tuple(info.endpoint_gid) for info in infos))
        return endpoints or None

    return key
