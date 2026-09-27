"""One planner service driven to the latest value the adapter wants.

The drone adapter tells MGG whether the drone is in the fleet auction
(`leave_fleet`), which region it explores (`set_exploration_region`) and
toward which point (`set_exploration_target`). Each is a state, not an
event: only the latest value matters. So there is never more than one call
in flight; a value set meanwhile waits for its reply and replaces anything
older. A call is confirmed only by a reply with `success`; a refusal, an
error or no reply within `timeout_s` is logged (once per distinct reason)
and retried after a backoff that doubles from `backoff_s[0]` up to
`backoff_s[1]`. A service that is not there is not called; when it
(re)appears -- a restarted planner has forgotten everything -- it gets the
value again.

No ROS: `client` needs `service_is_ready()` and `call_async(request)`, and
the futures `done()` and `result()`. `tick` is driven by the caller's timer.
"""

from __future__ import annotations

import threading
from typing import Any, Callable

_UNSET = object()


class LatestRequest:
    def __init__(
        self,
        name: str,
        client,
        build: Callable[[Any], Any],
        log: Callable[[str], None],
        *,
        timeout_s: float = 5.0,
        backoff_s: tuple[float, float] = (0.5, 8.0),
    ) -> None:
        first, most = backoff_s
        if not 0.0 < first <= most:
            raise ValueError("backoff_s must be (first, most) with 0 < first <= most")
        self.name = name
        self.client = client
        self.build = build
        self.log = log
        self.timeout_s = float(timeout_s)
        self.backoff_s = (float(first), float(most))
        self._lock = threading.RLock()
        self._desired: Any = _UNSET
        self._confirmed: Any = _UNSET
        self._in_flight = None  # (future, value, sent_at)
        self._retry_at = 0.0
        self._delay = self.backoff_s[0]
        self._failures = 0
        self._last_logged: str | None = None
        self._was_ready: bool | None = None

    @property
    def confirmed(self):
        """The value the service last acknowledged, or None."""
        with self._lock:
            return None if self._confirmed is _UNSET else self._confirmed

    def set(self, value, now: float) -> None:
        with self._lock:
            self._desired = value
            self.tick(now)

    def tick(self, now: float) -> None:
        with self._lock:
            ready = bool(self.client.service_is_ready())
            if ready and self._was_ready is False:
                # Back (or restarted): whatever it had confirmed is gone.
                self._confirmed = _UNSET
            self._was_ready = ready
            if self._in_flight is not None and not self._settle(now):
                return
            if self._desired is _UNSET or self._desired == self._confirmed:
                return
            if now < self._retry_at or not ready:
                return
            value = self._desired
            try:
                future = self.client.call_async(self.build(value))
            except Exception as exc:
                self._failed(value, str(exc) or type(exc).__name__, now)
                return
            self._in_flight = (future, value, now)

    def _settle(self, now: float) -> bool:
        """Take the reply of the call in flight; True once there is none."""
        future, value, sent_at = self._in_flight
        if not future.done():
            if now - sent_at <= self.timeout_s:
                return False
            self._in_flight = None
            self._failed(value, f"no reply in {self.timeout_s:.0f} s", now)
            return True
        self._in_flight = None
        try:
            result = future.result()
        except Exception as exc:
            self._failed(value, str(exc) or type(exc).__name__, now)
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
        self._failures = 0
        self._delay = self.backoff_s[0]
        self._last_logged = None
        return True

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
