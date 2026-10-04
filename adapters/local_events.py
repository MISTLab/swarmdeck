"""C4a payloads of the executor's native local events: ``splice`` and ``local_exec``.

The local planner node emits ``local_plan``, ``local_status`` and
``local_request`` itself (MGG ``mgg_ros/local_events.h``). Every payload carries
``session_id``; fields after p0's required ones are optional extras.

The executor never writes events itself: ``WRITER`` does, on its own thread,
so a slow or broken stdout can neither block nor fail a caller holding the
goal lock.
"""

from __future__ import annotations

import logging
import math
import queue
import threading
import time

from adapters.exploration_telemetry import emit_event

_LOG = logging.getLogger(__name__)


class EventWriter:
    """Writes events with p0's ``emit_event`` on one daemon thread, in order.

    ``submit`` never blocks, never raises and never logs: its callers hold the
    goal lock, so it only queues or counts. A full queue drops the newest
    event; an event the transport or envelope refuses is dropped too. Either
    way the loss is counted, the next event written carries the count as the
    optional extra ``telemetry_dropped``, and the writer thread (holding no
    lock a submitter needs) logs the warning.
    """

    def __init__(self, capacity: int = 1024):
        self._queue = queue.Queue(capacity)
        self._lock = threading.Lock()  # Counters only; never held while logging.
        self._thread = None
        self._unreported = 0
        self.dropped = 0  # Events lost so far, full queue or transport.
        self.failed = 0  # Of those, refused by the transport or envelope.

    def _lost(self, count, *, failed=False):
        with self._lock:
            self._unreported += count
            self.dropped += count
            self.failed += failed

    def submit(self, kind: str, robot_id: str, payload: dict, stamp) -> bool:
        # Start the writer before queuing: a failed start keeps no thread and
        # no queued event, counts this event as lost, and the next submission
        # retries the start.
        with self._lock:
            started = self._thread is not None
            if not started:
                thread = threading.Thread(
                    target=self._run, name="local-events", daemon=True
                )
                try:
                    thread.start()
                except Exception:  # Telemetry, not execution.
                    pass
                else:
                    self._thread, started = thread, True
        if not started:
            self._lost(1)
            return False
        try:
            self._queue.put_nowait((kind, robot_id, payload, stamp))
            return True
        except queue.Full:
            self._lost(1)
        return False

    def _run(self):
        while True:
            kind, robot_id, payload, stamp = self._queue.get()
            try:
                with self._lock:
                    reported, self._unreported = self._unreported, 0
                    total = self.dropped
                if reported:
                    payload = {**payload, "telemetry_dropped": reported}
                    _LOG.warning(
                        "native telemetry dropped %d event(s), %d in total",
                        reported,
                        total,
                    )
                try:
                    emit_event(kind, robot_id, payload, stamp)
                except Exception as exc:
                    with self._lock:
                        self._unreported += reported
                    self._lost(1, failed=True)
                    _LOG.warning("native %s event not written: %s", kind, exc)
            finally:
                self._queue.task_done()

    def flush(self, timeout_s: float = 5.0) -> bool:
        """True once every submitted event was written or counted as lost."""
        deadline = time.monotonic() + timeout_s
        while self._queue.unfinished_tasks:
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.001)
        return True


WRITER = EventWriter()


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
