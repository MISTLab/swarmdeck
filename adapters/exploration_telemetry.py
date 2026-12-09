"""C4 native exploration events. Transport is one bounded, flushed stdout line."""

from __future__ import annotations

from contextlib import contextmanager
import copy
import json
import math
import os
import re
import sys
import threading
import time
import uuid

EVENT_PREFIX = "SDEVT1 "
MAX_EVENT_BYTES = 16 * 1024
# Leave room for ROS/launch prefixes and the newline before Docker chunks logs.
MAX_TRANSPORT_EVENT_BYTES = MAX_EVENT_BYTES - 1024
_LOCK = threading.RLock()
_BOOT = uuid.uuid4().hex
_PID = os.getpid()
_SEQ = 0
_CAPTURES: list[list[dict]] = []

# All native payloads carry the execution session, independently of request ID.
_REQUIRED = {
    "local_plan": "request_id duration_ms outcome path_length_m map_revision",
    "local_exec": "route_id phase route_length_m",
    "local_status": "status reason map_revision request_id stamp",
    "selector_status": "status reason map_revision request_id stamp",
    "splice": "route_id outcome deadline_missed",
    "selector_cycle": "duration_ms outcome goal_id map_revision",
    "handover": "goal_id phase route_length_m",
    "selector_request": "request_id continuation pose stamp",
    "local_request": "request_id continuation pose stamp",
}
_PHASES = {"started", "reached", "failed", "cancelled"}
_OUTCOMES = {
    "local_plan": {"path", "no_path", "waiting_for_map", "blocked"},
    "splice": {"accepted", "rejected", "broken", "deadline_missed"},
    "selector_cycle": {"goal", "no_goal", "waiting_for_map"},
}


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _json(value):
    try:
        return json.dumps(
            value, separators=(",", ":"), ensure_ascii=False, allow_nan=False
        )
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("event must be finite JSON") from exc


def validate_event(event: dict) -> dict:
    """Validate the envelope and canonical payload, preserving optional fields."""
    _require(isinstance(event, dict), "event must be an object")
    required = {"v", "kind", "robot_id", "stamp", "wall", "boot", "seq", "payload"}
    _require(required <= event.keys(), "missing envelope fields")
    _require(type(event["v"]) is int and event["v"] == 1, "unsupported event version")
    for field in ("kind", "robot_id"):
        _require(
            isinstance(event[field], str) and bool(event[field]), f"invalid {field}"
        )
    _require(event["stamp"] is None or _number(event["stamp"]), "invalid stamp")
    _require(_number(event["wall"]), "invalid wall")
    _require(type(event["seq"]) is int and event["seq"] >= 0, "invalid seq")
    _require(
        isinstance(event["boot"], str)
        and re.fullmatch(r"[0-9a-f]{12}4[0-9a-f]{3}[89ab][0-9a-f]{15}", event["boot"]),
        "invalid uuid4 boot",
    )
    kind, payload = event["kind"], event["payload"]
    _require(isinstance(payload, dict), "payload must be an object")
    if kind in _REQUIRED:
        required_payload = set(_REQUIRED[kind].split()) | {"session_id"}
        _require(
            required_payload <= payload.keys(),
            f"missing {kind} fields",
        )
        for field in ("session_id", "request_id", "route_id", "goal_id"):
            if field in required_payload:
                value = payload[field]
                # A cycle without a goal explicitly reports no goal identity.
                nullable = (
                    field == "goal_id"
                    and kind == "selector_cycle"
                    and payload["outcome"] != "goal"
                )
                _require(
                    (nullable and value is None)
                    or (type(value) is int and value >= 0)
                    or (isinstance(value, str) and bool(value)),
                    f"invalid {field}",
                )
        if "map_revision" in required_payload:
            _require(
                type(payload["map_revision"]) is int and payload["map_revision"] >= 0,
                "invalid map_revision",
            )
        for field in ("duration_ms", "route_length_m"):
            if field in required_payload:
                _require(
                    _number(payload[field]) and payload[field] >= 0, f"invalid {field}"
                )
        if kind in _OUTCOMES:
            _require(
                isinstance(payload["outcome"], str)
                and payload["outcome"] in _OUTCOMES[kind],
                "invalid outcome",
            )
        if kind == "local_plan":
            length = payload["path_length_m"]
            _require(
                (
                    (_number(length) and length >= 0)
                    if payload["outcome"] == "path"
                    else length is None
                ),
                "invalid path_length_m",
            )
        if kind in ("local_exec", "handover"):
            _require(
                isinstance(payload["phase"], str) and payload["phase"] in _PHASES,
                "invalid phase",
            )
        if kind in ("local_status", "selector_status"):
            _require(
                isinstance(payload["status"], str)
                and payload["status"]
                in {"moving", "waiting_for_map", "no_local_target", "blocked"},
                "invalid status",
            )
            _require(isinstance(payload["reason"], str), "invalid reason")
        for field in ("continuation", "deadline_missed"):
            if field in required_payload:
                _require(type(payload[field]) is bool, f"invalid {field}")
        if "stamp" in required_payload:
            _require(_number(payload["stamp"]), "invalid payload stamp")
        if kind in ("local_request", "selector_request"):
            _require(
                isinstance(payload["pose"], (dict, list)) and bool(payload["pose"]),
                "invalid pose",
            )
    elif kind == "coverage_progress":
        from adapters.coverage_events import validate_coverage_payload

        validate_coverage_payload(payload)
    elif kind == "goal":
        _require(
            {"goal_id", "phase", "reason"} <= payload.keys(), "missing goal fields"
        )
        _require(
            type(payload["goal_id"]) is int and payload["goal_id"] >= 0,
            "invalid goal_id",
        )
        _require(
            isinstance(payload["phase"], str) and payload["phase"] in _PHASES,
            "invalid goal phase",
        )
        _require(isinstance(payload["reason"], str), "invalid reason")
    elif kind == "done":
        _require(
            payload.get("declared") is True and payload.get("state") == "complete",
            "invalid done",
        )
    elif kind == "safety":
        _require(
            payload.get("type") in ("tilt", "collision")
            and payload.get("cause") == "unknown",
            "invalid safety",
        )
    elif kind == "drone_goal":
        # MGG's planner, once a guidance tick: what the drone was sent to.
        _require(
            payload.get("source")
            in ("viewpoint", "passed_view", "shared_frontier", "roadmap", "none"),
            "invalid drone_goal source",
        )
        _require(
            isinstance(payload.get("pose"), list) and len(payload["pose"]) == 3,
            "invalid pose",
        )
    elif kind != "mesh":
        raise ValueError(f"unknown event kind {kind!r}")
    encoded = (EVENT_PREFIX + _json(event)).encode("utf-8")
    _require(len(encoded) <= MAX_EVENT_BYTES, "event exceeds 16384 bytes")
    return event


def _object(pairs):
    result = {}
    for key, value in pairs:
        _require(key not in result, f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def parse_event_line(line: str) -> dict | None:
    """Ignore non-events; malformed event lines raise ValueError, never vanish."""
    offset = line.find(EVENT_PREFIX)
    if offset < 0:
        return None
    record = line[offset:].rstrip("\r\n")
    _require(
        len(record.encode("utf-8")) <= MAX_EVENT_BYTES, "event exceeds 16384 bytes"
    )
    return validate_event(
        json.loads(record[len(EVENT_PREFIX) :], object_pairs_hook=_object)
    )


def emit_event(kind: str, robot_id: str, payload: dict, stamp: float | None) -> None:
    """Write atomically within the process; assign identity in output order."""
    global _BOOT, _SEQ, _PID
    with _LOCK:
        if os.getpid() != _PID:
            _PID, _BOOT, _SEQ = os.getpid(), uuid.uuid4().hex, 0
        event = validate_event(
            dict(
                v=1,
                kind=kind,
                robot_id=robot_id,
                stamp=stamp,
                wall=time.time(),
                boot=_BOOT,
                seq=_SEQ,
                payload=payload,
            )
        )
        line = EVENT_PREFIX + _json(event)
        _require(
            len(line.encode("utf-8")) <= MAX_TRANSPORT_EVENT_BYTES,
            "event exceeds 15360-byte log transport budget",
        )
        sys.stdout.write(line + "\n")
        sys.stdout.flush()
        _SEQ += 1
        for capture in _CAPTURES:
            capture.append(copy.deepcopy(event))


@contextmanager
def capture_events():
    """Capture validated emissions (including worker threads), without muting logs."""
    events = []
    with _LOCK:
        _CAPTURES.append(events)
    try:
        yield events
    finally:
        with _LOCK:
            for index, capture in enumerate(_CAPTURES):
                if capture is events:
                    del _CAPTURES[index]
                    break
