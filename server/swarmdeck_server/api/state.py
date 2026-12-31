"""Shared server state and operations, independent of application registration."""

from __future__ import annotations

import asyncio
import itertools
import json
import math
import os
import time
from pathlib import Path
from typing import Any

import yaml
from fastapi import WebSocket

from ..bus import mark_session_start, session_elapsed, stamps
from ..config.detection import DETECTION_CLASSES, floor_for
from ..config.settings import (
    SettingsStore,
    default_color,
    disabled_robot_ids,
    is_robot_enabled,
)
from ..detect.review import ReviewStore
from ..events.logger import events
from ..fleet.departure import departure_order, release_in_turn
from ..fleet.registry import registry
from ..mapsvc.service import map_service
from .broadcast import JsonBroadcaster
from .navigation_alerts import explain_navigation_failure

# Protocol 2 optionally carries peer SLAM status; protocol 1 remains accepted.
PROTOCOL_VERSION = 2
SUPPORTED_PROTOCOLS = (1, 2)


REPO = Path(__file__).resolve().parents[3]
settings_store = SettingsStore(REPO / "sessions" / "settings.json")
CONFIG: dict[str, Any] = {}
SESSION: dict[str, Any] = {
    "running": False,
    "name": None,
    "started_at": None,
    "recording": False,
}

_gui_clients: set[WebSocket] = set()
_gui_broadcaster = JsonBroadcaster(_gui_clients)
_alerts: dict[str, dict[str, Any]] = {}
# The one fleet-wide Explore still releasing its robots in turn, if any.
_departure_task: asyncio.Task | None = None
# alert_id → wall-clock time until which raise_alert is a no-op (after acknowledge)
_alert_suppress_until: dict[str, float] = {}
# robot_id → its current navigation-failure alert. One id per failure, so an
# acknowledged failure's suppression cannot silence the next one.
_nav_failure_alerts: dict[str, str] = {}
_nav_failure_serial = itertools.count(1)
_detections: dict[str, dict[str, Any]] = {}
# Local navigation-frame coordinates for live tracks in `_detections` so C-SLAM
# merges or loop closures can re-express active tracks without changing the wire schema.
_detection_local_positions: dict[str, tuple[float, float]] = {}
# Last known fleet SE(2) transform (tx, ty, yaw) per robot used to project detections.
_last_detection_transforms: dict[str, tuple[float, float, float]] = {}
_applied_detection_transforms: dict[str, tuple[float, float, float]] = {}
# Live camera tracks above; operator-validated map objects below. They are
# deliberately separate stores: a track is "what a camera can see right now",
# an entity is "what the fleet agreed is there". See detect/review.py.
review_store = ReviewStore()
# Validated objects outlive the process. They are the operator's decisions, not
# derived data: a restart or a crash used to lose every accepted object and
# every ignore zone with no trace, which is the one kind of state a dashboard
# must not quietly forget.
REVIEW_PATH = REPO / "sessions" / "detections.json"
_review_pushed_at = 0.0
_review_dirty = False
_review_saved_at = 0.0

STATE_LOOP_INTERVAL_S = 0.2
STATE_KEEPALIVE_S = 1.0
# Compare floats at 1e-6 absolute resolution to ignore recomputation noise;
# outgoing messages retain their original precision.
STATE_SIGNATURE_FLOAT_DIGITS = 6
_state_loop_cache: dict[str, tuple[str, float]] = {}


# ----------------------------------------------------------------- config


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    global CONFIG, map_service
    if path:
        p = Path(path)
    elif (REPO / "configs" / "4robot.yaml").exists():
        p = REPO / "configs" / "4robot.yaml"
    else:
        p = REPO / "study" / "4robot.yaml"
    config = yaml.safe_load(p.read_text()) if p.exists() else {}
    from ..fleet.drone_pads import validate_drone_pads

    validate_drone_pads(config)
    CONFIG = config
    for robot in registry.robots.values():
        robot.pad_suspended_marks = []

    mcfg = CONFIG.get("map", {}) or {}
    new_service = type(map_service)()
    for rid, pose in (mcfg.get("start_poses") or {}).items():
        new_service.set_transform(
            rid,
            pose.get("x", 0.0),
            pose.get("y", 0.0),
            pose.get("yaw", 0.0),
            pose.get("z", 0.0),
        )
    map_service.__dict__.update(new_service.__dict__)
    _detections.clear()
    _detection_local_positions.clear()
    _last_detection_transforms.clear()
    _applied_detection_transforms.clear()
    # Deliberately does NOT persist. This runs at startup, before load_review(),
    # so writing here would truncate the saved objects on every boot and then
    # read the file it had just emptied. Config selection clears the in-memory
    # store; only an operator action or an explicit reset writes to disk.
    review_store.reset()
    return CONFIG


# ----------------------------------------------------------------- broadcast


async def broadcast(msg: dict[str, Any]) -> None:
    await _gui_broadcaster.publish(msg)


def detection_class_enabled(
    class_name: Any, settings: dict[str, Any] | None = None
) -> bool:
    """Whether a detection class belongs in the current operator view.

    Adapters poll settings, so one can still submit a batch made with the old
    class selection for a few seconds after a save.  Enforcing the selection at
    the backend closes that window and keeps a removed map entity from being
    recreated immediately after it was cleared.

    An empty class list means the detector catalog was unavailable when the
    settings were validated.  In that compatibility mode the adapter owns the
    class list, so enabled detection continues to accept its classes.
    """
    value = settings if settings is not None else settings_store.value
    if not value.get("detection_enabled", True):
        return False
    selected = value.get("detection_classes")
    return not selected or class_name in selected


def discard_disabled_detections(settings: dict[str, Any]) -> list[str]:
    """Delete cached entities whose classes were removed by a settings save."""
    stale = [
        detection_id
        for detection_id, detection in _detections.items()
        if not detection_class_enabled(detection.get("class"), settings)
    ]
    for detection_id in stale:
        _detections.pop(detection_id, None)
        _detection_local_positions.pop(detection_id, None)
    return stale


def review_state() -> dict[str, Any]:
    return {"type": "detection_review", **review_store.snapshot()}


def load_review() -> None:
    try:
        review_store.load_dict(json.loads(REVIEW_PATH.read_text()))
    except (FileNotFoundError, json.JSONDecodeError, OSError) as exc:
        if not isinstance(exc, FileNotFoundError):
            print(f"[review] ignoring unreadable {REVIEW_PATH.name}: {exc}")
        return
    snap = review_store.snapshot()
    print(
        f"[review] restored {len(snap['entities'])} confirmed object(s), "
        f"{len(snap['proposals'])} pending, {snap['ignored']} ignored zone(s)"
    )


def save_review(force: bool = False) -> None:
    """Write validated objects out, atomically and not on the hot path.

    Folding a sighting nudges a centroid at frame rate, so the flush is
    coalesced: operator decisions force it, ordinary drift waits for the tick.
    """
    global _review_dirty, _review_saved_at
    if not force and not _review_dirty:
        return
    _review_dirty = False
    _review_saved_at = time.monotonic()
    try:
        REVIEW_PATH.parent.mkdir(parents=True, exist_ok=True)
        temporary = REVIEW_PATH.with_suffix(".tmp")
        temporary.write_text(json.dumps(review_store.to_dict(), indent=2) + "\n")
        temporary.replace(REVIEW_PATH)
    except OSError as exc:
        print(f"[review] could not persist to {REVIEW_PATH.name}: {exc}")


async def broadcast_review(urgency: str = "now") -> None:
    """Push review state, rate-limiting the merely-incremental updates."""
    global _review_pushed_at
    now = time.monotonic()
    if urgency != "now" and now - _review_pushed_at < 1.0:
        return
    _review_pushed_at = now
    await broadcast(review_state())


def apply_review_radii(settings: dict[str, Any]) -> None:
    review_store.same_radius = float(settings.get("detection_same_radius_m", 0.5))
    review_store.ask_radius = float(settings.get("detection_ask_radius_m", 1.5))
    review_store.cross_class_merge = bool(
        settings.get("detection_single_mode", False)
        or settings.get("detection_cross_class_merge", False)
    )


def detection_hidden(detection: dict[str, Any], settings: dict[str, Any]) -> bool:
    """Whether this stored entity currently sits below its operator floor.

    Judged on `best_score`, not the newest one.  A model's confidence in a
    stationary object wanders by a few points frame to frame, so filtering on
    the live score makes a marker sitting near its floor blink on and off; the
    best evidence we ever had for the object does not oscillate.
    """
    return float(detection.get("best_score", detection.get("score", 0.0))) < floor_for(
        settings, detection.get("robot_id", ""), detection.get("class", "")
    )


def reapply_detection_floors(settings: dict[str, Any]) -> list[dict[str, Any]]:
    """Re-judge every stored entity against the floors that were just saved.

    This is what makes an operator's threshold retroactive and immediate.  The
    floor is a question about stored evidence -- "is this a real detection?" --
    and stored evidence is right here, so answering it needs no robot, no round
    trip, and no wait for the next frame.  Raising a floor buries markers that
    are already on the map; lowering it back exhumes them, because the entity
    was hidden rather than deleted.

    Returns the entities whose visibility actually flipped, for broadcast.
    """
    changed: list[dict[str, Any]] = []
    for detection_id, detection in _detections.items():
        hidden = detection_hidden(detection, settings)
        if hidden == bool(detection.get("hidden", False)):
            continue
        updated = {**detection, "hidden": hidden}
        _detections[detection_id] = updated
        changed.append(updated)
    return changed


async def raise_alert(
    alert_id: str,
    level: str,
    kind: str,
    message: str,
    robot_id: str | None = None,
    detail: str | None = None,
) -> None:
    if alert_id in _alerts:
        return
    until = _alert_suppress_until.get(alert_id)
    if until is not None:
        if time.time() < until:
            return
        _alert_suppress_until.pop(alert_id, None)
    alert = {
        "id": alert_id,
        "level": level,
        "kind": kind,
        "robot_id": robot_id,
        "message": message,
        "detail": detail,
        "t_wall": time.time(),
        "acknowledged": False,
    }
    _alerts[alert_id] = alert
    events.log("alert", {"alert": alert})
    await broadcast({"type": "alert", "alert": alert})


async def clear_alert(alert_id: str) -> None:
    if _alerts.pop(alert_id, None) is not None:
        await broadcast({"type": "alert_clear", "id": alert_id})


async def sync_navigation_alert(robot) -> None:
    """One alert per navigation failure, saying why; retired once the robot
    navigates again, succeeds or stops."""
    rid = robot.robot_id
    current = _nav_failure_alerts.get(rid)
    if robot.nav_status != "failed":
        if current is not None:
            del _nav_failure_alerts[rid]
            await clear_alert(current)
        return
    reason = robot.nav_failure_reason
    if current is None:
        current = f"nav_failed_{rid}_{next(_nav_failure_serial)}"
        _nav_failure_alerts[rid] = current
    else:
        alert = _alerts.get(current)
        # Acknowledged, or already saying this. The reason can arrive a state
        # message after the status, so a reason that appears late replaces it.
        if alert is None or reason is None or alert.get("detail") == reason:
            return
        await clear_alert(current)
    await raise_alert(
        current,
        "warn",
        "nav_failure",
        explain_navigation_failure(reason),
        rid,
        detail=reason,
    )


_flight_alerts: dict[str, set[str]] = {}


async def sync_flight_alerts(robot) -> None:
    """Mirror a drone's own flight alerts (robot_state.flight.alerts):
    raised while it reports them, cleared when it stops."""
    rid = robot.robot_id
    flight = robot.flight if isinstance(getattr(robot, "flight", None), dict) else {}
    current: dict[str, dict] = {}
    for alert in flight.get("alerts") or []:
        if (
            isinstance(alert, dict)
            and isinstance(alert.get("code"), str)
            and alert.get("level") in ("info", "warn", "critical")
        ):
            current[f"flight_{rid}_{alert['code']}"] = alert
    for alert_id in _flight_alerts.get(rid, set()) - set(current):
        await clear_alert(alert_id)
    for alert_id, alert in current.items():
        await raise_alert(
            alert_id,
            alert["level"],
            "flight",
            str(alert.get("message", ""))[:512],
            rid,
        )
    _flight_alerts[rid] = set(current)


# How long a sent stop may go without the robot reporting itself stopped
# before the operator is told to use the physical e-stop.
STOP_CONFIRM_TIMEOUT_S = 5.0


async def send_stop(robot_id: str, messages: list[dict[str, Any]]) -> bool:
    """Send a stop's messages to one robot; return whether it was delivered.

    A robot that is not online counts as undelivered even when its socket
    accepts the messages: the link may have dropped without the socket
    noticing yet, and that robot keeps its autonomous work going. A delivered
    stop stays unconfirmed until the robot reports itself stopped.
    """
    robot = registry.robots.get(robot_id)
    online = robot is not None and robot.online
    sent = True
    for message in messages:
        sent = await registry.send(robot_id, message) and sent
    delivered = sent and online
    if delivered:
        registry.expect_stop(robot_id)
        # A new stop must be able to warn again after an acknowledged one.
        _alert_suppress_until.pop(stop_unconfirmed_alert_id(robot_id), None)
    return delivered


async def report_undelivered_stops(robot_ids: list[str]) -> None:
    """Name the robots a stop did not reach; they may still be moving."""
    if not robot_ids:
        return
    names = sorted(robot_ids)
    events.log("stop_all_undelivered", {"robots": names})
    # Always show the latest stop's robots, even after an earlier alert.
    _alert_suppress_until.pop("stop_all_undelivered", None)
    await clear_alert("stop_all_undelivered")
    await raise_alert(
        "stop_all_undelivered",
        "critical",
        "fault",
        f"STOP did not reach {', '.join(names)} — they may still be moving",
    )


def stop_unconfirmed_alert_id(robot_id: str) -> str:
    return f"stop_unconfirmed_{robot_id}"


async def sync_stop_confirmation_alert(robot, now: float) -> None:
    """Warn when a sent stop is not confirmed in time; retire the warning once
    the robot reports itself stopped or a newer motion command supersedes it."""
    alert_id = stop_unconfirmed_alert_id(robot.robot_id)
    sent_at = robot.stop_sent_at
    if sent_at is None:
        await clear_alert(alert_id)
    elif now - sent_at >= STOP_CONFIRM_TIMEOUT_S:
        await raise_alert(
            alert_id,
            "critical",
            "fault",
            f"Stop not confirmed by {robot.robot_id}: it may be out of contact "
            "and still moving. Use the physical e-stop.",
            robot.robot_id,
        )


def suppress_alert(alert_id: str) -> None:
    """Prevent the same alert id from reappearing for alert_suppress_s seconds."""
    seconds = float(settings_store.value.get("alert_suppress_s", 30))
    if seconds <= 0 or not alert_id:
        return
    _alert_suppress_until[alert_id] = time.time() + seconds


# ----------------------------------------------------------------- loops


async def state_loop() -> None:
    """Change-only robot_state fan-out with a 1 Hz per-robot keep-alive."""
    while True:
        await asyncio.sleep(STATE_LOOP_INTERVAL_S)
        await state_loop_tick()


def _robot_state_signature(message: dict[str, Any]) -> str:
    stable = {
        key: value
        for key, value in message.items()
        if key not in {"t_mono", "t_wall", "t_sess", "unattended_s"}
    }
    if isinstance(stable.get("live_mapping"), dict):
        # The 1 Hz keep-alive refreshes these clocks without triggering fan-out.
        stable["live_mapping"] = {
            key: value
            for key, value in stable["live_mapping"].items()
            if key not in {"authority_age_s", "telemetry_age_s"}
        }

    def rounded(value: Any) -> Any:
        if isinstance(value, float):
            # Normalize signed zero too: JSON distinguishes -0.0 from 0.0.
            return round(value, STATE_SIGNATURE_FLOAT_DIGITS) or 0.0
        if isinstance(value, dict):
            return {key: rounded(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [rounded(item) for item in value]
        return value

    return json.dumps(
        rounded(stable), sort_keys=True, separators=(",", ":"), ensure_ascii=False
    )


async def state_loop_tick(now: float | None = None) -> None:
    """Run one state-loop iteration; exposed for focused scheduling tests."""
    now = time.monotonic() if now is None else now
    from ..fleet.drone_pads import sync_pad_exclusions

    await sync_pad_exclusions()
    threshold = float(settings_store.value["unattended_threshold_s"])
    has_gui_clients = bool(_gui_clients)
    if not has_gui_clients:
        _state_loop_cache.clear()
    seen: set[str] = set()
    for r in list(registry.robots.values()):
        if has_gui_clients:
            state = robot_state(r)
            signature = _robot_state_signature(state)
            previous = _state_loop_cache.get(r.robot_id)
            if (
                previous is None
                or previous[0] != signature
                or now - previous[1] >= STATE_KEEPALIVE_S
            ):
                await broadcast(state)
                _state_loop_cache[r.robot_id] = (signature, now)
            seen.add(r.robot_id)

        aid = f"unattended_{r.robot_id}"
        if r.online and r.unattended_s > threshold:
            await raise_alert(
                aid,
                "warn",
                "unattended",
                f"{r.robot_id} unattended for {int(r.unattended_s)} s",
                r.robot_id,
            )
        elif r.unattended_s <= threshold:
            await clear_alert(aid)

        await sync_stop_confirmation_alert(r, now)

        did = f"disconnect_{r.robot_id}"
        if not r.online:
            await raise_alert(
                did,
                "critical",
                "adapter_disconnect",
                f"{r.robot_id} adapter disconnected",
                r.robot_id,
            )
        else:
            await clear_alert(did)

    for robot_id in set(_state_loop_cache) - seen:
        _state_loop_cache.pop(robot_id, None)


async def network_loop() -> None:
    """1 Hz per-robot Wi-Fi heatmap patches."""
    while True:
        await asyncio.sleep(1.0)
        for robot_id in map_service.network_robot_ids():
            patch = map_service.take_network_patch(robot_id)
            if patch:
                await broadcast(patch)


async def session_loop() -> None:
    ticks = 0
    while True:
        await asyncio.sleep(1.0)
        await broadcast(session_state())
        # Centroid drift is worth persisting, but not at frame rate. Operator
        # decisions are written immediately and do not wait for this.
        ticks += 1
        if ticks % 5 == 0:
            await asyncio.to_thread(save_review)


def session_state() -> dict[str, Any]:
    return {
        "type": "session_state",
        "running": SESSION["running"],
        "name": SESSION["name"],
        "started_at": SESSION["started_at"],
        "elapsed_s": round(session_elapsed(), 1) if SESSION["running"] else 0.0,
        "recording": SESSION["recording"],
    }


def robot_state(robot: Any) -> dict[str, Any]:
    """Expose adapter-local state in the GUI's shared merged-map frame."""
    state = robot.to_state()
    if state.get("live_mapping") is not None:
        # How old the authority is as this message leaves: what the robot
        # reported plus the time since it arrived. The keep-alive repeats a
        # silent robot's stored authority, and a parked robot resends an
        # identical one, so only this age tells the browser which is current.
        state["live_mapping"] = {
            **state["live_mapping"],
            "telemetry_age_s": state["live_mapping"]["authority_age_s"]
            + max(0.0, time.monotonic() - robot.live_mapping_received_at),
        }
    if robot.coordinate_frame == "merged":
        return state
    with map_service._state_lock:
        values = map_service.transforms.get(robot.robot_id, (0.0, 0.0, 0.0, 0.0))
    tx, ty, tz, yaw = map_service._placement(values)
    c, s = math.cos(yaw), math.sin(yaw)

    def to_world(point: dict[str, float]) -> dict[str, float]:
        value = dict(point)
        x, y = float(point["x"]), float(point["y"])
        value["x"], value["y"] = tx + x * c - y * s, ty + x * s + y * c
        if "z" in point:
            value["z"] = tz + float(point["z"])
        if "yaw" in point:
            value["yaw"] = map_service._wrap_yaw(float(point["yaw"]) + yaw)
        return value

    # ``z`` lets the 3D map bring these world-frame routes back to the
    # navigation frame its component registration places.
    state["navigation_transform"] = {"x": tx, "y": ty, "z": tz, "yaw": yaw}
    state["pose"] = to_world(state["pose"])
    state["pad_exclusions"] = [to_world(zone) for zone in state["pad_exclusions"]]
    if state["goal"]:
        state["goal"] = to_world(state["goal"])
    for path_name in ("planned_path", "global_planned_path", "local_planned_path"):
        state[path_name] = [to_world(point) for point in state.get(path_name, [])]
    return state


def fleet_snapshot() -> list[dict[str, Any]]:
    return [robot_state(robot) for robot in registry.robots.values()]


def _se2_from_matrix(matrix: Any) -> tuple[float, float, float] | None:
    """Extract planar (tx, ty, yaw) from a 4x4 SE(3) matrix, or None if invalid."""
    try:
        tx = float(matrix[0][3])
        ty = float(matrix[1][3])
        r00 = float(matrix[0][0])
        r10 = float(matrix[1][0])
    except (IndexError, KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (tx, ty, r00, r10)):
        return None
    return (tx, ty, math.atan2(r10, r00))


def _live_component_transforms() -> dict[str, tuple[float, float, float]]:
    """Active SE(2) transforms placing each robot's navigation frame in the fleet map.

    Matches the 2D deployment raster and 3D live replica frame:
    - Robots sharing a multi-robot C-SLAM component use ``T_component_navigation``.
    - A robot alone in its component uses ``map_service.transforms`` when a
      surveyed deployment placement exists (matching the deployment composite),
      otherwise its own ``T_component_navigation``.
    - Robots without live C-SLAM authority fall back to ``map_service.transforms``.
    """
    active_mission = os.environ.get("SWARMDECK_MISSION_ID") or None
    live_entries: dict[str, tuple[tuple[str, str], tuple[float, float, float]]] = {}
    group_counts: dict[tuple[str, str], int] = {}

    for robot in list(registry.robots.values()):
        if robot.coordinate_frame == "merged":
            continue
        live = robot.live_mapping
        if not isinstance(live, dict):
            continue
        mission_id = str(live.get("mission_id") or "")
        component_id = str(live.get("component_id") or "")
        if not component_id:
            continue
        if active_mission is not None and mission_id != active_mission:
            continue
        se2 = _se2_from_matrix(live.get("T_component_navigation"))
        if se2 is None:
            continue
        key = (mission_id, component_id)
        live_entries[robot.robot_id] = (key, se2)
        group_counts[key] = group_counts.get(key, 0) + 1

    with map_service._state_lock:
        map_transforms = dict(map_service.transforms)

    resolved: dict[str, tuple[float, float, float]] = {}
    for rid, values in map_transforms.items():
        tx, ty, _tz, yaw = map_service._placement(values)
        resolved[rid] = (tx, ty, yaw)

    for robot in list(registry.robots.values()):
        rid = robot.robot_id
        if robot.coordinate_frame == "merged":
            resolved[rid] = (0.0, 0.0, 0.0)
            continue
        entry = live_entries.get(rid)
        if entry is None:
            resolved.setdefault(rid, (0.0, 0.0, 0.0))
            continue
        key, se2 = entry
        if group_counts.get(key, 0) >= 2 or rid not in map_transforms:
            resolved[rid] = se2
        # Single-robot component with a surveyed map_service placement keeps
        # its deployment-composite placement already stored in `resolved[rid]`.

    for rid, se2 in resolved.items():
        _last_detection_transforms[rid] = se2
    return {**_last_detection_transforms, **resolved}


def robot_detection_transform(robot_id: str) -> tuple[float, float, float]:
    robot = registry.robots.get(robot_id)
    if robot is not None and robot.coordinate_frame == "merged":
        return (0.0, 0.0, 0.0)
    return _live_component_transforms().get(robot_id, (0.0, 0.0, 0.0))


def _apply_se2(se2: tuple[float, float, float], x: float, y: float) -> dict[str, float]:
    tx, ty, yaw = se2
    c, s = math.cos(yaw), math.sin(yaw)
    return {"x": tx + x * c - y * s, "y": ty + x * s + y * c}


def local_detection_position(
    robot_id: str, position: Any
) -> tuple[float, float] | None:
    """Return finite (x, y) in ``robot_id``'s local navigation frame, or None."""
    if not isinstance(position, dict) or "x" not in position or "y" not in position:
        return None
    try:
        x, y = float(position["x"]), float(position["y"])
    except (TypeError, ValueError):
        return None
    if not math.isfinite(x) or not math.isfinite(y):
        return None
    robot = registry.robots.get(robot_id)
    if robot is None or robot.coordinate_frame == "merged":
        return None
    return (x, y)


def detection_position(robot_id: str, position: Any) -> dict[str, float] | None:
    """Normalize an adapter-local detection point into the active fleet map frame."""
    if not isinstance(position, dict) or "x" not in position or "y" not in position:
        return None
    try:
        x, y = float(position["x"]), float(position["y"])
    except (TypeError, ValueError):
        return None
    if not math.isfinite(x) or not math.isfinite(y):
        return None
    normalized = {"x": x, "y": y}
    robot = registry.robots.get(robot_id)
    if robot is None or robot.coordinate_frame == "merged":
        return normalized
    return _apply_se2(robot_detection_transform(robot_id), x, y)


def _transform_moved(
    before: tuple[float, float, float] | None,
    after: tuple[float, float, float],
) -> bool:
    if before is None:
        return True
    dyaw = math.atan2(math.sin(after[2] - before[2]), math.cos(after[2] - before[2]))
    return (
        math.hypot(after[0] - before[0], after[1] - before[1]) > 1e-2
        or abs(dyaw) > 5e-3
    )


async def sync_detection_transforms() -> bool:
    """Reproject stored detections when C-SLAM merges or refines robot transforms."""
    global _review_dirty
    transforms = _live_component_transforms()
    moved_robots = [
        rid
        for rid, se2 in transforms.items()
        if _transform_moved(_applied_detection_transforms.get(rid), se2)
    ]
    if not moved_robots:
        return False
    for rid in moved_robots:
        _applied_detection_transforms[rid] = transforms[rid]

    for det_id, local in list(_detection_local_positions.items()):
        det = _detections.get(det_id)
        if det is None:
            _detection_local_positions.pop(det_id, None)
            continue
        rid = det.get("robot_id")
        if rid in transforms:
            det["map_position"] = _apply_se2(transforms[rid], local[0], local[1])

    changed = review_store.reproject(transforms)
    if changed:
        _review_dirty = True
        await broadcast_review("soon")
    return changed


# ----------------------------------------------------------------- reset


def cancel_departures() -> None:
    """Stop releasing robots of an earlier fleet-wide Explore."""
    global _departure_task
    if _departure_task is not None and not _departure_task.done():
        _departure_task.cancel()
    _departure_task = None


async def reset_fleet(request_id: str | None = None) -> dict[str, Any]:
    """Ask the host reset supervisor to put the simulation back to its start state.

    The supervisor restarts the composition in a fresh mission and map epoch;
    see docs/operations/simulation-reset.md. Without one configured there is
    nothing that can reset the fleet, and the request fails without touching
    any robot or any server state.
    """
    cancel_departures()

    from .simulation_reset import request_reset, reset_root

    supervisor_root = reset_root()
    if supervisor_root is None:
        result = {
            "version": 1,
            "phase": "failed",
            "ok": False,
            "error": (
                "simulation reset requires the reset supervisor "
                "(SWARMDECK_SIM_RESET_DIR is not set)"
            ),
        }
    else:
        result = request_reset(supervisor_root, request_id)
    await broadcast(
        {
            "type": "sim_reset",
            "phase": (
                "start"
                if result.get("phase")
                in {"accepted", "stopping", "starting", "verifying"}
                else "done"
            ),
            "request_id": result.get("request_id"),
            "ok": result.get("ok"),
            "error": result.get("error"),
            "skipped": [],
        }
    )
    return result


def goal_taken(goal: dict[str, float], exclude: str, tol: float = 0.5) -> str | None:
    """Find a duplicate goal in the shared frame.

    Goals with heights can share XY when at least 1 m apart vertically;
    when either height is absent, retain the conservative 2D comparison.
    """
    for rid, robot in registry.robots.items():
        if rid == exclude or not robot.goal:
            continue
        current = (
            robot.goal
            if robot.coordinate_frame == "merged"
            else map_service.robot_to_world(rid, robot.goal)
        )
        if "z" in current and "z" in goal and abs(current["z"] - goal["z"]) >= 1.0:
            continue
        if abs(current["x"] - goal["x"]) < tol and abs(current["y"] - goal["y"]) < tol:
            return rid
    return None


async def sync_home_connectivity_alert(robot) -> None:
    """A lost recorded home is an operator warning, never an exploration stop."""
    value = getattr(robot, "home_connectivity", None)
    alert_id = f"home_route_{robot.robot_id}"
    if not isinstance(value, dict) or value.get("status") != "lost":
        await clear_alert(alert_id)
        return
    reasons = {
        "odometry_gap": "The recorded home trail has an odometry gap.",
        "restarted_away_from_home": "The planner restarted away from recorded home.",
        "home_anchor_unavailable": "A home-trail keyframe or connection is unavailable.",
    }
    reason = reasons.get(value.get("reason"))
    if reason is None:
        return
    await raise_alert(
        alert_id,
        "warn",
        "navigation",
        "Recorded route home unavailable. " + reason + " Exploration remains enabled.",
        robot.robot_id,
        detail=value["reason"],
    )


async def sync_coverage_attempt_alert(robot) -> None:
    """List unreachable cells and actual per-type reasons for the operator."""
    value = getattr(robot, "coverage_attempts", None)
    alert_id = f"unreachable_cells_{robot.robot_id}"
    if value is None:
        # Withdraw an outdated claim; this does not declare the cell reachable.
        await clear_alert(alert_id)
        return
    entries = value.get("cells", [])
    if not isinstance(entries, list) or any(
        not isinstance(entry, dict) for entry in entries
    ):
        return
    unreachable = [entry for entry in entries if entry.get("state") == "unreachable"]
    if not unreachable:
        await clear_alert(alert_id)
        return
    descriptions = []
    names = {0: "Bunker", 1: "Scout", 2: "Spot", 3: "drone"}
    try:
        for entry in unreachable:
            cell = entry["cell"]
            reasons = "; ".join(
                f"{names.get(failure['robot_type'], 'unknown')}: {failure['reason']}"
                for failure in entry["failures"]
                if failure.get("terminal")
            )
            descriptions.append(
                f"{cell['layer']} ({cell['x']}, {cell['y']}, {cell['z']}): {reasons}"
            )
    except (KeyError, TypeError, AttributeError):
        return
    await raise_alert(
        alert_id,
        "warn",
        "navigation",
        f"{len(unreachable)} unreachable exploration cells. "
        + " | ".join(descriptions),
        robot.robot_id,
        detail=json.dumps(unreachable, sort_keys=True),
    )
