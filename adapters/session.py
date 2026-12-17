"""One WebSocket session for every adapter.

Connect, send `hello`, pump telemetry/maps/camera on separate coroutines,
reconnect with backoff. Bridges supply ROS-specific work through methods
this loop looks up by name; missing methods are skipped.
"""

from __future__ import annotations

import asyncio
from collections import deque
import json
import time
import traceback
from collections.abc import Callable
from typing import Any
from contextlib import nullcontext
from contextvars import ContextVar, copy_context

from adapters.navigation_display import live_state

from adapters.runtime import (
    RECONNECT_BACKOFF_S,
    TRANSPORT_DEFAULTS,
    detections_message,
    next_backoff,
    run_until_first_failure,
    websocket_connect_kwargs,
)


def _cfg(bridge: Any) -> dict[str, Any]:
    return getattr(bridge, "cfg", None) or TRANSPORT_DEFAULTS


_command_outcome = ContextVar("command_outcome", default=None)


def _emit(bridge: Any, level: str, message: str) -> None:
    outcome = _command_outcome.get()
    if outcome is not None and level in ("warning", "warn", "error"):
        outcome.update(outcome="refused", reason=message)
    if not message.startswith("["):
        message = f"[{getattr(bridge, 'id', 'adapter')}] {message}"
    node = getattr(bridge, "node", None)
    if node is not None:
        try:
            getattr(node.get_logger(), level)(message)
            return
        except Exception:
            pass
    try:
        import rospy

        getattr(rospy, f"log{level}")(message)
        return
    except Exception:
        pass
    print(message)


# The operator's command types (dispatch_command): each takes a drone over
# from its automatic recovery, and bumps the bridge's operator_generation
# (note_operator_generation). Nothing else does: camera queries
# (project_pixel, project_pixel_arm), server broadcasts (pad_exclusions) and
# protocol messages (hello_ack) neither move the robot nor take it over.
OPERATOR_COMMAND_TYPES = frozenset(
    {
        "stop",
        "cancel_goal",
        "drive",
        "explore",
        "plan_objective",
        "flight_command",
        "body_command",
        "set_mode",
    }
)


def note_operator_generation(bridge: Any) -> None:
    """One operator command arrived: bump ``bridge.operator_generation``
    under the goal lock. Whatever acts on the robot by itself (a zone-expiry
    restart) snapshots it and stands only while it is unchanged, so any
    operator command cancels it, refused, malformed or not (ground-escape
    re-review r3). Only dispatch_command calls this; the adapter's own
    calls never do."""
    with getattr(bridge, "_goal_lock", nullcontext()):
        current = getattr(bridge, "operator_generation", 0)
        bridge.operator_generation = (current if type(current) is int else 0) + 1


def _starts_exploring(msg: dict[str, Any]) -> bool:
    """The operator asks for exploring: Explore on, or a drone's "Explore
    here" or resume scouting."""
    kind = msg.get("type")
    return (kind == "explore" and msg.get("enabled") is True) or (
        kind == "flight_command"
        and msg.get("action") in ("explore_region", "resume_scouting")
    )


def _call(bridge: Any, name: str, *args: Any) -> Any:
    fn = getattr(bridge, name, None)
    return fn(*args) if callable(fn) else None


async def _offload(loop: asyncio.AbstractEventLoop, bridge: Any, name: str) -> Any:
    fn = getattr(bridge, name, None)
    if not callable(fn):
        return None
    return await loop.run_in_executor(None, fn)


def _take_exploration_over(bridge: Any, exploration: Any) -> None:
    """The operator takes the robot off whatever it explores (a drone's
    "Explore here" ends without resuming scouting). Retiring that and
    stopping exploration are one goal-lock critical section, so the robot's
    own ticks never see one without the other (a drone would rejoin the
    fleet for exploration still running)."""
    with getattr(bridge, "_goal_lock", nullcontext()):
        _call(bridge, "exploration_taken_over")
        exploration.stop()


def _claimable_objective(bridge: Any, msg: dict[str, Any]) -> bool:
    """A navigate or return-home objective the bridge's planner claims."""
    planner = getattr(bridge, "objective_planner", None)
    return (
        msg.get("objective") in ("navigate", "return_home")
        and callable(getattr(planner, "claim_objective", None))
        and callable(getattr(planner, "execute_claimed", None))
    )


def _objective_refusal(bridge: Any, msg: dict[str, Any]) -> str | None:
    """Why the bridge refuses this objective now (a drone: its flight state,
    then its endpoint's safe height), or None. Called under the goal lock."""
    objective = msg.get("objective")
    refusal = getattr(bridge, "objective_refusal", None)
    reason = refusal(objective) if callable(refusal) else None
    if reason is not None:
        return reason
    goal = msg.get("goal", {}) if objective == "navigate" else None
    qualify = getattr(bridge, "objective_goal_refusal", None)
    return qualify(objective, goal) if callable(qualify) else None


def command_matches_map_epoch(bridge, msg):
    kind = msg.get("type")
    moving = (
        kind in {"plan_objective", "body_command", "flight_command"}
        or (kind == "explore" and msg.get("enabled") is True)
        or (
            kind == "drive"
            and (
                msg.get("linear", 0) != 0
                or msg.get("angular", 0) != 0
                or msg.get("vertical", 0) != 0
            )
        )
    )
    reader = getattr(bridge, "_mapping_authority", None)
    if not moving or reader is None:
        return True
    authority = reader.current()
    return authority is not None and (
        msg.get("mission_id") == authority["mission_id"]
        and msg.get("robot_map_epoch") == authority["robot_map_epoch"]
        and msg.get("map_run_id") == authority["run_id"]
    )


# Projections still being answered, held so the event loop keeps them alive.
_projections: set[asyncio.Task] = set()


async def answer_pixel_projection(
    bridge: Any, msg: dict[str, Any], loop: asyncio.AbstractEventLoop, send: Callable
) -> None:
    """Answer one `project_pixel` with a `pixel_projection`.

    The bridge's `project_pixel(u, v)` returns `(point, reason)`: the point,
    or None and why.
    """
    fn = getattr(bridge, "project_pixel", None)
    point, reason = None, "no_depth"
    if callable(fn):
        try:
            point, reason = await loop.run_in_executor(
                None, fn, msg.get("u"), msg.get("v")
            )
        except Exception as exc:
            _emit(bridge, "warning", f"Camera click projection failed: {exc}")
            point, reason = None, "no_depth"
    try:
        await send(
            {
                "type": "pixel_projection",
                "robot_id": bridge.id,
                "request_id": msg.get("request_id"),
                "point": point,
                "reason": None if point is not None else reason,
            }
        )
    except Exception:
        # The session is gone; the backend times the request out.
        pass


async def dispatch_command(bridge, msg, loop, send=None):
    """Acknowledge admission, not mission completion, for every operator command."""
    if msg.get("type") not in OPERATOR_COMMAND_TYPES:
        return await _dispatch_command(bridge, msg, loop, send)
    result = {
        "type": "command_result",
        "robot_id": getattr(bridge, "id", ""),
        "command_id": msg.get("command_id"),
        "request_id": msg.get("request_id"),
        "command": msg.get("type"),
        "outcome": "accepted",
        "reason": "accepted by adapter",
    }
    token = _command_outcome.set(result)
    try:
        await _dispatch_command(bridge, msg, loop, send)
    except asyncio.CancelledError:
        result.update(
            outcome="refused", reason="command cancelled before admission completed"
        )
        raise
    except Exception as exc:
        result.update(outcome="refused", reason=str(exc))
        raise
    finally:
        result["operator_epoch"] = getattr(bridge, "operator_epoch", None)
        result["operator_generation"] = getattr(bridge, "operator_generation", None)
        _command_outcome.reset(token)
        publish = True
        if msg.get("type") == "drive" and result["outcome"] == "accepted":
            moving = bool(
                msg.get("linear") or msg.get("angular") or msg.get("vertical")
            )
            previous = getattr(bridge, "_command_drive_active", False)
            bridge._command_drive_active = moving
            publish = moving != previous or msg.get("drive_stream") in ("start", "stop")
            result["drive_stream"] = "start" if moving else "stop"
        elif msg.get("type") == "drive":
            bridge._command_drive_active = False
        elif getattr(bridge, "_command_drive_active", False):
            bridge._command_drive_active = False
            result["drive_stream"] = "stop"
        if publish:
            _emit(bridge, "info", f"Command outcome: {json.dumps(result, default=str)}")
            if send is not None and msg.get("command_id"):
                await send(result)


async def _execute_admission(loop, bridge, fn, false_reason=None):
    # Executor threads do not inherit ContextVars. Preserve both warning-based
    # epoch refusals and the bridge's explicit refusal return value: a reason
    # string, or (where the bridge's API returns a bool) False.
    reason = await loop.run_in_executor(None, copy_context().run, fn)
    if isinstance(reason, str):
        _emit(bridge, "warning", reason)
    elif reason is False and false_reason is not None:
        _emit(bridge, "warning", false_reason)


async def _dispatch_command(
    bridge: Any,
    msg: dict[str, Any],
    loop: asyncio.AbstractEventLoop,
    send: Callable | None = None,
) -> None:
    """Map one adapter-protocol command onto the bridge. Unknown types: no-op."""
    kind = msg.get("type")
    if kind == "pad_exclusions":
        try:
            from adapters.terrain_exclusions import shared_terrain_exclusions

            shared_terrain_exclusions(bridge).receive_pads(msg)
        except Exception as exc:
            if not getattr(bridge, "_pad_exclusions_warned", False):
                bridge._pad_exclusions_warned = True
                _emit(bridge, "warn", f"Ignoring unavailable pad exclusions: {exc}")
        return
    if kind == "project_pixel":
        # Answered off the receive loop: waiting for depth must not delay a
        # stop that arrives behind it.
        if send is not None:
            task = loop.create_task(answer_pixel_projection(bridge, msg, loop, send))
            _projections.add(task)
            task.add_done_callback(_projections.discard)
        return
    if kind == "project_pixel_arm":
        _call(bridge, "arm_pixel_projection", msg.get("armed") is True)
        return
    if kind in OPERATOR_COMMAND_TYPES:
        # An operator command: a drone's automatic recovery yields to it
        # before anything else happens (review r4 I1 ruling). Protocol
        # messages (hello_ack on every reconnect) and unknown types are no
        # takeover (review r5 I1).
        _call(
            bridge,
            "note_operator_command",
            kind,
            _starts_exploring(msg)
            or (
                kind == "drive"
                and getattr(getattr(bridge, "exploration", None), "active", False)
                is True
            ),
        )
        # Then, before any validation or early return: a refused or
        # malformed operator command still cancels what the robot does by
        # itself. After the drone's lock-free takeover note, which must not
        # wait for a goal-lock holder (review r6 I1, drone lane).
        note_operator_generation(bridge)
    if not command_matches_map_epoch(bridge, msg):
        _emit(
            bridge,
            "warning",
            "Command rejected: robot map epoch changed or is unavailable",
        )
        return
    if kind == "plan_objective" and _claimable_objective(bridge, msg):
        # A drone refuses an objective before any operator takeover below,
        # so a refused one leaves exploration, an "Explore here" task, the
        # route and its generation as they were.
        with getattr(bridge, "_goal_lock", nullcontext()):
            if not command_matches_map_epoch(bridge, msg):
                _emit(
                    bridge,
                    "warning",
                    "Command rejected: robot map epoch changed during admission",
                )
                return
            reason = _objective_refusal(bridge, msg)
        if reason is not None:
            _emit(bridge, "warning", f"Objective refused: {reason}")
            return
    goal_exploration = getattr(bridge, "goal_exploration", None)
    if goal_exploration is not None and kind in (
        "explore",
        "plan_objective",
        "cancel_goal",
        "stop",
        "body_command",
        "flight_command",
    ):
        # Any operator command supersedes exploring toward a goal.
        goal_exploration.cancel()
    exploration = getattr(bridge, "exploration", None)
    if exploration is None and kind == "explore":
        _emit(
            bridge,
            "warning",
            "Exploration refused: no exploration controller configured",
        )
        return
    if kind == "drive" and not getattr(exploration, "active", False):
        # A drive outside a live exploration session remains an ordinary
        # takeover (including a session awaiting its terminal status).
        if goal_exploration is not None:
            goal_exploration.cancel()
        if exploration is not None:
            _take_exploration_over(bridge, exploration)
    if exploration is not None:
        if kind == "explore":
            if msg.get("enabled") is True:
                coordinator = getattr(exploration, "coordinator", None)
                if coordinator is not None and (
                    not exploration.active
                    or (
                        msg.get("run_id") is not None
                        and msg["run_id"] != getattr(coordinator, "run_id", None)
                    )
                ):
                    try:
                        coordinator.begin_run(
                            msg.get("run_id"), msg.get("participants")
                        )
                    except (ValueError, TypeError) as exc:
                        _emit(bridge, "warning", f"Invalid exploration mission: {exc}")
                        return
                with getattr(bridge, "_goal_lock", nullcontext()):
                    if command_matches_map_epoch(bridge, msg):
                        refusal = getattr(bridge, "exploration_refusal", None)
                        reason = refusal() if callable(refusal) else None
                        if reason is not None:
                            _emit(bridge, "warning", f"Exploration refused: {reason}")
                            return
                        reason = exploration.start()
                        if isinstance(reason, str):
                            _emit(bridge, "warning", f"Exploration refused: {reason}")
                        else:
                            _call(bridge, "prepare_operator_exploration")
                    else:
                        _emit(
                            bridge,
                            "warning",
                            "Command rejected: robot map epoch changed during Explore admission",
                        )
            else:
                _take_exploration_over(bridge, exploration)
        if kind in (
            "plan_objective",
            "cancel_goal",
            "stop",
            "body_command",
        ):
            _take_exploration_over(bridge, exploration)
    if kind == "plan_objective":
        objective = msg.get("objective")
        planner = getattr(bridge, "objective_planner", None)
        claim = getattr(planner, "claim_objective", None)
        execute = getattr(planner, "execute_claimed", None)
        if (
            objective in ("navigate", "return_home")
            and callable(claim)
            and callable(execute)
        ):
            try:
                with getattr(bridge, "_goal_lock", nullcontext()):
                    if not command_matches_map_epoch(bridge, msg):
                        _emit(
                            bridge,
                            "warning",
                            "Command rejected: robot map epoch changed during goal admission",
                        )
                        return
                    # Checked again under the claim's own lock hold: the
                    # takeover above released it.
                    reason = _objective_refusal(bridge, msg)
                    if reason is not None:
                        _emit(bridge, "warning", f"Objective refused: {reason}")
                        return
                    goal = msg.get("goal", {}) if objective == "navigate" else None
                    # Only asked of planners when set, so one without the
                    # option keeps working for ordinary goals.
                    options = (
                        {"explore_if_unknown": True}
                        if msg.get("explore_if_unknown") is True
                        else {}
                    )
                    owned = claim(objective, goal, **options)
                    if options:
                        _call(bridge, "prepare_operator_exploration")
                    noted = getattr(bridge, "objective_claimed", None)
                    if callable(noted):
                        # A drone's adapter flies home differently (§4.2).
                        noted(objective, owned.generation)
            except (TypeError, ValueError) as exc:
                _emit(bridge, "warning", f"Invalid planning objective: {exc}")
                return
            pending = loop.run_in_executor(None, execute, owned)

            def completed(future):
                try:
                    future.result()
                except asyncio.CancelledError:
                    pass
                except Exception as exc:
                    _emit(bridge, "warning", f"Objective planning failed: {exc}")

            pending.add_done_callback(completed)
            return
        if objective in ("return_home", "navigate"):
            fn = getattr(
                bridge,
                "return_home" if objective == "return_home" else "plan_objective",
                None,
            )
            if callable(fn):
                # The epoch check and the call share one lock hold on the
                # worker thread; holding the lock across an await would block
                # the callback that advances the epoch.
                def run_if_current():
                    with getattr(bridge, "_goal_lock", nullcontext()):
                        if not command_matches_map_epoch(bridge, msg):
                            _emit(
                                bridge,
                                "warning",
                                "Command rejected: robot map epoch changed before execution",
                            )
                            return None
                        if objective == "return_home":
                            return fn()
                        return fn(objective, msg.get("goal", {}))

                # The fallbacks return False with no objective planner or a
                # failed plan; None is only the epoch refusal above.
                await _execute_admission(
                    loop,
                    bridge,
                    run_if_current,
                    false_reason=(
                        f"Objective {objective} refused: no objective planner, "
                        "or planning failed"
                    ),
                )
    elif kind == "cancel_goal":
        operator_cancel = getattr(bridge, "operator_cancel_goal", None)
        if callable(operator_cancel):
            operator_cancel()
        else:
            (getattr(bridge, "cancel_goal", None) or bridge.cancel)()
    elif kind == "drive":
        lin, ang = msg.get("linear", 0.0), msg.get("angular", 0.0)
        # Only a drone climbs or descends; ground robots never see `vertical`.
        extra = (
            (msg.get("vertical", 0.0),)
            if getattr(bridge, "drives_vertically", False)
            else ()
        )
        with getattr(bridge, "_goal_lock", nullcontext()):
            if not command_matches_map_epoch(bridge, msg):
                _emit(
                    bridge,
                    "warning",
                    "Command rejected: robot map epoch changed during admission",
                )
                return
            # Only motion is refused: a zero packet (release, hardStop) hovers
            # or ends teleop, and drive() already ignores it when not flying.
            moving = any(float(v or 0.0) != 0.0 for v in (lin, ang, *extra))
            reason = _call(bridge, "drive_refusal") if moving else None
            if isinstance(reason, str):
                _emit(bridge, "warning", f"Takeover motion refused: {reason}")
                return
            if moving:
                _call(exploration, "pause_for_teleop")
            latch = getattr(bridge, "note_drive_command", None)
            if callable(latch):
                latch(lin, ang, *extra)
            bridge.drive(lin, ang, *extra)
            _call(exploration, "note_teleop_packet")
    elif kind == "stop":
        bridge.stop()
    elif kind == "set_mode":
        bridge.mode = msg.get("mode", bridge.mode)
    elif kind == "body_command":
        fn = getattr(bridge, "body_command", None)
        if callable(fn):
            action = msg.get("action", "")
            height = msg.get("height")

            def body_if_current():
                # Check under the lock, then run without it: a body command
                # waits on service replies that the ROS spin thread must
                # process, and that thread also takes _goal_lock. A body
                # action does not use the map, so an epoch advance while it
                # runs changes nothing it depends on.
                with getattr(bridge, "_goal_lock", nullcontext()):
                    if not command_matches_map_epoch(bridge, msg):
                        _emit(
                            bridge,
                            "warning",
                            "Command rejected: robot map epoch changed during goal admission",
                        )
                        return None
                return fn(action, height=height) if height is not None else fn(action)

            await _execute_admission(loop, bridge, body_if_current)
    elif kind == "flight_command":
        fn = getattr(bridge, "flight_command", None)
        if callable(fn):
            action = str(msg.get("action", ""))
            goal = msg.get("goal")

            def flight_if_current():
                # Check and act in one lock hold, so an epoch advance (which
                # takes this lock) cannot come between them. Unlike a body
                # command, a flight command waits on no ROS reply.
                with getattr(bridge, "_goal_lock", nullcontext()):
                    if not command_matches_map_epoch(bridge, msg):
                        _emit(
                            bridge,
                            "warning",
                            "Command rejected: robot map epoch changed during goal admission",
                        )
                        return None
                    return fn(action, goal=goal)

            await _execute_admission(loop, bridge, flight_if_current)


def _ground_station_connected(bridge: Any) -> bool:
    fn = getattr(bridge, "ground_station_connected", None)
    return bool(fn()) if callable(fn) else True


async def _rx(bridge: Any, ws: Any, send: Callable | None = None) -> None:
    loop = asyncio.get_running_loop()
    async for raw in ws:
        try:
            msg = json.loads(raw)
        except ValueError:
            continue
        kind = msg.get("type")
        if kind == "comms_settings":
            # Out-of-band simulator/debug configuration; always applied even
            # when the robot's RF link to the ground station is down.
            _call(bridge, "apply_comms_settings", msg)
            continue
        if kind == "hello_ack":
            continue
        if not _ground_station_connected(bridge):
            continue
        _call(bridge, "note_link_activity")
        await dispatch_command(bridge, msg, loop, send)


async def _tx_state(bridge: Any, send: Callable, cfg: dict[str, Any]) -> None:
    period = 1.0 / float(cfg["rates"]["state_hz"])
    was_connected = True
    while True:
        if _ground_station_connected(bridge):
            was_connected = True
            await send(live_state(bridge))
            _call(bridge, "note_ground_telemetry_sent")
            _call(bridge, "note_link_activity")
        elif was_connected:
            was_connected = False
            _stop_teleop_on_disconnect(bridge)
        await asyncio.sleep(period)


async def _tx_maps(bridge: Any, send: Callable, cfg: dict[str, Any]) -> None:
    rates = cfg["rates"]
    tick = 1.0 / float(rates["state_hz"])
    loop = asyncio.get_running_loop()
    last_settings = 0.0

    async def gated_send(payload: dict[str, Any]) -> None:
        if _ground_station_connected(bridge):
            await send(payload)

    while True:
        now = time.monotonic()
        extra = getattr(bridge, "session_maps_tick", None)
        if callable(extra):
            await extra(now, gated_send, loop)
        if now - last_settings > float(rates.get("settings_period_s", 5.0)):
            last_settings = now
            await _offload(loop, bridge, "refresh_settings")
        await asyncio.sleep(tick)


async def _tx_camera(bridge: Any, send: Callable, cfg: dict[str, Any]) -> None:
    rates = cfg["rates"]
    tick = 1.0 / float(rates["state_hz"])
    loop = asyncio.get_running_loop()
    detect = getattr(bridge, "run_detection", None) or getattr(
        bridge, "process_camera", None
    )
    last_detect = 0.0
    failures = _FailureLog(bridge, "detection")
    buffered: deque[dict[str, Any]] = deque(maxlen=64)
    while True:
        now = time.monotonic()
        if _ground_station_connected(bridge) and buffered:
            while buffered and _ground_station_connected(bridge):
                await send(buffered.popleft())
            bridge._pending_detection_batches = len(buffered)
        if detect is not None and now - last_detect > float(rates["camera_period_s"]):
            # A failing detection or depth projection skips this frame; it
            # does not end the session.
            try:
                await loop.run_in_executor(None, detect)
                detections = _call(bridge, "take_detections")
                failures.clear()
            except Exception as exc:
                failures.note(exc)
                detections = None
            if detections is not None:
                payload = detections_message(bridge.id, bridge.t0, detections, now=now)
                if _ground_station_connected(bridge):
                    while buffered and _ground_station_connected(bridge):
                        await send(buffered.popleft())
                    await send(payload)
                elif detections:
                    buffered.append(payload)
                bridge._pending_detection_batches = len(buffered)
            last_detect = time.monotonic()
        await asyncio.sleep(tick)


# A state tick or detection failing the same way again is logged at most
# this often.
TICK_ERROR_LOG_PERIOD_S = 60.0


class _FailureLog:
    """Rate-limits one session loop's failure warnings by exception type.

    The message may vary from call to call, so the first failure of each type
    is logged with its traceback and repeats at most once per
    TICK_ERROR_LOG_PERIOD_S without it. `clear()` after a success makes the
    next failure a new one.
    """

    def __init__(self, bridge: Any, what: str) -> None:
        self._bridge = bridge
        self._what = what
        self._logged_at: dict[type, float] = {}

    def clear(self) -> None:
        self._logged_at.clear()

    def note(self, exc: Exception) -> None:
        now = time.monotonic()
        last = self._logged_at.get(type(exc))
        if last is None:
            self._logged_at[type(exc)] = now
            _emit(
                self._bridge,
                "warn",
                f"[{self._bridge.id}] {self._what} failed: {exc}\n"
                f"{traceback.format_exc().rstrip()}",
            )
        elif now - last >= TICK_ERROR_LOG_PERIOD_S:
            self._logged_at[type(exc)] = now
            _emit(
                self._bridge,
                "warn",
                f"[{self._bridge.id}] {self._what} still failing: {exc}",
            )


async def _tick_session_state(bridge: Any, cfg: dict[str, Any]) -> None:
    """Run the bridge's `session_state_tick` whether or not the server is reachable.

    ROS 1 topic navigation checks arrival and steers local_planner there, and
    the simulation's tilt retreat advances there. Autonomy carries on out of
    contact, so neither may stall with the connection. A failing tick is
    retried; it does not end the session. Failures are rate-limited by
    exception type, whose message may vary from tick to tick: the first of
    each type is logged with its traceback, repeats at most once per
    TICK_ERROR_LOG_PERIOD_S without it. A successful tick resets this.
    """
    tick = getattr(bridge, "session_state_tick", None)
    if not callable(tick):
        return
    period = 1.0 / float(cfg["rates"]["state_hz"])
    failures = _FailureLog(bridge, "state tick")
    while True:
        try:
            tick()
            # A recovered tick that fails again is a new failure: log it fully.
            failures.clear()
        except Exception as exc:
            failures.note(exc)
        await asyncio.sleep(period)


def _stop_teleop_on_disconnect(bridge: Any) -> None:
    """A dropped connection stops teleop only.

    Autonomous work (exploration, a navigate goal, Return Home, exploring
    toward a goal) carries on out of contact; the operator takes control again
    after the adapter reconnects.
    """
    try:
        _call(bridge, "stop_teleop")
    except Exception:
        pass


async def run_adapter_session(
    bridge: Any,
    ws_url: str,
    *,
    connect: Callable[..., Any] | None = None,
) -> None:
    """Connect, announce, pump, reconnect. `connect` is injectable for tests."""
    cfg = _cfg(bridge)
    if connect is None:
        import websockets

        open_ws = websockets.connect
    else:
        open_ws = connect
    await run_until_first_failure(
        _tick_session_state(bridge, cfg),
        _connect_forever(bridge, ws_url, open_ws, cfg),
    )


async def _connect_forever(
    bridge: Any, ws_url: str, open_ws: Callable[..., Any], cfg: dict[str, Any]
) -> None:
    backoff = RECONNECT_BACKOFF_S
    while True:
        try:
            async with open_ws(ws_url, **websocket_connect_kwargs(cfg)) as ws:
                hello = bridge.hello()
                hello["capabilities"] = list(
                    dict.fromkeys([*hello.get("capabilities", []), "command_ack"])
                )
                bridge._command_drive_active = False
                await ws.send(json.dumps(hello))
                _emit(
                    bridge,
                    "info",
                    f"[{bridge.id}] connected; capabilities={bridge.capabilities()}",
                )
                backoff = RECONNECT_BACKOFF_S
                _call(bridge, "note_link_activity")
                send_lock = asyncio.Lock()

                async def send(payload: dict[str, Any]) -> None:
                    async with send_lock:
                        await ws.send(json.dumps(payload))

                await run_until_first_failure(
                    _rx(bridge, ws, send),
                    _tx_state(bridge, send, cfg),
                    _tx_maps(bridge, send, cfg),
                    _tx_camera(bridge, send, cfg),
                )
        except Exception as exc:
            _emit(
                bridge,
                "warn",
                f"[{bridge.id}] disconnected ({exc}); retrying in {backoff:.0f}s",
            )
            _stop_teleop_on_disconnect(bridge)
            await asyncio.sleep(backoff)
            backoff = next_backoff(backoff)
