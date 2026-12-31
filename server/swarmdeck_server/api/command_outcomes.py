"""Correlated operator admission outcomes, also archived from server stdout.

Accepted means the adapter admitted the command, not that a route succeeded.
A send alone is never reported as acceptance.
"""

import json
from contextvars import ContextVar
from uuid import uuid4

from ..events.logger import events

current_command = ContextVar("operator_command", default=None)
reported_outcome = ContextVar("reported_outcome", default=None)


def command_name(message):
    kind = message.get("type")
    if kind in ("start_explore", "stop_explore", "explore"):
        return (
            "explore"
            if kind == "start_explore" or message.get("enabled")
            else "stop_explore"
        )
    return kind


OPERATOR_COMMANDS = frozenset(
    {
        "drive",
        "explore",
        "plan_objective",
        "stop",
        "stop_all",
        "cancel_goal",
        "set_mode",
        "body_command",
        "flight_command",
        "start_explore",
        "stop_explore",
        "return_home",
    }
)


def record(kind, payload):
    event = events.log(kind, payload) or {"kind": kind, **payload}
    # Independent of whether an operator opened a recording session. sim_trial
    # archives these lines with the harness commands, including refused clicks.
    print("[operator-command] " + json.dumps(event), flush=True)


async def report(robot_id, command_id, command, outcome, reason, **extra):
    from . import state

    result = dict(
        type="command_result",
        robot_id=robot_id,
        command_id=command_id,
        command=command,
        outcome=outcome,
        reason=reason,
        **extra,
    )
    scope = reported_outcome.get()
    if scope is not None and outcome in ("refused", "not_delivered"):
        scope.append(command_id)
    record("command_result", result)
    await state.broadcast(result)


def begin(message, *, record_drive=False):
    command_id = message.get("command_id") or str(uuid4())
    if message.get("type") != "drive" or record_drive:
        record("operator_command", {**message, "command_id": command_id})
    return command_id


def observe_http(command):
    """Keep HTTP 409/502 admissions in the same journal as socket commands."""
    from functools import wraps

    def decorate(handler):
        @wraps(handler)
        async def observed(robot_id, request, *args, **kwargs):
            try:
                body = await request.json()
            except Exception:
                body = {}
            command_id = begin({"type": command, "robot_id": robot_id, "payload": body})
            token = current_command.set(command_id)
            outcome_token = reported_outcome.set([])
            try:
                response = await handler(robot_id, request, *args, **kwargs)
                if (
                    getattr(response, "status_code", 200) >= 400
                    and not reported_outcome.get()
                ):
                    reason = json.loads(response.body).get("error", "command refused")
                    await report(robot_id, command_id, command, "refused", reason)
                elif isinstance(response, dict):
                    response.update(command_id=command_id, outcome="sent")
                return response
            except Exception as exc:
                if not reported_outcome.get():
                    await report(robot_id, command_id, command, "refused", str(exc))
                raise
            finally:
                current_command.reset(token)
                reported_outcome.reset(outcome_token)

        return observed

    return decorate
