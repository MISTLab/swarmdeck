"""Robot teleoperation, navigation commands, body controls & perception inspection routes.

Provides clean REST endpoints for:
- Direct velocity driving (/api/robot/{id}/drive)
- Navigation goals and cancelation (/api/robot/{id}/goal, /cancel, /stop)
- Navigation goals from a click on the camera view (/api/robot/{id}/camera_goal)
- Quadruped body / posture commands (/api/robot/{id}/body)
- Camera & vision inspection (/api/robot/{id}/vision)
- Object detections and review snapshot (/api/detections)
"""

from __future__ import annotations

import asyncio
import math
from typing import Any

from fastapi import Request
from fastapi.responses import JSONResponse


from . import state
from .command_outcomes import observe_http


@observe_http("drive")
async def post_robot_drive(robot_id: str, request: Request) -> Any:
    try:
        body = await request.json()
    except Exception:
        body = {}

    linear = max(-0.8, min(0.8, float(body.get("linear", 0.0))))
    angular = max(-1.5, min(1.5, float(body.get("angular", 0.0))))
    duration = max(0.0, min(60.0, float(body.get("duration", 0.0))))

    robot = state.registry.robots.get(robot_id)
    if not robot:
        return JSONResponse({"error": f"Robot '{robot_id}' not found"}, status_code=404)
    from .map_routes import robot_command_error

    error = robot_command_error(robot_id) if linear or angular else None
    if error:
        return JSONResponse({"error": error}, status_code=409)

    sent = await state.registry.send(
        robot_id,
        {"type": "drive", "linear": linear, "angular": angular, **state.stamps()},
    )
    if not sent:
        return JSONResponse(
            {"error": f"Failed to send drive to '{robot_id}'"}, status_code=502
        )

    robot.goal = None
    state.events.log(
        "agent_drive",
        {
            "robot_id": robot_id,
            "linear": linear,
            "angular": angular,
            "duration": duration,
        },
    )

    if duration > 0.0 and (linear != 0.0 or angular != 0.0):

        async def _auto_stop(rid: str, delay: float):
            await asyncio.sleep(delay)
            await state.registry.send(
                rid,
                {"type": "drive", "linear": 0.0, "angular": 0.0, **state.stamps()},
            )
            state.events.log("agent_drive_stop", {"robot_id": rid})

        asyncio.create_task(_auto_stop(robot_id, duration))

    return {
        "ok": True,
        "robot_id": robot_id,
        "linear": linear,
        "angular": angular,
        "duration": duration,
    }


@observe_http("plan_objective")
async def post_robot_goal(robot_id: str, request: Request) -> Any:
    try:
        body = await request.json()
    except Exception:
        return JSONResponse({"error": "Invalid JSON body"}, status_code=400)
    if "x" not in body or "y" not in body:
        return JSONResponse({"error": "'x' and 'y' required"}, status_code=400)
    if refusal := navigation_goal_refusal(robot_id):
        return refusal
    goal = {
        "x": float(body["x"]),
        "y": float(body["y"]),
        "yaw": float(body.get("yaw", 0.0)),
    }
    if "z" in body:
        goal["z"] = float(body["z"])
    return await send_navigation_goal(
        robot_id, goal, explore_if_unknown=body.get("explore_if_unknown") is True
    )


def navigation_goal_refusal(robot_id: str) -> JSONResponse | None:
    """Why this robot cannot take a navigation goal now, or None."""
    robot = state.registry.robots.get(robot_id)
    if robot is None:
        return JSONResponse({"error": f"Robot '{robot_id}' not found"}, status_code=404)
    from .map_routes import robot_command_error

    if error := robot_command_error(robot_id):
        return JSONResponse({"error": error}, status_code=409)
    if not state.registry.can(robot_id, "plan_objective"):
        return JSONResponse(
            {"error": f"Robot '{robot_id}' does not support plan_objective"},
            status_code=409,
        )
    return None


async def send_navigation_goal(
    robot_id: str,
    goal: dict[str, float],
    *,
    explore_if_unknown: bool,
    taken_goal: dict[str, float] | None = None,
) -> Any:
    """Refuse a goal another robot holds, else send it as `navigate`.

    `taken_goal` is `goal` in the shared world frame that `state.goal_taken`
    compares in; it defaults to `goal` itself.
    """
    taken_by = state.goal_taken(
        goal if taken_goal is None else taken_goal, exclude=robot_id
    )
    if taken_by:
        return JSONResponse(
            {"error": f"Goal position is already occupied/assigned to {taken_by}"},
            status_code=409,
        )
    from .objective_commands import send_objective

    if not await send_objective(
        state.registry,
        robot_id,
        "navigate",
        goal,
        explore_if_unknown=explore_if_unknown,
    ):
        return JSONResponse(
            {"error": f"Failed to send navigation goal to {robot_id}"},
            status_code=502,
        )
    state.events.log("agent_goal", {"robot_id": robot_id, "goal": goal})
    return {"ok": True, "robot_id": robot_id, "goal": goal}


NO_DEPTH_AT_CLICK = "No depth at that point"
DEPTH_STARTING_AT_CLICK = "Depth camera starting, try again"
WALL_AT_CLICK = "Click the floor, not a wall"
# A hit this far above the robot's floor is a wall or an object, not floor.
WALL_HIT_HEIGHT_M = 0.3
# A wall goal is backed off toward the robot by its footprint half-diagonal
# plus this clearance...
WALL_CLEARANCE_M = 0.2
# ...and refused if that leaves it nearer the robot than this.
WALL_GOAL_MIN_DISTANCE_M = 0.5


@observe_http("plan_objective")
async def post_robot_camera_goal(robot_id: str, request: Request) -> Any:
    """Send the robot to a goal under a click on its camera view.

    `u` and `v` are the click as fractions of the video frame (letterbox
    removed). The robot projects the click through its depth camera. Ground
    robots use the navigation ground (no `z`); drones use a 3D goal above a
    surface or backed off from a wall. Both follow /api/robot/{id}/goal rules.
    """
    try:
        body = await request.json()
    except Exception:
        return JSONResponse({"error": "Invalid JSON body"}, status_code=400)
    try:
        u, v = float(body["u"]), float(body["v"])
    except (KeyError, TypeError, ValueError):
        return JSONResponse({"error": "'u' and 'v' required"}, status_code=400)
    if not all(math.isfinite(value) and 0.0 <= value <= 1.0 for value in (u, v)):
        return JSONResponse(
            {"error": "'u' and 'v' must lie within the video frame (0..1)"},
            status_code=400,
        )
    if refusal := navigation_goal_refusal(robot_id):
        return refusal
    if not state.registry.can(robot_id, "project_pixel"):
        return JSONResponse(
            {"error": f"Robot '{robot_id}' cannot place goals from its camera"},
            status_code=409,
        )
    from .pixel_projection import DEPTH_STARTING, ProjectionUndelivered, project_pixel

    try:
        point, reason = await project_pixel(state.registry, robot_id, u, v)
    except ProjectionUndelivered:
        return JSONResponse(
            {"error": f"Failed to send camera goal request to {robot_id}"},
            status_code=502,
        )
    except asyncio.TimeoutError:
        return JSONResponse(
            {"error": f"{robot_id} did not answer the camera goal request"},
            status_code=504,
        )
    if point is None:
        return JSONResponse(
            {
                "error": (
                    DEPTH_STARTING_AT_CLICK
                    if reason == DEPTH_STARTING
                    else NO_DEPTH_AT_CLICK
                ),
                "reason": reason,
            },
            status_code=422,
        )
    robot = state.registry.robots.get(robot_id)
    if robot is None:
        # Discarded while its answer was awaited.
        return JSONResponse({"error": f"Robot '{robot_id}' not found"}, status_code=404)
    if state.registry.can(robot_id, "flight"):
        goal, reason = drone_camera_goal(point)
        if goal is None:
            return JSONResponse(
                {"error": drone_camera_refusal(reason, point), "reason": reason},
                status_code=422,
            )
    else:
        goal = camera_goal(point, robot.pose, footprint_half_diagonal(robot))
    if goal is None:
        return JSONResponse({"error": WALL_AT_CLICK, "reason": "wall"}, status_code=422)
    return await send_navigation_goal(
        robot_id,
        goal,
        explore_if_unknown=body.get("explore_if_unknown") is True,
        # The point is in the robot's own navigation frame.
        taken_goal=(
            goal
            if robot.coordinate_frame == "merged"
            else state.map_service.robot_to_world(robot_id, goal)
        ),
    )


def footprint_half_diagonal(robot) -> float:
    """How far the chassis reaches from the robot's origin, metres."""
    corners = [math.hypot(float(x), float(y)) for x, y in (robot.footprint or ())]
    return max(corners) if corners else float(robot.footprint_radius)


def camera_goal(
    point: dict[str, float], pose: dict[str, Any], half_diagonal: float
) -> dict[str, float] | None:
    """The goal for a projected click, heading from the robot's pose toward it.

    A floor hit is the goal as it is. A hit more than WALL_HIT_HEIGHT_M above
    the robot's floor is a wall or an object, so the goal is backed off along
    the robot-to-point line by the footprint half-diagonal plus
    WALL_CLEARANCE_M; None when that leaves less than WALL_GOAL_MIN_DISTANCE_M,
    or when there is no pose to back off toward.
    """
    try:
        here_x, here_y = float(pose["x"]), float(pose["y"])
    except (KeyError, TypeError, ValueError):
        here_x = here_y = math.nan
    dx, dy = point["x"] - here_x, point["y"] - here_y
    yaw = math.atan2(dy, dx)
    if not math.isfinite(yaw):
        yaw = 0.0
    x, y = point["x"], point["y"]
    if point.get("height", 0.0) > WALL_HIT_HEIGHT_M:
        distance = math.hypot(dx, dy)
        if not math.isfinite(distance):
            return None
        kept = distance - (half_diagonal + WALL_CLEARANCE_M)
        if kept < WALL_GOAL_MIN_DISTANCE_M:
            return None
        x, y = here_x + dx * kept / distance, here_y + dy * kept / distance
    return {"x": x, "y": y, "yaw": yaw}


DRONE_CAMERA_REFUSALS = {
    "no_height": "No height at the click",
    "too_close": "Too close to what you clicked",
    "no_safe_height": "No safe height there",
    # The adapter's flight state: landed, or busy taking off, landing or
    # flying home (its own words in `camera_goal_refusal`).
    "not_flying": "Landed: take off first",
    "busy": "The drone is busy",
}


def drone_camera_refusal(reason: str, point: dict[str, Any]) -> str:
    """The operator's message for a refused drone camera goal."""
    text = point.get("camera_goal_refusal")
    if reason == "busy" and isinstance(text, str) and text.strip():
        text = text.strip()
        return text[0].upper() + text[1:]
    return DRONE_CAMERA_REFUSALS[reason]


def drone_camera_goal(
    point: dict[str, Any],
) -> tuple[dict[str, float] | None, str | None]:
    """Validate the adapter's map-qualified goal, never recompute its position.

    Only the adapter can classify the surface and sample the height band and
    ceiling at the backed-off XY. Old adapters without that answer fail closed.
    The flight state outranks the geometry: a landed or busy drone says so.
    """
    if point.get("camera_goal_reason") in ("not_flying", "busy"):
        return None, point["camera_goal_reason"]
    try:
        if not math.isfinite(float(point["z"])):
            return None, "no_height"
    except (KeyError, TypeError, ValueError, OverflowError):
        return None, "no_height"
    if point.get("camera_goal_reason") == "too_close":
        return None, "too_close"
    if point.get("camera_goal_reason"):
        return None, "no_safe_height"
    try:
        goal = {key: float(point["camera_goal"][key]) for key in ("x", "y", "z", "yaw")}
    except (KeyError, TypeError, ValueError, OverflowError):
        return None, "no_safe_height"
    if not all(math.isfinite(v) for v in goal.values()):
        return None, "no_safe_height"
    return goal, None


async def post_robot_cancel(robot_id: str) -> Any:
    robot = state.registry.robots.get(robot_id)
    if not robot:
        return JSONResponse({"error": f"Robot '{robot_id}' not found"}, status_code=404)

    sent = await state.registry.send(
        robot_id, {"type": "cancel_goal", **state.stamps()}
    )
    if sent:
        robot.goal = None
        robot.global_planned_path = []
        robot.local_planned_path = []
        robot.planned_path = []
        if robot.nav_status == "active":
            robot.nav_status = "cancelled"

    state.events.log("agent_cancel", {"robot_id": robot_id})
    return {"ok": True, "robot_id": robot_id}


async def post_robot_stop(robot_id: str) -> Any:
    if robot_id == "all":
        targets = list(state.registry.robots.keys())
    else:
        if robot_id not in state.registry.robots:
            return JSONResponse(
                {"error": f"Robot '{robot_id}' not found"}, status_code=404
            )
        targets = [robot_id]

    undelivered = []
    for rid in targets:
        if state.registry.can(rid, "flight"):
            # A drone's cancel does not end a return home or a landing; its
            # stop hovers it in place, as Stop All does (drone scout §4).
            messages = [{"type": "stop", **state.stamps()}]
        else:
            messages = [
                {"type": "cancel_goal", **state.stamps()},
                {"type": "drive", "linear": 0.0, "angular": 0.0, **state.stamps()},
            ]
        delivered = await state.send_stop(rid, messages)
        if not delivered:
            undelivered.append(rid)
        r = state.registry.robots.get(rid)
        if r:
            r.goal = None
            r.planned_path = []
            if r.nav_status == "active":
                r.nav_status = "cancelled"

    state.events.log("agent_stop", {"targets": targets})
    await state.report_undelivered_stops(undelivered)
    return {"ok": True, "stopped": targets, "undelivered": sorted(undelivered)}


async def post_robot_body(robot_id: str, request: Request) -> Any:
    try:
        body = await request.json()
    except Exception:
        return JSONResponse({"error": "Invalid JSON body"}, status_code=400)

    action = str(body.get("action", ""))
    if action not in (
        "claim",
        "release",
        "sit",
        "stand",
        "damping",
        "lie_to_stand",
        "lock_stand",
        "walk_mode",
        "run_mode",
        "wave",
        "set_height",
    ):
        return JSONResponse(
            {"error": f"Unknown body action '{action}'"}, status_code=400
        )

    robot = state.registry.robots.get(robot_id)
    if not robot:
        return JSONResponse({"error": f"Robot '{robot_id}' not found"}, status_code=404)
    from .map_routes import robot_command_error

    error = robot_command_error(robot_id)
    if error:
        return JSONResponse({"error": error}, status_code=409)

    msg: dict[str, Any] = {"type": "body_command", "action": action, **state.stamps()}
    if "height" in body:
        try:
            msg["height"] = float(body["height"])
        except (ValueError, TypeError):
            pass

    sent = await state.registry.send(robot_id, msg)
    state.events.log("agent_body", {"robot_id": robot_id, "action": action})
    return {"ok": sent, "robot_id": robot_id, "action": action}


async def get_robot_vision(robot_id: str) -> Any:
    robot = state.registry.robots.get(robot_id)
    if not robot:
        return JSONResponse({"error": f"Robot '{robot_id}' not found"}, status_code=404)

    # Retrieve live tracks for this robot
    tracks = [d for d in state._detections.values() if d.get("robot_id") == robot_id]

    return {
        "robot_id": robot_id,
        "robot_type": robot.robot_type,
        "pose": robot.pose,
        # JPEG preview ingestion is retired; retain the CLI response shape.
        "camera_streaming": False,
        "frame_age_ms": None,
        "frame_seq": None,
        "tracks": tracks,
    }


async def get_all_detections() -> Any:
    snap = state.review_store.snapshot()
    return {
        "tracks": list(state._detections.values()),
        "proposals": snap.get("proposals", []),
        "entities": snap.get("entities", []),
        "ignored": snap.get("ignored", []),
    }
