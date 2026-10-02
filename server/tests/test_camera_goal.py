"""A click on a robot's camera view becomes that robot's navigation goal.

The robot projects the click (`project_pixel` -> `pixel_projection`); the
backend then applies the same rules as /api/robot/{id}/goal.
"""

import asyncio
import math

import pytest
from fastapi.testclient import TestClient

from swarmdeck_server.api import map_routes, pixel_projection, state
from swarmdeck_server.api.adapter_socket import handle_adapter_message
from swarmdeck_server.api.app import app
from swarmdeck_server.api.gui_socket import handle_gui_message
from swarmdeck_server.fleet.registry import Registry

CAMERA_GOAL_CAPS = ["navigate", "plan_objective", "camera", "project_pixel"]


class AdapterSocket:
    """An adapter connection that answers `project_pixel` with `point`."""

    def __init__(self, robot_id, point=None, answer=True, answer_as=None, reason=None):
        self.robot_id = robot_id
        self.point = point
        self.reason = reason
        self.answer = answer
        # The socket the answer claims to arrive on; another robot's socket
        # models an answer from a connection that does not own this robot.
        self.answer_as = answer_as
        self.messages = []

    async def send_json(self, message):
        self.messages.append(message)
        if message["type"] == "project_pixel" and self.answer:
            reply = {
                "type": "pixel_projection",
                "robot_id": self.robot_id,
                "request_id": message["request_id"],
                "point": self.point,
                "reason": self.reason,
            }
            asyncio.get_running_loop().create_task(
                handle_adapter_message(reply, self.answer_as or self)
            )

    def types(self):
        return [message["type"] for message in self.messages]


@pytest.fixture
def fleet(monkeypatch):
    monkeypatch.delenv("SWARMDECK_MISSION_ID", raising=False)
    registry = Registry(command_guard=map_routes.command_guard)
    monkeypatch.setattr(state, "registry", registry)
    monkeypatch.setattr(map_routes, "registry", registry)
    monkeypatch.setattr(state, "_gui_clients", set())
    monkeypatch.setattr(state.events, "log", lambda *args, **kw: None)
    monkeypatch.setattr(state.map_service, "transforms", {})

    def connect(robot_id, socket, capabilities=CAMERA_GOAL_CAPS, frame="merged"):
        registry.hello(
            {
                "robot_id": robot_id,
                "coordinate_frame": frame,
                "capabilities": capabilities,
            },
            socket,
        )
        registry.update_state(
            {"robot_id": robot_id, "pose": {"x": 1.0, "y": 1.0, "yaw": 0.0}}
        )
        return socket

    return registry, connect


def camera_goal(robot_id="r0", **body):
    return TestClient(app).post(
        f"/api/robot/{robot_id}/camera_goal", json={"u": 0.25, "v": 0.75, **body}
    )


def test_a_click_with_depth_sends_the_robot_to_the_projected_ground_point(fleet):
    registry, connect = fleet
    socket = connect("r0", AdapterSocket("r0", point={"x": 4.0, "y": 5.0}))

    response = camera_goal(explore_if_unknown=True)

    assert response.status_code == 200
    request, command = socket.messages
    assert request["type"] == "project_pixel"
    assert (request["u"], request["v"]) == (0.25, 0.75)
    assert command["type"] == "plan_objective"
    assert command["objective"] == "navigate"
    assert command["explore_if_unknown"] is True
    # On the navigation ground (no z), heading from the robot at (1, 1).
    assert command["goal"] == {
        "x": 4.0,
        "y": 5.0,
        "yaw": pytest.approx(math.atan2(4.0, 3.0)),
    }
    assert response.json()["goal"] == command["goal"]
    assert registry.robots["r0"].goal == command["goal"]
    assert pixel_projection._pending == {}


def test_a_local_frame_click_is_checked_against_other_goals_in_the_world_frame(fleet):
    """The camera point is in the robot's navigation frame, which is not the
    shared frame `goal_taken` compares in. robot_0's frame sits 10 m east of
    the world origin, so its local (4, 5) is world (14, 5)."""
    registry, connect = fleet
    socket = connect(
        "r0", AdapterSocket("r0", point={"x": 4.0, "y": 5.0}), frame="local"
    )
    state.map_service.set_transform("r0", 10.0, 0.0, 0.0)
    connect("r1", AdapterSocket("r1"))

    # A goal at world (4.1, 5) is 10 m away from this click: not a duplicate.
    registry.robots["r1"].goal = {"x": 4.1, "y": 5.0}
    accepted = camera_goal()
    assert accepted.status_code == 200
    # The robot is still sent its own-frame point.
    assert socket.messages[-1]["goal"]["x"] == 4.0

    # A goal at world (14.2, 5.1) is the same place.
    registry.robots["r0"].goal = None
    registry.robots["r1"].goal = {"x": 14.2, "y": 5.1}
    refused = camera_goal()
    assert refused.status_code == 409
    assert "already occupied/assigned to r1" in refused.json()["error"]
    assert socket.types() == ["project_pixel", "plan_objective", "project_pixel"]


def test_a_floor_hit_is_the_goal_as_projected(fleet):
    _, connect = fleet
    socket = connect(
        "r0", AdapterSocket("r0", point={"x": 5.0, "y": 1.0, "height": 0.25})
    )

    assert camera_goal().status_code == 200
    assert socket.messages[-1]["goal"] == {"x": 5.0, "y": 1.0, "yaw": 0.0}


def test_a_wall_hit_is_backed_off_toward_the_robot(fleet):
    """From the robot at (1, 1), 4 m to a wall: back off 0.3 m (radius) + 0.2 m."""
    _, connect = fleet
    socket = connect(
        "r0", AdapterSocket("r0", point={"x": 5.0, "y": 1.0, "height": 1.2})
    )

    assert camera_goal().status_code == 200
    goal = socket.messages[-1]["goal"]
    assert goal == {"x": pytest.approx(4.5), "y": pytest.approx(1.0), "yaw": 0.0}


def test_a_wall_backoff_uses_the_footprint_half_diagonal(fleet):
    registry, connect = fleet
    socket = connect(
        "r0", AdapterSocket("r0", point={"x": 1.0, "y": 5.0, "height": 0.8})
    )
    registry.robots["r0"].footprint = [[0.5, 0.3], [0.5, -0.3], [-0.4, -0.3]]

    assert camera_goal().status_code == 200
    goal = socket.messages[-1]["goal"]
    kept = 4.0 - (math.hypot(0.5, 0.3) + 0.2)
    assert goal["x"] == pytest.approx(1.0)
    assert goal["y"] == pytest.approx(1.0 + kept)
    assert goal["yaw"] == pytest.approx(math.pi / 2)


def test_a_wall_too_close_to_back_off_from_is_refused(fleet):
    _, connect = fleet
    socket = connect(
        "r0", AdapterSocket("r0", point={"x": 1.9, "y": 1.0, "height": 0.6})
    )

    response = camera_goal()

    assert response.status_code == 422
    assert response.json() == {"error": "Click the floor, not a wall", "reason": "wall"}
    assert socket.types() == ["project_pixel"]


def test_no_depth_at_the_click_sends_nothing(fleet):
    _, connect = fleet
    socket = connect("r0", AdapterSocket("r0", point=None))

    response = camera_goal()

    assert response.status_code == 422
    assert response.json()["error"] == "No depth at that point"
    assert socket.types() == ["project_pixel"]


@pytest.mark.parametrize("reason", ["no_depth", "stale_depth", "no_tf", None])
def test_every_other_reason_reads_as_no_depth(fleet, reason):
    _, connect = fleet
    connect("r0", AdapterSocket("r0", point=None, reason=reason))

    response = camera_goal()

    assert response.status_code == 422
    assert response.json() == {"error": "No depth at that point", "reason": reason}


def test_a_depth_camera_still_starting_asks_to_try_again(fleet):
    _, connect = fleet
    socket = connect("r0", AdapterSocket("r0", point=None, reason="depth_starting"))

    response = camera_goal()

    assert response.status_code == 422
    assert response.json()["error"] == "Depth camera starting, try again"
    assert socket.types() == ["project_pixel"]


def test_a_goal_another_robot_holds_is_refused_as_on_the_map(fleet):
    registry, connect = fleet
    socket = connect("r0", AdapterSocket("r0", point={"x": 4.0, "y": 5.0}))
    connect("r1", AdapterSocket("r1"))
    registry.robots["r1"].goal = {"x": 4.2, "y": 5.1}

    response = camera_goal()

    assert response.status_code == 409
    assert "already occupied/assigned to r1" in response.json()["error"]
    assert socket.types() == ["project_pixel"]


def test_a_robot_that_cannot_project_is_not_asked(fleet):
    _, connect = fleet
    socket = connect(
        "r0",
        AdapterSocket("r0", point={"x": 4.0, "y": 5.0}),
        capabilities=["navigate", "plan_objective", "camera"],
    )

    response = camera_goal()

    assert response.status_code == 409
    assert "cannot place goals from its camera" in response.json()["error"]
    assert socket.messages == []


def test_the_goal_rules_apply_before_the_robot_is_asked(fleet, monkeypatch):
    _, connect = fleet
    socket = connect(
        "r0",
        AdapterSocket("r0", point={"x": 4.0, "y": 5.0}),
        capabilities=["navigate", "camera", "project_pixel"],
    )

    no_planner = camera_goal()
    monkeypatch.setattr(
        map_routes, "robot_command_error", lambda robot_id: "map reset in progress"
    )
    blocked = camera_goal()

    assert no_planner.status_code == 409
    assert "does not support plan_objective" in no_planner.json()["error"]
    assert blocked.status_code == 409
    assert blocked.json()["error"] == "map reset in progress"
    assert camera_goal("ghost").status_code == 404
    assert socket.messages == []


@pytest.mark.parametrize(
    "body", [{"u": 1.2, "v": 0.5}, {"u": 0.5}, {"u": "left", "v": 0.5}]
)
def test_a_click_outside_the_video_frame_is_rejected(fleet, body):
    _, connect = fleet
    socket = connect("r0", AdapterSocket("r0", point={"x": 4.0, "y": 5.0}))

    response = TestClient(app).post("/api/robot/r0/camera_goal", json=body)

    assert response.status_code == 400
    assert socket.messages == []


def test_an_answer_from_a_socket_that_does_not_own_the_robot_is_ignored(
    fleet, monkeypatch
):
    _, connect = fleet
    impostor = connect("r1", AdapterSocket("r1"))
    socket = connect(
        "r0", AdapterSocket("r0", point={"x": 4.0, "y": 5.0}, answer_as=impostor)
    )
    monkeypatch.setattr(pixel_projection, "PROJECTION_TIMEOUT_S", 0.05)

    response = camera_goal()

    assert response.status_code == 504
    assert socket.types() == ["project_pixel"]
    assert pixel_projection._pending == {}


def test_a_robot_that_never_answers_times_out(fleet, monkeypatch):
    _, connect = fleet
    socket = connect("r0", AdapterSocket("r0", answer=False))
    monkeypatch.setattr(pixel_projection, "PROJECTION_TIMEOUT_S", 0.05)

    response = camera_goal()

    assert response.status_code == 504
    assert socket.types() == ["project_pixel"]


def test_camera_goal_mode_arms_only_robots_that_can_project(fleet):
    _, connect = fleet
    camera = connect("r0", AdapterSocket("r0"))
    plain = connect(
        "r1", AdapterSocket("r1"), capabilities=["navigate", "plan_objective"]
    )

    for robot_id in ("r0", "r1"):
        asyncio.run(
            handle_gui_message(
                {"type": "arm_camera_goal", "robot_id": robot_id, "armed": True}
            )
        )
    asyncio.run(
        handle_gui_message(
            {"type": "arm_camera_goal", "robot_id": "r0", "armed": False}
        )
    )

    assert [(m["type"], m["armed"]) for m in camera.messages] == [
        ("project_pixel_arm", True),
        ("project_pixel_arm", False),
    ]
    assert plain.messages == []


# ------------------------------------------- /api/robot/{id}/goal, unchanged


def robot_goal(robot_id="r0", **body):
    return TestClient(app).post(f"/api/robot/{robot_id}/goal", json=body)


def test_robot_goal_sends_the_goal_as_given(fleet):
    registry, connect = fleet
    socket = connect("r0", AdapterSocket("r0"))

    response = robot_goal(x=2.0, y=-3.0, yaw=0.5, z=1.25, explore_if_unknown=True)

    assert response.status_code == 200
    (command,) = socket.messages
    assert command["objective"] == "navigate"
    assert command["goal"] == {"x": 2.0, "y": -3.0, "yaw": 0.5, "z": 1.25}
    assert command["explore_if_unknown"] is True
    assert response.json() == {
        "ok": True,
        "robot_id": "r0",
        "goal": command["goal"],
        "command_id": command["request_id"],
        "outcome": "sent",
    }
    assert registry.robots["r0"].goal == command["goal"]


def test_robot_goal_defaults_yaw_and_leaves_z_out(fleet):
    _, connect = fleet
    socket = connect("r0", AdapterSocket("r0"))

    assert robot_goal(x=2.0, y=-3.0).status_code == 200
    (command,) = socket.messages
    assert command["goal"] == {"x": 2.0, "y": -3.0, "yaw": 0.0}
    assert "explore_if_unknown" not in command


def test_robot_goal_compares_its_goal_as_given_with_other_goals(fleet):
    """Unchanged: the posted goal is compared without conversion."""
    registry, connect = fleet
    socket = connect("r0", AdapterSocket("r0"), frame="local")
    state.map_service.set_transform("r0", 10.0, 0.0, 0.0)
    connect("r1", AdapterSocket("r1"))
    registry.robots["r1"].goal = {"x": 2.2, "y": -3.1}

    response = robot_goal(x=2.0, y=-3.0)

    assert response.status_code == 409
    assert "already occupied/assigned to r1" in response.json()["error"]
    assert socket.messages == []


def test_a_robot_discarded_while_its_answer_is_awaited_is_not_found(fleet):
    registry, connect = fleet

    class Discarding(AdapterSocket):
        async def send_json(self, message):
            await super().send_json(message)
            # Gone from the fleet; its answer is already on the way.
            registry.robots.pop("r0")

    connect("r0", Discarding("r0", point={"x": 4.0, "y": 5.0}))

    response = camera_goal()

    assert response.status_code == 404


def test_a_late_answer_after_the_timeout_is_ignored(fleet, monkeypatch):
    registry, connect = fleet
    socket = connect("r0", AdapterSocket("r0", answer=False))
    monkeypatch.setattr(pixel_projection, "PROJECTION_TIMEOUT_S", 0.05)

    async def run():
        from swarmdeck_server.api.teleop_routes import post_robot_camera_goal

        class Request:
            async def json(self):
                return {"u": 0.5, "v": 0.5}

        response = await post_robot_camera_goal("r0", Request())
        assert response.status_code == 504
        (request,) = socket.messages
        await handle_adapter_message(
            {
                "type": "pixel_projection",
                "robot_id": "r0",
                "request_id": request["request_id"],
                "point": {"x": 4.0, "y": 5.0},
            },
            socket,
        )

    asyncio.run(run())
    assert socket.types() == ["project_pixel"]
    assert registry.robots["r0"].goal is None
    assert pixel_projection._pending == {}


@pytest.mark.parametrize("flight", [True, False])
@pytest.mark.parametrize(
    "point,drone_goal,ground_goal",
    [
        (
            {"x": 5.0, "y": 1.0, "z": -4.0, "height": -5.175},
            {"x": 4.5, "y": 1.0, "z": -2.925, "yaw": 0.0},
            {"x": 5.0, "y": 1.0, "yaw": 0.0},
        ),
        (
            {"x": 5.0, "y": 1.0, "z": 1.5, "height": 0.325},
            {"x": 4.5, "y": 1.0, "z": 1.5, "yaw": 0.0},
            {"x": 4.5, "y": 1.0, "yaw": 0.0},
        ),
        # z is independent of the optional floor-relative height.
        (
            {"x": 5.0, "y": 1.0, "z": -4.0},
            {"x": 4.5, "y": 1.0, "z": -2.925, "yaw": 0.0},
            {"x": 5.0, "y": 1.0, "yaw": 0.0},
        ),
    ],
)
def test_camera_projection_height_is_used_only_for_flight(
    fleet, flight, point, drone_goal, ground_goal
):
    registry, connect = fleet
    socket = connect(
        "r0",
        AdapterSocket("r0", point={**point, "camera_goal": drone_goal}),
        capabilities=[*CAMERA_GOAL_CAPS, *(["flight"] if flight else [])],
    )
    registry.robots["r0"].pose["z"] = 1.3
    response = camera_goal(explore_if_unknown=True)
    assert response.status_code == 200
    command = socket.messages[-1]
    assert command["type"] == "plan_objective"
    assert command["objective"] == "navigate"
    assert command["explore_if_unknown"] is True
    assert command["goal"] == (drone_goal if flight else ground_goal)
    assert registry.robots["r0"].goal == command["goal"]


@pytest.mark.parametrize("z", [None, "bad", float("nan"), float("inf"), -float("inf")])
def test_a_drone_camera_goal_without_finite_height_is_refused(fleet, z):
    registry, connect = fleet
    socket = connect(
        "r0",
        AdapterSocket("r0", point={"x": 5.0, "y": 1.0, "z": z}),
        capabilities=[*CAMERA_GOAL_CAPS, "flight"],
    )
    registry.robots["r0"].pose["z"] = 1.3
    response = camera_goal()
    assert response.status_code == 422
    assert response.json() == {"error": "No height at the click", "reason": "no_height"}
    assert socket.types() == ["project_pixel"]


@pytest.mark.parametrize(
    "extra,reason,message",
    [
        ({}, "no_safe_height", "No safe height there"),
        (
            {"camera_goal_reason": "too_close"},
            "too_close",
            "Too close to what you clicked",
        ),
        (
            {"camera_goal_reason": "no_safe_height"},
            "no_safe_height",
            "No safe height there",
        ),
        (
            {"camera_goal": {"x": 4, "y": 1, "yaw": 0}},
            "no_safe_height",
            "No safe height there",
        ),
        (
            {"camera_goal": {"x": 4, "y": 1, "z": float("nan"), "yaw": 0}},
            "no_safe_height",
            "No safe height there",
        ),
        (
            {"camera_goal": {"x": float("inf"), "y": 1, "z": 1.3, "yaw": 0}},
            "no_safe_height",
            "No safe height there",
        ),
        (
            {"camera_goal_reason": "not_flying"},
            "not_flying",
            "Landed: take off first",
        ),
        # The flight state outranks the geometry: no z from a landed drone.
        (
            {"camera_goal_reason": "not_flying", "z": None},
            "not_flying",
            "Landed: take off first",
        ),
        (
            {
                "camera_goal_reason": "busy",
                "camera_goal_refusal": "the drone is returning home",
            },
            "busy",
            "The drone is returning home",
        ),
        ({"camera_goal_reason": "busy"}, "busy", "The drone is busy"),
        (
            {"camera_goal_reason": "busy", "camera_goal_refusal": 7},
            "busy",
            "The drone is busy",
        ),
    ],
)
def test_drone_camera_refusals_have_specific_bodies(fleet, extra, reason, message):
    _, connect = fleet
    socket = connect(
        "r0",
        AdapterSocket("r0", point={"x": 5, "y": 1, "z": 0.6, **extra}),
        capabilities=[*CAMERA_GOAL_CAPS, "flight"],
    )
    response = camera_goal()
    assert response.status_code == 422
    assert response.json() == {"error": message, "reason": reason}
    assert socket.types() == ["project_pixel"]


@pytest.mark.parametrize(
    "separation,status", [(1.0, 200), (-1.0, 200), (0.999, 409), (-0.999, 409)]
)
def test_drone_camera_goal_taken_compares_vertical_separation(
    fleet, separation, status
):
    registry, connect = fleet
    goal = {"x": 4.5, "y": 1.0, "z": 3.0 + separation, "yaw": 0.0}
    socket = connect(
        "r0",
        AdapterSocket("r0", point={"x": 5, "y": 1, "z": 0, "camera_goal": goal}),
        capabilities=[*CAMERA_GOAL_CAPS, "flight"],
    )
    connect("r1", AdapterSocket("r1"))
    registry.robots["r1"].goal = {"x": 4.5, "y": 1.0, "z": 3.0}
    response = camera_goal()
    assert response.status_code == status
    if status == 200:
        assert socket.messages[-1]["goal"] == goal
    else:
        assert response.json() == {
            "error": "Goal position is already occupied/assigned to r1"
        }
        assert socket.types() == ["project_pixel"]


@pytest.mark.parametrize("current_z,goal_z", [(None, None), (None, 10.0), (10.0, None)])
def test_goal_taken_remains_2d_when_either_goal_has_no_height(fleet, current_z, goal_z):
    registry, connect = fleet
    connect("r1", AdapterSocket("r1"))
    current = {"x": 4.5, "y": 1.0}
    goal = {"x": 4.5, "y": 1.0}
    if current_z is not None:
        current["z"] = current_z
    if goal_z is not None:
        goal["z"] = goal_z
    registry.robots["r1"].goal = current
    assert state.goal_taken(goal, exclude="r0") == "r1"


def test_goal_taken_compares_heights_in_the_shared_frame(fleet):
    registry, connect = fleet
    connect("r1", AdapterSocket("r1"), frame="local")
    state.map_service.set_transform("r1", 10, 0, 0, z=10)
    registry.robots["r1"].goal = {"x": 4.5, "y": 1.0, "z": 0.0}
    assert state.goal_taken({"x": 14.5, "y": 1, "z": 11}, exclude="r0") is None
    assert state.goal_taken({"x": 14.5, "y": 1, "z": 10.9}, exclude="r0") == "r1"
