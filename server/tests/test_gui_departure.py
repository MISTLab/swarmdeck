"""Fleet Explore exempts only flight-capable, currently airborne robots."""

import asyncio
from uuid import UUID

import pytest

from swarmdeck_server.api import gui_socket, state
from swarmdeck_server.fleet.departure import release_in_turn
from swarmdeck_server.fleet.registry import Registry


@pytest.fixture
def fleet(monkeypatch):
    registry = Registry()
    sent, events, queues = [], [], []
    now = [0.0]
    for index in range(5):
        robot_id = f"robot_{index}"
        registry.hello(
            {
                "robot_id": robot_id,
                "capabilities": ["explore", "flight"] if index == 4 else ["explore"],
            },
            None,
        )
        registry.update_state(
            {
                "robot_id": robot_id,
                "pose": {"x": -index * 2.0, "y": 0.0, "yaw": 0.0},
                "flight": {"state": "flying"} if index == 4 else None,
            }
        )

    async def send(robot_id, message):
        sent.append((robot_id, now[0], message))
        return True

    async def sleep(seconds):
        now[0] += seconds

    async def release(order, send_explore, pose_of, **kwargs):
        queues.append(order)
        return await release_in_turn(
            order, send_explore, pose_of, clock=lambda: now[0], sleep=sleep, **kwargs
        )

    monkeypatch.setattr(state, "registry", registry)
    monkeypatch.setattr(registry, "send", send)
    monkeypatch.setattr(state, "_departure_task", None)
    monkeypatch.setattr(state, "release_in_turn", release)
    monkeypatch.setattr(state, "stamps", lambda: {"mission_epoch": 7})
    monkeypatch.setattr(state.events, "log", lambda *args: events.append(args))
    monkeypatch.setattr(
        state,
        "CONFIG",
        {"fleet": {"departure": {"clearance_m": 5, "timeout_s": 30, "interval_s": 30}}},
    )
    return registry, sent, events, queues


def start_and_finish():
    async def scenario():
        await gui_socket.handle_gui_message({"type": "start_explore"})
        if state._departure_task is not None:
            await state._departure_task

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "flight_state",
    ["taking_off", "flying", "returning", "landing", "emergency_landing"],
)
def test_airborne_drone_leaves_immediately_ground_stays_in_order(fleet, flight_state):
    registry, sent, events, queues = fleet
    registry.update_state({"robot_id": "robot_4", "flight": {"state": flight_state}})

    async def scenario():
        await gui_socket.handle_gui_message({"type": "start_explore"})
        # The background ground departure has not run yet.
        assert [(robot, at) for robot, at, _ in sent] == [("robot_4", 0.0)]
        await state._departure_task

    asyncio.run(scenario())
    ground = [f"robot_{i}" for i in range(4)]
    assert queues == [ground]
    assert [(robot, at) for robot, at, _ in sent] == [("robot_4", 0.0)] + [
        (robot, i * 30.0) for i, robot in enumerate(ground)
    ]
    run_id = sent[0][2]["run_id"]
    assert str(UUID(run_id)) == run_id
    assert all(
        message
        == {
            "type": "explore",
            "enabled": True,
            "run_id": run_id,
            "participants": [f"robot_{i}" for i in range(5)],
            "mission_epoch": 7,
        }
        for _, _, message in sent
    )
    assert events == [
        ("start_explore", {}),
        (
            "start_explore",
            {
                "robots": ["robot_4", *ground],
                "airborne": ["robot_4"],
                "queued": ground,
                "undelivered": [],
            },
        ),
    ]


@pytest.mark.parametrize(
    "flight", [None, {}, {"state": "landed"}, {"state": "unknown"}]
)
def test_drone_without_airborne_state_stays_in_queue(fleet, flight):
    registry, sent, _, queues = fleet
    registry.update_state({"robot_id": "robot_4", "flight": flight})
    start_and_finish()
    robots = [f"robot_{i}" for i in range(5)]
    assert queues == [robots]
    assert [(robot, at) for robot, at, _ in sent] == [
        (robot, i * 30.0) for i, robot in enumerate(robots)
    ]


def test_ground_only_fleet_keeps_original_commands_order_and_event(fleet):
    registry, sent, events, queues = fleet
    registry.robots["robot_4"].capabilities = ["explore"]
    start_and_finish()
    robots = [f"robot_{i}" for i in range(5)]
    assert queues == [robots]
    assert [(robot, at) for robot, at, _ in sent] == [
        (robot, i * 30.0) for i, robot in enumerate(robots)
    ]
    assert events == [
        ("start_explore", {}),
        ("start_explore", {"robots": robots, "undelivered": []}),
    ]


def test_offline_flight_telemetry_does_not_exempt_drone(fleet):
    registry, sent, _, queues = fleet
    registry.robots["robot_4"].last_seen -= 1000
    start_and_finish()
    assert queues == [[f"robot_{i}" for i in range(5)]]
    assert sent[-1][:2] == ("robot_4", 120.0)


@pytest.mark.parametrize("ground_count", [0, 1])
def test_at_most_one_remaining_robot_needs_no_stagger(fleet, ground_count):
    registry, sent, _, queues = fleet
    # Keep two airborne robots so this is still a fleet command.
    registry.update_state({"robot_id": "robot_3", "flight": {"state": "flying"}})
    registry.robots["robot_3"].capabilities.append("flight")
    for index in range(ground_count, 3):
        del registry.robots[f"robot_{index}"]
    start_and_finish()
    assert queues == []
    assert state._departure_task is None
    assert [robot for robot, _, _ in sent] == ["robot_3", "robot_4"] + [
        f"robot_{i}" for i in range(ground_count)
    ]
    assert all(at == 0 for _, at, _ in sent)


def test_no_clearance_keeps_immediate_registry_order(fleet):
    _, sent, _, queues = fleet
    state.CONFIG["fleet"]["departure"]["clearance_m"] = 0
    start_and_finish()
    assert queues == []
    assert [(robot, at) for robot, at, _ in sent] == [
        (f"robot_{i}", 0.0) for i in range(5)
    ]


def test_cancel_departures_still_leaves_pending_ground_robots_parked(
    fleet, monkeypatch
):
    _, sent, _, _ = fleet
    first_released = asyncio.Event()

    async def release(order, send_explore, pose_of, **kwargs):
        await send_explore(order[0])
        first_released.set()
        await asyncio.Event().wait()
        await send_explore(order[1])

    monkeypatch.setattr(state, "release_in_turn", release)

    async def scenario():
        await gui_socket.handle_gui_message({"type": "start_explore"})
        task = state._departure_task
        await first_released.wait()
        state.cancel_departures()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert state._departure_task is None

    asyncio.run(scenario())
    assert [robot for robot, _, _ in sent] == ["robot_4", "robot_0"]


@pytest.mark.parametrize("kind", ["start_explore", "stop_explore"])
def test_robot_card_never_staggers(fleet, kind):
    _, sent, _, queues = fleet
    asyncio.run(gui_socket.handle_gui_message({"type": kind, "robot_id": "robot_4"}))
    assert queues == []
    assert len(sent) == 1
    robot, at, message = sent[0]
    assert (robot, at) == ("robot_4", 0.0)
    assert message["enabled"] is (kind == "start_explore")
    assert message["participants"] == ["robot_4"]


def test_fleet_stop_explore_still_sends_every_robot_immediately(fleet):
    _, sent, _, queues = fleet
    asyncio.run(gui_socket.handle_gui_message({"type": "stop_explore"}))
    assert queues == []
    assert [(robot, at) for robot, at, _ in sent] == [
        (f"robot_{i}", 0.0) for i in range(5)
    ]
    assert all(message["enabled"] is False for _, _, message in sent)


def test_unreached_airborne_and_queued_robots_are_both_logged(fleet, monkeypatch):
    registry, sent, events, _ = fleet
    original_send = registry.send

    async def send(robot, message):
        await original_send(robot, message)
        return robot not in ("robot_4", "robot_1")

    monkeypatch.setattr(registry, "send", send)
    start_and_finish()
    assert events[-1][1]["undelivered"] == ["robot_1", "robot_4"]
    assert {robot for robot, _, _ in sent} == {f"robot_{i}" for i in range(5)}
