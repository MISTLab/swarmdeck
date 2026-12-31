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


def test_flying_drone_leaves_immediately_ground_stays_in_order(fleet):
    _, sent, events, queues = fleet

    async def scenario():
        await gui_socket.handle_gui_message({"type": "start_explore"})
        # Immediate means the first event-loop turn, not an awaited send
        # before the cancellable departure task has been registered.
        await asyncio.sleep(0)
        assert sent[0][:2] == ("robot_4", 0.0)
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
    assert events[0][0] == "operator_command"
    assert events[0][1]["command_id"]
    assert events[1:] == [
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
    "flight",
    [None, {}, {"state": "unknown"}]
    + [
        {"state": state_name}
        for state_name in (
            "landed",
            "taking_off",
            "returning",
            "landing",
            "emergency_landing",
        )
    ],
)
def test_drone_without_flying_state_stays_in_queue(fleet, flight):
    registry, sent, events, queues = fleet
    registry.update_state({"robot_id": "robot_4", "flight": flight})
    start_and_finish()
    robots = [f"robot_{i}" for i in range(5)]
    assert queues == [robots]
    assert [(robot, at) for robot, at, _ in sent] == [
        (robot, i * 30.0) for i, robot in enumerate(robots)
    ]
    assert events[-1] == (
        "start_explore",
        {"robots": robots, "airborne": [], "queued": robots, "undelivered": []},
    )


def test_ground_only_fleet_keeps_original_commands_order_and_event(fleet):
    registry, sent, events, queues = fleet
    registry.robots["robot_4"].capabilities = ["explore"]
    start_and_finish()
    robots = [f"robot_{i}" for i in range(5)]
    assert queues == [robots]
    assert [(robot, at) for robot, at, _ in sent] == [
        (robot, i * 30.0) for i, robot in enumerate(robots)
    ]
    assert events[0][0] == "operator_command"
    assert events[0][1]["command_id"]
    assert events[1:] == [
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
    registry, sent, events, queues = fleet
    # Keep two airborne robots so this is still a fleet command.
    registry.update_state({"robot_id": "robot_3", "flight": {"state": "flying"}})
    registry.robots["robot_3"].capabilities.append("flight")
    for index in range(ground_count, 3):
        del registry.robots[f"robot_{index}"]
    start_and_finish()
    assert queues == []
    assert state._departure_task.done()
    assert [robot for robot, _, _ in sent] == ["robot_3", "robot_4"] + [
        f"robot_{i}" for i in range(ground_count)
    ]
    assert all(at == 0 for _, at, _ in sent)
    assert events[-1] == (
        "start_explore",
        {
            "robots": sorted(registry.robots),
            "airborne": ["robot_3", "robot_4"],
            "queued": [f"robot_{i}" for i in range(ground_count)],
            "undelivered": [],
        },
    )


def test_no_clearance_keeps_immediate_registry_order(fleet):
    _, sent, events, queues = fleet
    state.CONFIG["fleet"]["departure"]["clearance_m"] = 0
    start_and_finish()
    assert queues == []
    assert [(robot, at) for robot, at, _ in sent] == [
        (f"robot_{i}", 0.0) for i in range(5)
    ]
    assert events[-1] == (
        "start_explore",
        {"robots": [f"robot_{i}" for i in range(5)], "undelivered": []},
    )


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


@pytest.mark.parametrize("ground_count", [0, 1, 4])
def test_stop_all_cancels_departure_during_blocked_drone_send(
    fleet, monkeypatch, ground_count
):
    registry, sent, _, queues = fleet
    if ground_count < 4:
        # Two flying robots still constitute a fleet when no ground remains.
        registry.robots["robot_3"].capabilities.append("flight")
        registry.update_state({"robot_id": "robot_3", "flight": {"state": "flying"}})
        for index in range(ground_count, 3):
            del registry.robots[f"robot_{index}"]
    original_send = registry.send
    entered, unblock = asyncio.Event(), asyncio.Event()

    async def send(robot, message):
        if robot == "robot_4" and message["type"] == "explore":
            entered.set()
            await unblock.wait()
        return await original_send(robot, message)

    async def alert(*args, **kwargs):
        pass

    monkeypatch.setattr(registry, "send", send)
    monkeypatch.setattr(state, "raise_alert", alert)

    async def scenario():
        handler = asyncio.create_task(
            gui_socket.handle_gui_message({"type": "start_explore"})
        )
        await entered.wait()
        departure = state._departure_task
        await gui_socket.handle_gui_message({"type": "stop_all"})
        unblock.set()
        await handler
        if departure is not None:
            with pytest.raises(asyncio.CancelledError):
                await departure
        if state._departure_task is not None:
            await state._departure_task
        assert state._departure_task is None

    asyncio.run(scenario())
    assert queues == []
    assert not any(
        message["type"] == "explore"
        and robot in {f"robot_{i}" for i in range(ground_count)}
        for robot, _, message in sent
    )
    assert [robot for robot, _, message in sent if message["type"] == "stop"] == list(
        registry.robots
    )


def test_interleaved_fleet_starts_cancel_the_first_blocked_departure(
    fleet, monkeypatch
):
    registry, sent, _, queues = fleet
    original_send = registry.send
    entered = [asyncio.Event(), asyncio.Event()]
    unblock = [asyncio.Event(), asyncio.Event()]
    attempts = []

    async def send(robot, message):
        if robot == "robot_4":
            index = len(attempts)
            attempts.append(message["run_id"])
            entered[index].set()
            await unblock[index].wait()
        return await original_send(robot, message)

    monkeypatch.setattr(registry, "send", send)

    async def scenario():
        first = asyncio.create_task(
            gui_socket.handle_gui_message({"type": "start_explore"})
        )
        await entered[0].wait()
        first_departure = state._departure_task
        second = asyncio.create_task(
            gui_socket.handle_gui_message({"type": "start_explore"})
        )
        await entered[1].wait()
        unblock[0].set()
        unblock[1].set()
        await asyncio.gather(first, second)
        if first_departure is not None:
            with pytest.raises(asyncio.CancelledError):
                await first_departure
        await state._departure_task
        state.cancel_departures()
        assert state._departure_task is None

    asyncio.run(scenario())
    assert attempts[0] != attempts[1]
    assert queues == [[f"robot_{i}" for i in range(4)]]
    assert [robot for robot, _, _ in sent] == [
        "robot_4",
        "robot_0",
        "robot_1",
        "robot_2",
        "robot_3",
    ]
    assert all(message["run_id"] == attempts[1] for _, _, message in sent)


def test_robot_removed_during_drone_send_is_reported_undelivered(fleet, monkeypatch):
    registry, _, events, queues = fleet
    original_send = registry.send

    async def send(robot, message):
        if robot == "robot_4":
            await asyncio.sleep(0)
            del registry.robots["robot_1"]
        return await original_send(robot, message)

    monkeypatch.setattr(registry, "send", send)
    start_and_finish()
    assert queues == [[f"robot_{i}" for i in range(4)]]
    assert events[-1][1]["undelivered"] == ["robot_1"]


def test_departure_order_uses_only_queued_robots_mean_heading(fleet):
    import math

    registry, _, events, queues = fleet
    for index in range(4):
        registry.update_state(
            {
                "robot_id": f"robot_{index}",
                "pose": {
                    "x": 10.0 * (index % 2),
                    "y": -2.0 * (index // 2),
                    "yaw": math.pi / 2,
                },
            }
        )
    registry.update_state(
        {"robot_id": "robot_4", "pose": {"x": -20.0, "y": -20.0, "yaw": 0.0}}
    )
    start_and_finish()
    # Including the east-facing drone would tilt the mean heading and put
    # robot_1 and robot_3 before robot_0. The queued group faces north.
    assert queues == [["robot_0", "robot_1", "robot_2", "robot_3"]]
    assert events[-1][1]["queued"] == queues[0]


def test_departures_are_spaced_on_the_clock_the_robots_report(fleet, monkeypatch):
    # A simulation at half real time: every state report carries the robot's
    # clock (simulated time), which advances half as fast as the server's.
    registry, _, _, _ = fleet
    now, released = [0.0], []

    def report_clocks():
        for robot_id in registry.robots:
            registry.update_state(
                {"robot_id": robot_id, "clock_ns": int(now[0] * 0.5e9)}
            )

    async def sleep(seconds):
        now[0] += seconds
        report_clocks()

    async def release(order, send_explore, pose_of, **kwargs):
        async def timed(robot_id):
            released.append((robot_id, now[0]))
            return await send_explore(robot_id)

        return await release_in_turn(
            order, timed, pose_of, clock=lambda: now[0], sleep=sleep, **kwargs
        )

    monkeypatch.setattr(state, "release_in_turn", release)
    report_clocks()
    start_and_finish()
    # interval_s is 30: thirty simulated seconds, sixty of the server's (to
    # within one 0.25 s poll: the reported clock is whole nanoseconds).
    assert [robot for robot, _ in released] == [f"robot_{i}" for i in range(4)]
    assert [at for _, at in released] == pytest.approx(
        [i * 60.0 for i in range(4)], abs=0.25
    )
