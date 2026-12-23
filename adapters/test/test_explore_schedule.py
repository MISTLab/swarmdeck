from adapters.adapter_sim.explore_schedule import command_accepted, fleet_ready


def test_exploration_waits_for_every_robot_to_be_online_and_capable():
    ids = {"robot_0", "robot_1"}

    def ready_robot(robot_id):
        return {
            "robot_id": robot_id,
            "online": True,
            "capabilities": ["explore"],
            "peer_slam": {"robot_map_epoch": 2},
            "live_mapping": {
                "mission_id": "synthetic-session",
                "robot_map_epoch": 2,
                "telemetry_age_s": 0.4,
            },
        }

    assert not fleet_ready({}, ids)
    assert not fleet_ready(
        {
            "type": "fleet_change",
            "robots": [
                ready_robot("robot_0"),
                {**ready_robot("robot_1"), "online": False},
            ],
        },
        ids,
    )
    assert not fleet_ready(
        {
            "type": "fleet_change",
            "robots": [
                ready_robot("robot_0"),
                {**ready_robot("robot_1"), "capabilities": ["navigate"]},
            ],
        },
        ids,
    )
    assert fleet_ready(
        {
            "type": "fleet_change",
            "robots": [
                ready_robot("robot_0"),
                ready_robot("robot_1"),
            ],
        },
        ids,
    )


def test_exploration_refuses_stale_or_mixed_mapping_authority():
    ids = {"robot_0", "robot_1"}

    def robot(robot_id, mission, age):
        return {
            "robot_id": robot_id,
            "online": True,
            "capabilities": ["explore"],
            "peer_slam": {"robot_map_epoch": 0},
            "live_mapping": {
                "mission_id": mission,
                "robot_map_epoch": 0,
                "telemetry_age_s": age,
            },
        }

    assert not fleet_ready(
        {"robots": [robot("robot_0", "run-a", 3.1), robot("robot_1", "run-a", 0.2)]},
        ids,
    )
    assert not fleet_ready(
        {"robots": [robot("robot_0", "run-a", 0.2), robot("robot_1", "run-b", 0.2)]},
        ids,
    )


def test_exploration_requires_matching_adapter_acceptance():
    accepted = {
        "type": "command_result",
        "command_id": "cmd-1",
        "robot_id": "robot_0",
        "command": "explore",
        "outcome": "accepted",
    }
    assert command_accepted(accepted, "cmd-1", "robot_0")
    assert not command_accepted(accepted, "cmd-2", "robot_0")
    assert not command_accepted({**accepted, "outcome": "refused"}, "cmd-1", "robot_0")
    # The live adapter assigns its own command_id and echoes the websocket
    # command's correlation ID in request_id.
    adapter_result = {
        **accepted,
        "command_id": "adapter-command-42",
        "request_id": "cmd-1",
    }
    assert command_accepted(adapter_result, "cmd-1", "robot_0")
    assert not command_accepted(adapter_result, "cmd-2", "robot_0")
    assert not command_accepted(
        {**adapter_result, "robot_id": "robot_1"}, "cmd-1", "robot_0"
    )


def test_missing_mapping_epochs_never_establish_authority():
    robot = {
        "robot_id": "robot_0",
        "online": True,
        "capabilities": ["explore"],
        "live_mapping": {"mission_id": "run", "telemetry_age_s": 0.1},
    }
    assert not fleet_ready({"robots": [robot]}, {"robot_0"})
    robot["peer_slam"] = {"robot_map_epoch": 0, "mission_id": "previous"}
    robot["live_mapping"]["robot_map_epoch"] = 0
    assert not fleet_ready({"robots": [robot]}, {"robot_0"})


def test_retry_before_timing_and_stop_every_accepted_robot():
    import asyncio
    import json
    import sys
    from unittest.mock import AsyncMock, MagicMock, patch

    from adapters.adapter_sim import explore_schedule as schedule

    async def exercise():
        ids = {f"robot_{i}" for i in range(4)}
        robots = [
            {
                "robot_id": rid,
                "online": True,
                "capabilities": ["explore"],
                "peer_slam": {"robot_map_epoch": 0, "mission_id": "run"},
                "live_mapping": {
                    "mission_id": "run",
                    "robot_map_epoch": 0,
                    "telemetry_age_s": 0.1,
                },
            }
            for rid in ids
        ]
        socket = MagicMock()
        ws = socket.connect.return_value.__aenter__.return_value
        sent = []
        ws.send = AsyncMock(side_effect=lambda raw: sent.append(json.loads(raw)))

        async def respond():
            if len(sent) == 5 and ws.recv.await_count > 5:
                # Waiting for the next broadcast after the final acceptance.
                await asyncio.Event().wait()
            request = sent[-1]
            return json.dumps(
                {
                    "type": "command_result",
                    "command": "explore",
                    "command_id": f"adapter-{len(sent)}",
                    "request_id": request["command_id"],
                    "robot_id": request["robot_id"],
                    "outcome": "refused" if len(sent) == 1 else "accepted",
                }
            )

        ws.recv = AsyncMock(side_effect=respond)
        loop = asyncio.get_running_loop()
        with (
            patch.dict(sys.modules, {"websockets": socket}),
            patch.object(loop, "add_signal_handler"),
            patch.object(schedule, "read_fleet", side_effect=[{}, {"robots": robots}]),
            patch.object(asyncio, "sleep", new_callable=AsyncMock) as delay,
        ):
            await asyncio.wait_for(schedule.run("ws://localhost/ws", 0.01, ids), 2)
        assert [call.args[0] for call in delay.await_args_list] == [1, 5]
        assert [m["robot_id"] for m in sent if m["type"] == "start_explore"] == [
            "robot_0",
            *sorted(ids),
        ]
        assert len({m["command_id"] for m in sent[:5]}) == 5
        assert [m["robot_id"] for m in sent if m["type"] == "stop_explore"] == sorted(
            ids
        )

    asyncio.run(exercise())


def test_exploration_drains_telemetry_and_reconnects_only_to_stop():
    import asyncio
    import json
    from unittest.mock import AsyncMock, MagicMock, patch
    import websockets
    from adapters.adapter_sim import explore_schedule as schedule

    async def exercise():
        row = dict(
            robot_id="robot_0",
            online=True,
            capabilities=["explore"],
            live_mapping=dict(mission_id="A", telemetry_age_s=0.1, robot_map_epoch=0),
            peer_slam=dict(mission_id="A", robot_map_epoch=0),
        )
        connections = [MagicMock(), MagicMock()]
        first, second = [c.__aenter__.return_value for c in connections]
        sent = []

        async def first_send(raw):
            msg = json.loads(raw)
            if msg["type"] == "stop_explore":
                raise ConnectionError("simulated socket interruption")
            sent.append(msg)

        first.send = AsyncMock(side_effect=first_send)
        second.send = AsyncMock(side_effect=lambda raw: sent.append(json.loads(raw)))
        received = []

        async def incoming():
            if not received:
                received.append("accepted")
                return json.dumps(
                    dict(
                        type="command_result",
                        command="explore",
                        robot_id="robot_0",
                        request_id=sent[0]["command_id"],
                        outcome="accepted",
                    )
                )
            if len(received) < 80:
                received.append("telemetry")
                return '{"type":"robot_state"}'
            await asyncio.Event().wait()

        first.recv = AsyncMock(side_effect=incoming)
        with (
            patch.object(asyncio.get_running_loop(), "add_signal_handler"),
            patch.object(websockets, "connect", side_effect=connections),
            patch.object(schedule, "read_fleet", return_value={"robots": [row]}),
            patch.object(asyncio, "sleep", new_callable=AsyncMock),
        ):
            await asyncio.wait_for(
                schedule.run("ws://localhost/ws", 0.05, {"robot_0"}), 2
            )
        assert len(received) == 80
        assert [msg["type"] for msg in sent] == ["start_explore", "stop_explore"]

    asyncio.run(exercise())
