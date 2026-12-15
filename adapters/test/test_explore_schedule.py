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
        {"robots": [robot("robot_0", "run-a", 3.1), robot("robot_1", "run-a", 0.2)]}, ids
    )
    assert not fleet_ready(
        {"robots": [robot("robot_0", "run-a", 0.2), robot("robot_1", "run-b", 0.2)]}, ids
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
