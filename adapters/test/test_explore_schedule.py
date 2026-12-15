from adapters.adapter_sim.explore_schedule import fleet_ready


def test_exploration_waits_for_every_robot_to_be_online_and_capable():
    ids = {"robot_0", "robot_1"}
    assert not fleet_ready({"type": "session_state"}, ids)
    assert not fleet_ready(
        {
            "type": "fleet_change",
            "robots": [
                {"robot_id": "robot_0", "online": True, "capabilities": ["explore"]},
                {"robot_id": "robot_1", "online": False, "capabilities": ["explore"]},
            ],
        },
        ids,
    )
    assert not fleet_ready(
        {
            "type": "fleet_change",
            "robots": [
                {"robot_id": "robot_0", "online": True, "capabilities": ["explore"]},
                {"robot_id": "robot_1", "online": True, "capabilities": ["navigate"]},
            ],
        },
        ids,
    )
    assert fleet_ready(
        {
            "type": "fleet_change",
            "robots": [
                {"robot_id": "robot_0", "online": True, "capabilities": ["explore"]},
                {"robot_id": "robot_1", "online": True, "capabilities": ["explore"]},
            ],
        },
        ids,
    )
