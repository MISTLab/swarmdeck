import pytest
from autonomy.slam_status import peer_status
from autonomy.map_epochs import robot_run_id
from swarmdeck_server.fleet.registry import Registry

MISSION = "12345678-1234-4234-8234-567812345678"


def report():
    return dict(
        robot_id="r0",
        mission_id=MISSION,
        robot_map_epoch=0,
        run_id=robot_run_id(MISSION, "r0", 0),
        keyframes=12,
        verified=3,
        rejected=8,
        by_peer={"r1": 3},
    )


def test_reports_roundtrip_through_fleet_and_expire(monkeypatch):
    monkeypatch.setenv("SWARMDECK_MISSION_ID", MISSION)
    registry = Registry()
    robot = registry.hello({"robot_id": "r0"}, None)
    registry.update_state({"robot_id": "r0", "peer_slam": report()})
    assert robot.to_state()["peer_slam"] == report()
    robot.last_seen -= 100
    assert robot.to_state()["peer_slam"] is None
    registry.update_state({"robot_id": "r0"})
    assert robot.to_state()["peer_slam"] is None


@pytest.mark.parametrize(
    "update",
    [
        {"robot_id": "r1"},
        {"verified": True},
        {"keyframes": -1},
        {"by_peer": {"r0": 1}},
        {"by_peer": {"r1": -1}},
        {"by_peer": {str(i): 1 for i in range(257)}},
    ],
)
def test_invalid_identity_or_counter_rejected(update):
    with pytest.raises(ValueError):
        peer_status({**report(), **update}, "r0", MISSION)


def test_old_mission_rejected():
    with pytest.raises(ValueError, match="mission"):
        peer_status(report(), "r0", "92345678-1234-4234-8234-567812345678")


def closure(**changes):
    record = dict(
        id="a" * 20,
        **{"from": [0, 10]},
        to=[1, 20],
        solution_order=[27, 0],
        gate_decision="admitted",
        gnc_weight=0.9,
        trusted_weight=None,
        status="accepted",
        adoption_status="rejected",
        first_link=False,
        sim_s=12.5,
    )
    return {**record, **changes}


def test_peer_status_passes_closures():
    input_records = [
        closure(),
        closure(gate_decision="refused", gnc_weight=None, status="rejected_gate"),
    ]
    validated = peer_status(
        {**report(), "closures": input_records, "closure_total": 2}, "r0", MISSION
    )
    assert validated["closures"] == input_records
    assert validated["closure_total"] == 2


def test_closures_roundtrip_through_fleet(monkeypatch):
    monkeypatch.setenv("SWARMDECK_MISSION_ID", MISSION)
    registry = Registry()
    robot = registry.hello({"robot_id": "r0"}, None)
    status = {**report(), "closures": [closure()], "closure_total": 7}
    registry.update_state({"robot_id": "r0", "peer_slam": status})
    assert robot.to_state()["peer_slam"] == status


@pytest.mark.parametrize(
    "update",
    [
        {"closures": [closure()] * 101, "closure_total": 101},
        {"closures": [closure(status="pending")], "closure_total": 1},
        {
            "closures": [closure(gate_decision="refused", gnc_weight=0.9)],
            "closure_total": 1,
        },
        {
            "closures": [
                closure(gate_decision="refused", gnc_weight=None, status="unknown")
            ],
            "closure_total": 1,
        },
        {
            "closures": [closure(status="rejected_gate", gnc_weight=0.0)],
            "closure_total": 1,
        },
        {"closures": [closure()], "closure_total": -1},
    ],
)
def test_peer_status_rejects_101_closures_or_bad_status(update, monkeypatch):
    with pytest.raises(ValueError):
        peer_status({**report(), **update}, "r0", MISSION)
    # The fleet drops the invalid report rather than the robot.
    monkeypatch.setenv("SWARMDECK_MISSION_ID", MISSION)
    registry = Registry()
    robot = registry.hello({"robot_id": "r0"}, None)
    registry.update_state({"robot_id": "r0", "peer_slam": {**report(), **update}})
    assert robot.to_state()["peer_slam"] is None


def test_old_peer_without_closures_remains_valid():
    validated = peer_status(report(), "r0", MISSION)
    assert "closures" not in validated and "closure_total" not in validated
