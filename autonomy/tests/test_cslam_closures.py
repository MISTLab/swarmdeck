"""Per-closure gate and GNC decisions, as the bridge records and publishes them."""

import json
import uuid
from types import SimpleNamespace as NS

import pytest

from autonomy.cslam_closures import (
    AUTHORITY_MAX_BYTES,
    CLOSURE_PANEL_LIMIT,
    authority_json,
    ClosureHistory,
    closure_id,
    closure_records,
    fenced_closure_epochs,
    fit_closure_panel,
)
from autonomy.cslam_diagnostics import persist_closure_records
from autonomy.slam_status import peer_status

# Reuse the bridge module with its ROS imports stubbed.
from autonomy.tests.test_cslam_bridge_solutions import (  # noqa: F401
    bridge_module,
    result,
    value,
)

MISSION = "12345678-1234-4234-8234-567812345678"


def diagnostics():
    """A joint-graph solve: one first link, one admitted, one refused, one PCM."""

    return {
        "gate_decisions": [
            {
                "from": [0, 10],
                "to": [1, 20],
                "stamp_ns": 100,
                "decision": "first_link",
                "first_link": True,
                "independently_verified": False,
            },
            {
                "from": [0, 11],
                "to": [1, 21],
                "stamp_ns": 200,
                "decision": "admitted",
                "first_link": False,
                "independently_verified": True,
            },
            {
                "from": [0, 12],
                "to": [1, 22],
                "stamp_ns": 300,
                "decision": "refused",
                "first_link": False,
                "independently_verified": False,
            },
            {
                "from": [0, 13],
                "to": [2, 23],
                "stamp_ns": 400,
                "decision": "pcm_admitted",
                "first_link": False,
                "independently_verified": True,
            },
        ],
        "closures": [
            {"from": [0, 10], "to": [1, 20], "weight": 1.0},
            {"from": [0, 11], "to": [1, 21], "weight": 0.9},
            {"from": [0, 13], "to": [2, 23], "weight": 0.1},
            # An intra-robot loop closure is not an inter-robot decision.
            {"from": [0, 5], "to": [0, 30], "weight": 1.0},
        ],
        "trusted_pre_solve": {
            "closures": [
                {"from": [0, 10], "to": [1, 20], "weight": 0.95},
                {"from": [0, 5], "to": [0, 30], "weight": 1.0},
            ]
        },
    }


def solution(adoption_status="adopted", order=(27, 0), sim_s=12.5):
    return {
        "mission_id": MISSION,
        "solution_order": list(order),
        "adoption_status": adoption_status,
        "sim_s": sim_s,
    }


def by_endpoints(records):
    return {(tuple(r["from"]), tuple(r["to"])): r for r in records}


def test_gate_rejection_has_no_fabricated_gnc_weight():
    payload = diagnostics()
    # Even a stray final entry for the refused endpoints is not its weight:
    # the gate kept that candidate out of the final GNC solve.
    payload["closures"].append({"from": [0, 12], "to": [1, 22], "weight": 0.0})
    record = by_endpoints(closure_records(payload, solution()))[((0, 12), (1, 22))]
    assert record["gnc_weight"] is None
    assert record["status"] == "rejected_gate"
    assert record["trusted_weight"] is None
    assert record["gate_decision"] == "refused"


def test_final_weights_and_adoption_are_independent():
    records = by_endpoints(closure_records(diagnostics(), solution("rejected")))
    admitted = records[((0, 11), (1, 21))]
    assert admitted["gnc_weight"] == 0.9
    assert admitted["status"] == "accepted"
    assert admitted["adoption_status"] == "rejected"
    downweighted = records[((0, 13), (2, 23))]
    assert downweighted["status"] == "rejected_gnc"
    assert downweighted["gnc_weight"] == 0.1


def test_first_link_is_flagged_not_rejected():
    record = by_endpoints(closure_records(diagnostics(), solution()))[
        ((0, 10), (1, 20))
    ]
    assert record["first_link"] is True
    assert record["status"] == "accepted"
    assert record["trusted_weight"] == 0.95
    assert record["gnc_weight"] == 1.0


def test_records_cover_only_inter_robot_decisions_and_missing_weight_is_unknown():
    payload = diagnostics()
    payload["closures"] = [c for c in payload["closures"] if c["from"] != [0, 11]]
    payload["closures"].append({"from": [0, 13], "to": [2, 23], "weight": None})
    payload["closures"].pop(1)  # the finite 0.1 entry
    records = closure_records(payload, solution(sim_s=None))
    assert [(r["from"], r["to"]) for r in records] == [
        ([0, 10], [1, 20]),
        ([0, 11], [1, 21]),
        ([0, 12], [1, 22]),
        ([0, 13], [2, 23]),
    ]
    statuses = {tuple(r["from"]): r["status"] for r in records}
    assert statuses[(0, 11)] == "unknown"
    assert statuses[(0, 13)] == "unknown"
    assert all(r["sim_s"] is None for r in records)
    assert all(r["solution_order"] == [27, 0] for r in records)
    assert closure_records({"closures": []}, solution()) == []


def test_closure_id_combines_mission_endpoints_registration_and_order():
    base = closure_id(MISSION, [0, 10], [1, 20], 100, [27, 0])
    assert base == closure_id(MISSION, [0, 10], [1, 20], 100, [27, 0])
    variants = [
        closure_id(str(uuid.uuid4()), [0, 10], [1, 20], 100, [27, 0]),
        closure_id(MISSION, [0, 11], [1, 20], 100, [27, 0]),
        closure_id(MISSION, [0, 10], [2, 20], 100, [27, 0]),
        closure_id(MISSION, [0, 10], [1, 20], 101, [27, 0]),
        closure_id(MISSION, [0, 10], [1, 20], 100, [28, 0]),
        closure_id(MISSION, [0, 10], [1, 20], 100, [27, 1]),
    ]
    assert len({base, *variants}) == 7
    records = closure_records(diagnostics(), solution())
    assert records[0]["id"] == base
    assert len({r["id"] for r in records}) == len(records)


def numbered(start, count, order):
    return [
        {
            **closure_records(diagnostics(), solution(order=order))[0],
            "id": f"r{start + i}",
        }
        for i in range(count)
    ]


def test_closure_history_bounded_without_losing_archive(tmp_path):
    history = ClosureHistory()
    epochs = (0, 0, 0)
    for clock, (start, count) in enumerate([(0, 50), (50, 50), (100, 1)], 1):
        records = numbered(start, count, (clock, 0))
        assert history.add(epochs, (clock, 0), records)
        message = NS(
            mission_id=MISSION,
            solution_clock=clock,
            optimizer_robot_id=0,
            robot_map_epochs=list(epochs),
        )
        persist_closure_records(tmp_path, "run", message, records)
    # The same solution again is not a new decision.
    assert not history.add(epochs, (3, 0), numbered(100, 1, (3, 0)))

    panel = history.panel({0: 0, 1: 0, 2: 0})
    assert len(panel) == CLOSURE_PANEL_LIMIT == 100
    assert [r["id"] for r in panel] == [f"r{i}" for i in range(1, 101)]
    assert history.total == 101
    archived = [
        record
        for path in sorted((tmp_path / "closure_records" / "run").glob("*.json"))
        for record in json.loads(path.read_text())["records"]
    ]
    assert len(archived) == 101
    assert {r["id"] for r in archived} == {f"r{i}" for i in range(101)}


def test_closure_history_records_each_solve_once_even_when_interleaved():
    history = ClosureHistory()
    first, second = numbered(0, 1, (1, 0)), numbered(1, 1, (1, 1))
    assert history.add((0, 0), (1, 0), first)
    assert history.add((0, 0), (1, 1), second)
    # A cached republish of the first solve after another optimizer's solve.
    assert not history.add((0, 0), (1, 0), numbered(0, 1, (1, 0)))
    assert history.total == 2
    assert [r["id"] for r in history.panel({0: 0, 1: 0})] == ["r0", "r1"]
    # The same solve order under a new peer lifetime is a different solve.
    assert history.add((0, 1), (1, 0), numbered(2, 1, (1, 0)))
    assert history.total == 3


def test_closure_archive_never_replaces_a_recorded_solve(tmp_path):
    message = NS(
        mission_id=MISSION,
        solution_clock=1,
        optimizer_robot_id=0,
        robot_map_epochs=[0, 0],
    )
    path = persist_closure_records(tmp_path, "run", message, numbered(0, 1, (1, 0)))
    original = path.read_bytes()
    assert (
        persist_closure_records(tmp_path, "run", message, numbered(9, 1, (1, 0)))
        is None
    )
    assert path.read_bytes() == original
    assert len(list(path.parent.iterdir())) == 1


def test_closure_history_drops_records_of_retired_peer_epochs():
    history = ClosureHistory()
    history.add((0, 0), (1, 0), numbered(0, 2, (1, 0)))
    history.add((0, 1), (2, 0), numbered(2, 1, (2, 0)))
    assert len(history.panel({0: 0, 1: 0})) == 3
    assert [r["id"] for r in history.panel({0: 0, 1: 1})] == ["r2"]
    assert history.total == 3


def test_closure_epoch_fence_rejects_other_missions_and_retired_lifetimes():
    core = NS(
        mission_id=MISSION, map_epoch=1, robot_index=0, robot_map_epochs={0: 1, 1: 2}
    )

    def message(mission=MISSION, epochs=(1, 2)):
        return NS(mission_id=mission, robot_map_epochs=list(epochs))

    assert fenced_closure_epochs(core, message()) == (1, 2)
    assert fenced_closure_epochs(core, message(epochs=(1, 3))) == (1, 3)
    assert fenced_closure_epochs(core, message(str(uuid.uuid4()))) is None
    assert fenced_closure_epochs(core, message(epochs=(0, 2))) is None
    assert fenced_closure_epochs(core, message(epochs=(1, 1))) is None
    assert fenced_closure_epochs(core, message(epochs=(1, 2, 0))) is None


def large_record(i):
    """A 5-robot record at hour-scale keyframe, clock and sim-time widths."""

    return {
        "id": closure_id(MISSION, [4, 99999], [3, 99999], 2**62, [999999, 4]),
        "from": [4, 99999],
        "to": [3, 99999],
        "solution_order": [999999, 4],
        "gate_decision": "pcm_admitted",
        "gnc_weight": 0.123456,
        "trusted_weight": 0.123456,
        "status": "rejected_gnc",
        "adoption_status": "unchanged",
        "first_link": False,
        "sim_s": 99000.125 + i,
    }


def authority(product_error=None):
    run_id = "a" * 36
    return {
        "robot_id": "robot_0",
        "mission_id": MISSION,
        "robot_map_epoch": 99,
        "run_id": run_id,
        "participants": [f"robot_{i}" for i in range(5)],
        "component_id": "component:" + "b" * 64,
        "solution_order": [999999, 4],
        "solution_origin": 4,
        "correction_revision": 999999,
        "map_epoch": 999999,
        "mapping_graph_revision": 999999,
        "geometry_revision": "c" * 64,
        "map_source_stamp": {"sec": 2**31, "nanosec": 999999999},
        "navigation_frame": "robot_0/odom",
        "T_component_navigation": [[-0.1234567890123456] * 4] * 4,
        "planning_frame": "robot_0/odom",
        "T_component_planning": [[-0.1234567890123456] * 4] * 4,
        "home": {"T_navigation_home": [[-0.1234567890123456] * 4] * 4},
        "home_keyframe_id": "d" * 100,
        "source_reset_stamp": {"sec": 2**31, "nanosec": 999999999},
        "peer_slam": {
            "robot_id": "robot_0",
            "mission_id": MISSION,
            "robot_map_epoch": 99,
            "run_id": run_id,
            "keyframes": 999999,
            "verified": 999999,
            "rejected": 999999,
            "by_peer": {f"robot_{i}": 999999 for i in range(1, 5)},
            "product_error": product_error,
        },
    }


def test_full_closure_panel_fits_the_authority_transport():
    records = [large_record(i) for i in range(CLOSURE_PANEL_LIMIT)]
    message = fit_closure_panel(authority(), records, 12345)
    assert message["peer_slam"]["closures"] == records
    assert message["peer_slam"]["closure_total"] == 12345
    assert len(authority_json(message)) <= AUTHORITY_MAX_BYTES


def test_oversize_closure_panel_drops_oldest_records_not_the_authority():
    records = [large_record(i) for i in range(CLOSURE_PANEL_LIMIT)]
    # Non-ASCII errors escape to six bytes per character on the wire.
    message = fit_closure_panel(authority("\u00e9" * 2000), records, 12345)
    kept = message["peer_slam"]["closures"]
    assert 0 < len(kept) < len(records)
    assert kept == records[-len(kept) :]
    assert message["peer_slam"]["closure_total"] == 12345
    assert len(authority_json(message)) <= AUTHORITY_MAX_BYTES


def peer_report():
    from autonomy.map_epochs import robot_run_id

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


def bridge_for(tmp_path, bridge_module, robot_names):
    import numpy as np

    from autonomy.cslam import CslamMapper
    from autonomy.map_epochs import claim_map_epoch
    from autonomy.mapping import CorrectionAwareMapper, SubmapStore

    claim_map_epoch(tmp_path, MISSION, "robot_0")
    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "maps")),
        "robot_0",
        0,
        MISSION,
        robot_names,
    )
    for seq in range(2):
        pose = np.eye(4)
        pose[0, 3] = seq
        core.capture(seq, seq + 1, pose, [[1.0, 0.0, 0.0]])
    bridge = NS(
        core=core,
        root=tmp_path / MISSION / "robot_0",
        solution_results_received=0,
        solution_results_accepted=0,
        solution_results_unchanged=0,
        solution_results_deferred=0,
        solution_count=0,
        closure_history=ClosureHistory(),
        _last_solution_diagnostics={},
        _closure_sim_s=lambda: 42.25,
        get_logger=lambda: NS(warning=lambda text: None),
    )
    for name in ("_persist_peer_epochs", "_replace_if_current", "_record_closures"):
        method = getattr(bridge_module.Bridge, name)
        setattr(bridge, name, method.__get__(bridge))
    return bridge


def test_bridge_records_closures_before_adoption_early_returns(tmp_path, bridge_module):
    bridge = bridge_for(tmp_path, bridge_module, {0: "robot_0", 1: "robot_1"})
    optimized = bridge_module.Bridge.optimized
    msg = result(MISSION, 1, 0.0)
    msg.robot_map_epochs = [0, 0]
    msg.participant_robot_ids = [0, 1]
    msg.estimates.append(value(0, 1, 1.0))
    msg.closure_diagnostics_json = json.dumps(diagnostics())
    optimized(bridge, msg)
    assert bridge.solution_count == 1
    adopted = bridge.closure_history.panel(bridge.core.robot_map_epochs)
    assert {r["adoption_status"] for r in adopted} == {"adopted"}
    assert {r["sim_s"] for r in adopted} == {42.25}

    # A replayed clock is ignored by the core, yet its decisions are logged.
    msg.solution_clock = 0
    optimized(bridge, msg)
    assert bridge.solution_results_accepted == 1
    panel = bridge.closure_history.panel(bridge.core.robot_map_epochs)
    assert [r["adoption_status"] for r in panel[4:]] == ["ignored"] * 4

    # A guard-rejected solution keeps its GNC classification.
    msg.optimizer_robot_id = 0
    msg.solution_clock = 2
    msg.estimates[1].pose.position.x = 3.0
    optimized(bridge, msg)
    assert bridge.core.solution_results_rejected_inconsistent == 1
    panel = bridge.closure_history.panel(bridge.core.robot_map_epochs)
    rejected = by_endpoints(panel[8:])
    assert {r["adoption_status"] for r in rejected.values()} == {"rejected"}
    assert rejected[((0, 11), (1, 21))]["status"] == "accepted"
    assert rejected[((0, 12), (1, 22))]["gnc_weight"] is None
    assert bridge.closure_history.total == 12
    archive = tmp_path / MISSION / "robot_0" / "closure_records" / bridge.core.run_id
    assert (
        sum(len(json.loads(p.read_text())["records"]) for p in archive.iterdir()) == 12
    )


def test_bridge_records_an_interleaved_repeated_solve_once(tmp_path, bridge_module):
    bridge = bridge_for(tmp_path, bridge_module, {0: "robot_0", 1: "robot_1"})
    optimized = bridge_module.Bridge.optimized

    def solve(optimizer):
        msg = result(MISSION, 1, 0.0)
        msg.robot_map_epochs = [0, 0]
        msg.participant_robot_ids = [0, 1]
        msg.optimizer_robot_id = optimizer
        msg.estimates.append(value(0, 1, 1.0))
        msg.closure_diagnostics_json = json.dumps(diagnostics())
        return msg

    optimized(bridge, solve(0))
    archive = tmp_path / MISSION / "robot_0" / "closure_records" / bridge.core.run_id
    (first,) = archive.iterdir()
    original = first.read_bytes()
    optimized(bridge, solve(1))
    # Robot 0's cached result again, now stale for the core.
    optimized(bridge, solve(0))
    assert bridge.closure_history.total == 8
    panel = bridge.closure_history.panel(bridge.core.robot_map_epochs)
    assert len(panel) == 8 and len({r["id"] for r in panel}) == 8
    assert {r["adoption_status"] for r in panel[:4]} == {"adopted"}
    assert first.read_bytes() == original
    assert json.loads(original)["records"][0]["adoption_status"] == "adopted"
    assert len(list(archive.iterdir())) == 2


def test_bridge_does_not_record_closures_across_epoch_fences(tmp_path, bridge_module):
    bridge = bridge_for(tmp_path, bridge_module, {0: "robot_0", 1: "robot_1"})
    optimized = bridge_module.Bridge.optimized
    msg = result(MISSION, 1, 0.0)
    msg.robot_map_epochs = [0, 1]
    msg.participant_robot_ids = [0, 1]
    msg.estimates.append(value(0, 1, 1.0))
    msg.closure_diagnostics_json = json.dumps(diagnostics())
    optimized(bridge, msg)
    assert bridge.closure_history.total == 4

    # Another mission, this robot's retired lifetime, or a peer's old one.
    for mission, epochs in (
        (str(uuid.uuid4()), [0, 1]),
        (MISSION, [1, 1]),
        (MISSION, [0, 0]),
    ):
        msg.mission_id, msg.robot_map_epochs = mission, epochs
        msg.solution_clock += 1
        optimized(bridge, msg)
    assert bridge.closure_history.total == 4

    # A peer restart retires the panel records solved with its old graph.
    bridge.core.observe_epoch(1, 2)
    assert bridge.closure_history.panel(bridge.core.robot_map_epochs) == []
    assert bridge.closure_history.total == 4


def test_closure_sim_time_is_unknown_off_simulation_time(bridge_module):
    sim_s = bridge_module.Bridge._closure_sim_s
    assert sim_s(NS(_closure_sim_time=False)) is None
    clock = NS(now=lambda: NS(nanoseconds=12_345_678_901))
    assert sim_s(NS(_closure_sim_time=True, get_clock=lambda: clock)) == 12.346


def mutated(**changes):
    record = closure_records(diagnostics(), solution())[1]
    return {**record, **changes}


@pytest.mark.parametrize(
    "update",
    [
        {"closures": [mutated()] * 101, "closure_total": 101},
        {"closures": [mutated(status="maybe")], "closure_total": 1},
        {
            "closures": [mutated(gate_decision="refused", gnc_weight=0.9)],
            "closure_total": 1,
        },
        {
            "closures": [
                mutated(gate_decision="refused", gnc_weight=None, status="unknown")
            ],
            "closure_total": 1,
        },
        {
            "closures": [
                mutated(gate_decision="refused", gnc_weight=0.1, status="rejected_gnc")
            ],
            "closure_total": 1,
        },
        {"closures": [mutated(status="accepted", gnc_weight=0.3)], "closure_total": 1},
        {
            "closures": [mutated(status="rejected_gnc", gnc_weight=0.5)],
            "closure_total": 1,
        },
        {
            "closures": [mutated(status="rejected_gate", gnc_weight=0.0)],
            "closure_total": 1,
        },
        {"closures": [mutated(gnc_weight=1.5)], "closure_total": 1},
        {"closures": [mutated(gnc_weight=True)], "closure_total": 1},
        {"closures": [mutated(adoption_status="maybe")], "closure_total": 1},
        {"closures": [mutated(first_link=1)], "closure_total": 1},
        {"closures": [mutated(sim_s=float("nan"))], "closure_total": 1},
        {"closures": [mutated(**{"from": [0]})], "closure_total": 1},
        {"closures": [{**mutated(), "extra": 1}], "closure_total": 1},
        {"closures": [mutated()], "closure_total": 0},
        {"closures": [mutated()]},
        {"closure_total": 0},
        {"closures": {}, "closure_total": 0},
    ],
)
def test_peer_status_rejects_inconsistent_closure_records(update):
    with pytest.raises(ValueError):
        peer_status({**peer_report(), **update}, "r0", MISSION)


def test_every_authority_heartbeat_carries_the_current_closure_panel(
    tmp_path, bridge_module
):
    import threading
    import time

    from autonomy.map_epochs import robot_run_id
    from autonomy.tests.test_cslam_bridge_solutions import _authority

    run_id = robot_run_id(MISSION, "robot_0", 0)
    cached = _authority(MISSION, run_id, 0, 1)
    cached["peer_slam"] = {**peer_report(), "robot_id": "robot_0", "run_id": run_id}
    history = ClosureHistory()
    records = closure_records(diagnostics(), solution())
    history.add((0, 0), (27, 0), records)
    messages = []

    class Published(Exception):
        pass

    def publish(message, **kwargs):
        messages.append(message)
        raise Published  # Stop before unrelated local status counters.

    bridge = NS(
        _shared_lock=threading.Lock(),
        last_sensor_at=None,
        normalized_count=0,
        capture_tf_lookup_misses=0,
        core=NS(
            revision=0,
            mission_id=MISSION,
            map_epoch=0,
            run_id=run_id,
            robot_map_epochs={0: 0, 1: 0},
        ),
        robot="robot_0",
        root=tmp_path,
        source_reset_stamp=lambda: None,
        authority_cache=cached,
        authority_fresh_at=time.monotonic(),
        authority_gap_ticks=0,
        _authority_heartbeat=NS(update=publish),
        depth_capture=NS(_publish_revision=lambda: None),
        closure_history=history,
    )
    with pytest.raises(Published):
        bridge_module.Bridge._snapshot(bridge)
    sent = messages[-1]["peer_slam"]
    assert sent["closures"] == records and sent["closure_total"] == 4
    assert "closures" not in cached["peer_slam"]
    assert peer_status(sent, "robot_0", MISSION)["closures"] == records

    # A peer restart retires the records before the next heartbeat.
    bridge.core.robot_map_epochs[1] = 1
    with pytest.raises(Published):
        bridge_module.Bridge._snapshot(bridge)
    assert messages[-1]["peer_slam"]["closures"] == []
    assert messages[-1]["peer_slam"]["closure_total"] == 4
