"""C4a native executor events (``splice``, ``local_exec``): p0 capture and scorer."""

import csv
import json
import math
from types import SimpleNamespace as NS

from adapters.exploration_telemetry import _REQUIRED, capture_events
from adapters.local_events import local_exec_payload, route_length_m, splice_payload
from adapters.test.test_local_execution import accept, local_rig, wire  # noqa: F401
from tools.exploration_score import score_run

# p0's canonical required fields; every planner event also carries its session.
REQUIRED = {
    kind: set(_REQUIRED[kind].split()) | {"session_id"}
    for kind in ("splice", "local_exec")
}


def write_run(run, events):
    """The archive the scorer reads: events plus recorder clock pairs."""
    with (run / "exploration_events.jsonl").open("w") as stream:
        for event in events:
            stream.write(json.dumps(event) + "\n")
    first = math.floor(min(e["wall"] for e in events)) - 1
    last = math.ceil(max(e["wall"] for e in events)) + 1
    with (run / "trajectory.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["sim_s", "wall_s", "robot", "x", "y", "z", "yaw"])
        for second in range(last - first + 1):
            writer.writerow([100 + second, first + second, "robot_0", 0, 0, 0, 0])


def test_native_events_use_p0_capture(local_rig, tmp_path):
    _, executor, clients = local_rig
    points = range(13)
    route = [NS(x=float(x), y=0.0, z=0.0) for x in points]
    with capture_events() as events:
        session = executor.begin(
            "FOLLOW_ROUTE",
            3,
            goal={"x": 12.0, "y": 0.0, "frame_id": "odom"},
            tolerance_m=0.3,
            route=route,
        )
        accept(clients)
        executor.on_local_path(wire(executor, points=points))
        executor.on_local_path(
            wire(executor, sequence=6, kind=1, parent=5, points=points)
        )
        terminal = wire(executor, sequence=7, kind=1, parent=6, points=points)
        terminal.reaches_goal = True
        executor.on_local_path(terminal)
        executor.controller_finished("succeeded", "")
    assert {e["kind"] for e in events} >= {"local_exec", "splice"}
    splices = [e["payload"] for e in events if e["kind"] == "splice"]
    assert [p["outcome"] for p in splices] == ["accepted"] * 3
    assert [p["sequence_id"] for p in splices] == [5, 6, 7]
    executions = [e["payload"] for e in events if e["kind"] == "local_exec"]
    # One route: started and reached once, never per extension.
    assert [p["phase"] for p in executions] == ["started", "reached"]
    assert {p["route_length_m"] for p in executions} == {12.0}
    assert {p["session_id"] for p in executions + splices} == {session}
    write_run(tmp_path, events)
    score = score_run(tmp_path)["robots"]["robot_0"]["sessions"][session]
    assert score["long_route_success"]["value"] == 1.0


def test_payload_required_fields(local_rig):
    bridge, executor, clients = local_rig
    with capture_events() as events:
        executor.begin("FOLLOW_ROUTE", 3, goal={"x": 8.0, "y": 0.0}, tolerance_m=0.3)
        accept(clients)
        executor.on_local_path(wire(executor))
        executor.on_local_path(wire(executor, sequence=6, kind=1, parent=4))
        bridge._local_fence.missed_count += 1
        executor.tick(executor.last_activity + 0.2)
        executor.on_invalidation(
            NS(
                session_id=executor.session_id,
                epoch=1,
                sequence_id=5,
                map_revision=12,
                reason="obstacle",
            )
        )
        executor.end("stop")
        executor.begin("FOLLOW_ROUTE", 3, goal={"x": 8.0, "y": 0.0})
        clients[0].futures[-1].set_result(NS(accepted=False, reason="unavailable"))
    for event in events:
        assert REQUIRED[event["kind"]] <= event["payload"].keys()
    splices = [e["payload"] for e in events if e["kind"] == "splice"]
    assert [p["outcome"] for p in splices] == [
        "accepted",
        "rejected",
        "deadline_missed",
        "broken",
    ]
    assert [p["deadline_missed"] for p in splices] == [False, False, True, False]
    assert splices[1]["reason"] == "wrong parent"
    phases = [e["payload"]["phase"] for e in events if e["kind"] == "local_exec"]
    assert phases == ["started", "cancelled", "started", "failed"]
    for kind, payload in (
        ("splice", splice_payload("s", "r", "rejected", reason="duplicate")),
        ("local_exec", local_exec_payload("s", "r", "started", 3.0)),
    ):
        assert REQUIRED[kind] <= payload.keys()


def test_route_length_is_planar():
    assert route_length_m([{"x": 0, "y": 0, "z": 0}, NS(x=3.0, y=4.0, z=9.0)]) == 5.0
    assert route_length_m([]) == 0.0
