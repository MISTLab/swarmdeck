"""C4a native executor events (``splice``, ``local_exec``): p0 capture and scorer."""

import csv
import json
import math
import threading
from types import SimpleNamespace as NS

from adapters.exploration_telemetry import (
    _REQUIRED,
    capture_events,
    emit_event,
    validate_event,
)
from adapters.local_events import (
    EventWriter,
    local_exec_payload,
    route_length_m,
    splice_payload,
)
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
        assert executor.events.flush()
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
        assert executor.events.flush()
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


def invalidation(executor):
    return NS(
        session_id=executor.session_id,
        epoch=1,
        sequence_id=5,
        map_revision=12,
        reason="obstacle",
    )


def objective(executor, clients):
    executor.begin("FOLLOW_ROUTE", 3, goal={"x": 8.0, "y": 0.0}, tolerance_m=0.3)
    accept(clients)


def test_transport_error_cannot_skip_fencing_or_stop(local_rig, monkeypatch):
    bridge, executor, clients = local_rig
    writer = executor.events = EventWriter()
    broken = [True]

    def transport(*args):
        if broken[0]:
            raise BrokenPipeError("stdout closed")
        emit_event(*args)

    monkeypatch.setattr("adapters.local_events.emit_event", transport)
    objective(executor, clients)
    executor.on_local_path(wire(executor))
    executor.on_invalidation(invalidation(executor))
    bridge.fence_local_motion.assert_called_with("obstacle")
    assert executor.breaks == 1
    executor.end("stop")
    bridge.fence_local_motion.assert_called_with("stop")
    assert not executor.active and executor.session_id is None
    assert writer.flush()
    # started, accepted, broken, cancelled: all lost, all counted.
    assert writer.dropped == writer.failed == 4
    broken[0] = False
    with capture_events() as events:
        objective(executor, clients)
        assert writer.flush()
    assert executor.active
    assert [e["payload"].get("telemetry_dropped") for e in events] == [4]


def test_full_queue_never_blocks_executor_and_reports_loss(local_rig, monkeypatch):
    bridge, executor, clients = local_rig
    writer = executor.events = EventWriter(capacity=1)
    entered, release = threading.Event(), threading.Event()

    def stalled(*args):
        entered.set()
        assert release.wait(5)
        emit_event(*args)

    monkeypatch.setattr("adapters.local_events.emit_event", stalled)
    with capture_events() as events:
        objective(executor, clients)  # The writer stalls writing "started".
        assert entered.wait(2)
        executor.on_local_path(wire(executor))  # "accepted" fills the queue.
        executor.on_invalidation(invalidation(executor))  # Dropped.
        executor.end("stop")  # Dropped.
        bridge.fence_local_motion.assert_called_with("stop")
        assert executor.breaks == 1 and not executor.active
        free = []

        def contend():
            # Another thread (e.g. the 50 Hz fence watchdog) gets the lock.
            free.append(bridge._goal_lock.acquire(timeout=1))
            if free[-1]:
                bridge._goal_lock.release()

        worker = threading.Thread(target=contend)
        worker.start()
        worker.join(2)
        assert free == [True]
        assert writer.dropped == 2 and writer.failed == 0
        release.set()
        assert writer.flush()
    kinds = [(e["kind"], e["payload"].get("telemetry_dropped")) for e in events]
    # The next event through reports both losses; nothing vanishes silently.
    assert kinds == [("local_exec", None), ("splice", 2)]


def test_chunked_request_scores_like_one(tmp_path):
    """No p0 metric counts requests: a request split into route parts
    scores exactly as the same request in one event."""
    boot = "0123456789ab4def8123456789abcdef"
    base = dict(
        session_id="s",
        request_id="q",
        continuation=False,
        pose={"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0},
        stamp=1.0,
    )

    def events(parts):
        result = [
            dict(base, route_part=k, route_parts=parts, route=[{"x": k, "y": 0}])
            for k in range(parts)
        ]
        result += [
            dict(session_id="s", route_id="r", phase=phase, route_length_m=12.0)
            for phase in ("started", "reached")
        ]
        kinds = ["local_request"] * parts + ["local_exec", "local_exec"]
        stamps = [1.0] * parts + [1.0, 9.0]
        return [
            validate_event(
                dict(
                    v=1,
                    kind=kind,
                    robot_id="robot_0",
                    stamp=stamp,
                    wall=stamp,
                    boot=boot,
                    seq=seq,
                    payload=payload,
                )
            )
            for seq, (kind, stamp, payload) in enumerate(zip(kinds, stamps, result))
        ]

    scores = []
    for parts in (1, 3):
        run = tmp_path / str(parts)
        run.mkdir()
        write_run(run, events(parts))
        with (run / "trajectory.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["sim_s", "wall_s", "robot", "x", "y", "z", "yaw"])
            for t in range(11):
                writer.writerow([t, t, "robot_0", min(t, 8) * 1.5, 0, 0, 0])
        scores.append(score_run(run)["robots"]["robot_0"]["sessions"]["s"])
    assert scores[0] == scores[1]
    assert scores[0]["long_route_success"]["value"] == 1.0
