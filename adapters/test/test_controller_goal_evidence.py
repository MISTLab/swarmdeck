from concurrent.futures import Future
from types import SimpleNamespace as N
from adapters.controller_goal_evidence import (
    ControllerGoalEvidence,
    make_controller_goal_evidence,
)


def recorder():
    rows = []
    warnings = []
    return (
        ControllerGoalEvidence(rows.append, lambda x: x, warnings.append),
        rows,
        warnings,
    )


def test_exact_goal_and_lineage_snapshot_survive_replacement_and_reverse_response_order():
    r, rows, _ = recorder()
    a = Future()
    b = Future()
    goal = {
        "path": {
            "header": {"frame_id": "r/odom", "stamp": {"sec": 42, "nanosec": 7}},
            "poses": [
                {
                    "position": {"x": 1, "y": 2, "z": 0.3},
                    "orientation": {"x": 0, "y": 0, "z": 0.7, "w": 0.7},
                }
            ],
        },
        "controller_id": "FollowPath",
        "goal_checker_id": "goal_checker",
        "progress_checker_id": "progress",
    }
    lineage = N(session_id="s", epoch=8, sequence_id=9, map_revision=10)
    r.submitted(goal, a, 1, lineage)
    goal["path"]["poses"][0]["position"]["x"] = 99
    lineage.sequence_id = 12
    r.submitted(goal, b, 2, lineage)
    b.set_result(N(accepted=False, goal_id=N(uuid=[2] * 16)))
    a.set_result(N(accepted=True, goal_id=N(uuid=[1] * 16)))
    assert rows[0]["goal"]["path"]["poses"][0]["position"]["x"] == 1
    assert rows[0]["goal"]["path"]["header"]["stamp"] == {"sec": 42, "nanosec": 7}
    assert rows[0]["goal"]["controller_id"] == "FollowPath"
    assert rows[0]["goal"]["goal_checker_id"] == "goal_checker"
    assert rows[0]["lineage"]["sequence_id"] == 9
    assert (
        rows[2]["submission_id"] == rows[1]["submission_id"] and not rows[2]["accepted"]
    )
    assert rows[3]["submission_id"] == rows[0]["submission_id"] and rows[3]["accepted"]
    assert rows[3]["goal_uuid"] == [1] * 16


def test_transport_response_exception_remains_explicit():
    r, rows, _ = recorder()
    f = Future()
    r.submitted({}, f, 3)
    f.set_exception(RuntimeError("lost reply"))
    assert rows[-1]["kind"] == "response_error"
    assert "lost reply" in rows[-1]["error"]
    assert rows[-1]["submission_id"] == rows[0]["submission_id"]


def test_default_off_does_not_require_ros_or_touch_node(monkeypatch):
    monkeypatch.delenv("SWARMDECK_RECORD_CONTROLLER_GOALS", raising=False)
    assert make_controller_goal_evidence(None, "r") is None


def test_publisher_failure_does_not_change_goal_future():
    warnings = []

    def fail(row):
        raise RuntimeError("capture failed")

    r = ControllerGoalEvidence(fail, lambda x: x, warnings.append)
    f = Future()
    r.submitted({}, f, 1)
    handle = N(accepted=True, goal_id=N(uuid=[1] * 16))
    f.set_result(handle)
    assert f.result() is handle
    assert len(warnings) == 2


def test_synchronous_submission_failure_keeps_exact_attempt_identity():
    r, rows, _ = recorder()
    r.submitted(
        {"controller_id": "FollowPath"}, None, 7, error=RuntimeError("not sent")
    )
    assert rows[0]["kind"] == "submission_attempt"
    assert rows[1]["kind"] == "submission_error"
    assert rows[0]["submission_id"] == rows[1]["submission_id"]
    assert "not sent" in rows[1]["error"]


def test_even_warning_failure_cannot_affect_action_future():
    def fail(_):
        raise RuntimeError("unavailable")

    r = ControllerGoalEvidence(fail, lambda x: x, fail)
    f = Future()
    r.submitted({}, f, 1)
    handle = N(accepted=False, goal_id=N(uuid=[0] * 16))
    f.set_result(handle)
    assert f.result() is handle


def test_ros_numpy_uuid_response_serializes_for_accepted_and_rejected_goals():
    import json
    import numpy as np

    encoded = []
    warnings = []
    recorder = ControllerGoalEvidence(
        lambda row: encoded.append(json.dumps(row, allow_nan=False)),
        lambda goal: goal,
        warnings.append,
    )
    for accepted in (True, False):
        future = Future()
        recorder.submitted({"controller_id": "FollowPath"}, future, 7)
        handle = N(
            accepted=accepted,
            goal_id=N(uuid=np.array([0, 255] + list(range(14)), dtype=np.uint8)),
        )
        future.set_result(handle)
        assert future.result() is handle
        assert not warnings
        attempt, response = map(json.loads, encoded[-2:])
        assert response["kind"] == "response"
        assert response["submission_id"] == attempt["submission_id"]
        assert response["accepted"] is accepted
        assert response["goal_uuid"] == [0, 255] + list(range(14))
