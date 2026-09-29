"""The live SubT run's success criteria, from recorded robot_state."""

import importlib.util
import json
from pathlib import Path

PATH = Path(__file__).parents[2] / "scripts/drone_run_report.py"
spec = importlib.util.spec_from_file_location("drone_run_report", PATH)
report = importlib.util.module_from_spec(spec)
spec.loader.exec_module(report)


def state(t, robot, x, flight=None, by_peer=None):
    return {
        "t": t,
        "robot_id": robot,
        "pose": {"x": x, "y": 0.0, "z": 1.3 if flight else 0.2, "yaw": 0.0},
        "flight": flight,
        "peer_slam": {"by_peer": by_peer or {}},
    }


def flight(state_name, remaining=900.0, recharge=None, alerts=()):
    return {
        "state": state_name,
        "remaining_s": remaining,
        "recharge_remaining_s": recharge,
        "alerts": [{"code": code, "level": "warn", "message": code} for code in alerts],
    }


def good_run():
    return [
        state(0, "robot_0", 0.0),
        state(0, "robot_4", 0.0, flight("landed")),
        state(10, "robot_4", 0.0, flight("taking_off")),
        state(20, "robot_4", 60.0, flight("flying"), by_peer={"robot_0": 3}),
        state(20, "robot_0", 25.0),
        state(
            700,
            "robot_4",
            10.0,
            flight("returning", 300.0, alerts=["low_battery_return"]),
        ),
        state(
            760,
            "robot_4",
            0.0,
            flight("landing", 180.0, alerts=["low_battery_return"]),
        ),
        state(770, "robot_4", 0.0, flight("landed", 170.0, recharge=300.0)),
        state(1070, "robot_4", 0.0, flight("landed", 1043.0, recharge=0.0)),
        state(1072, "robot_4", 0.0, flight("taking_off", 1040.0)),
    ]


def test_a_good_run_meets_every_criterion():
    result = report.run_report(good_run(), "robot_4", ["robot_0"], reserve_s=120.0)
    assert result["drone_farthest_m"] == 60.0
    assert result["ground_farthest_m"] == 25.0
    assert result["merged_with"] == ["robot_0"]
    assert result["automatic_landings"][0]["remaining_s"] == 170.0
    assert result["relaunched"] is True
    assert result["collisions"] == 0
    assert report.report_failures(result) == []


def test_each_failed_criterion_is_named():
    run = good_run()
    run[3]["pose"]["x"] = 10.0  # never ahead of robot_0
    run[3]["peer_slam"]["by_peer"] = {}  # never merged
    run[7]["flight"]["remaining_s"] = 90.0  # landed inside the reserve
    run[9]["flight"]["state"] = "landed"  # never relaunched
    run[4]["flight"] = None
    run.append(state(900, "robot_4", 5.0, flight("flying", alerts=["collision"])))
    failures = " ".join(
        report.report_failures(
            report.run_report(run, "robot_4", ["robot_0"], reserve_s=120.0)
        )
    )
    for words in ("ahead", "merge", "reserve", "relaunch", "collision"):
        assert words in failures, words


def test_records_load_from_jsonl(tmp_path):
    path = tmp_path / "run.jsonl"
    path.write_text("\n".join(json.dumps(r) for r in good_run()) + "\n")
    assert len(report.load_records(path)) == len(good_run())


def test_distance_is_measured_from_where_each_robot_was_first_recorded():
    # The dashboard shows poses in its shared frame: the fleet starts in the
    # SubT hangar, not at the origin.
    records = [
        state(0, "robot_0", -14.5),
        state(30, "robot_0", 10.5),
        state(0, "robot_4", -18.5, flight("landed")),
        state(30, "robot_4", 41.5, flight("flying")),
    ]
    assert report.farthest_from_start(records, "robot_0") == 25.0
    assert report.farthest_from_start(records, "robot_4") == 60.0


def test_a_merge_seen_from_the_ground_robots_side_counts():
    run = good_run()
    run[3]["peer_slam"]["by_peer"] = {}
    run[4]["peer_slam"]["by_peer"] = {"robot_4": 2}
    result = report.run_report(run, "robot_4", ["robot_0"], reserve_s=120.0)
    assert result["merged_with"] == ["robot_0"]


def test_the_blocked_fleet_award_check_is_skipped_not_failed():
    result = report.run_report(good_run(), "robot_4", ["robot_0"], reserve_s=120.0)
    assert "N/A (blocked)" in result["skipped"]["fleet_award"]
    assert report.report_failures(result) == []


def test_judge_exits_nonzero_on_a_failed_criterion(tmp_path, capsys):
    run = good_run()
    run[9]["flight"]["state"] = "landed"
    path = tmp_path / "run.jsonl"
    path.write_text("\n".join(json.dumps(r) for r in run) + "\n")
    assert report.main(["judge", str(path), "--ground", "robot_0"]) == 2
    assert "relaunch" in json.loads(capsys.readouterr().out)["failures"][0]
    path.write_text("\n".join(json.dumps(r) for r in good_run()) + "\n")
    assert report.main(["judge", str(path), "--ground", "robot_0"]) == 0
