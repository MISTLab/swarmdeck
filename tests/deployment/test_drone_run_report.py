"""The live SubT run's success criteria, from recorded robot_state."""

import importlib.util
import json
from pathlib import Path

import pytest

PATH = Path(__file__).parents[2] / "scripts/drone_run_report.py"
spec = importlib.util.spec_from_file_location("drone_run_report", PATH)
report = importlib.util.module_from_spec(spec)
spec.loader.exec_module(report)

SHARED = "component:shared"


def state(t, robot, x, flight=None, by_peer=None, component=None):
    """A robot_states.jsonl record; `sim_s` runs with `t`, and each robot is
    alone in its own component unless told otherwise."""
    return {
        "t": t,
        "sim_s": 1000.0 + t,
        "robot_id": robot,
        "pose": {"x": x, "y": 0.0, "z": 1.3 if flight else 0.2, "yaw": 0.0},
        "flight": flight,
        "peer_slam": {"by_peer": by_peer or {}},
        "live_mapping": {"component_id": component or f"component:{robot}"},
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
        state(
            20,
            "robot_4",
            60.0,
            flight("flying"),
            by_peer={"robot_0": 3},
            component=SHARED,
        ),
        state(20, "robot_0", 25.0, component=SHARED),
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


def judge(records, **kw):
    return report.run_report(records, "robot_4", ["robot_0"], reserve_s=120.0, **kw)


def test_a_good_run_meets_every_criterion():
    result = judge(good_run())
    assert result["drone_farthest_m"] == 60.0
    assert result["ground_farthest_m"] == 25.0
    assert result["position_source"] == "dashboard"
    assert result["merged_with"] == ["robot_0"]
    assert result["automatic_landings"][0]["remaining_s"] == 170.0
    assert result["relaunched"] is True
    assert result["collisions"] == 0
    assert report.report_failures(result) == []


def test_each_failed_criterion_is_named():
    run = good_run()
    run[3]["pose"]["x"] = 10.0  # never ahead of robot_0
    run[3]["live_mapping"]["component_id"] = "component:robot_4"  # never merged
    run[7]["flight"]["remaining_s"] = 90.0  # landed inside the reserve
    run[9]["flight"]["state"] = "landed"  # never relaunched
    run[4]["flight"] = None
    run.append(state(900, "robot_4", 5.0, flight("flying", alerts=["collision"])))
    failures = " ".join(report.report_failures(judge(run)))
    for words in ("ahead", "merge", "reserve", "relaunch", "collision"):
        assert words in failures, words


def test_records_load_from_jsonl(tmp_path):
    path = tmp_path / "run.jsonl"
    path.write_text("\n".join(json.dumps(r) for r in good_run()) + "\n")
    assert len(report.load_records(path)) == len(good_run())


# ------------------------------------------------------------------- merge


def test_registration_without_a_shared_component_is_not_a_merge():
    """peer_slam.by_peer counts frontend registrations, before the optimizer
    and product adoption: the maps may still be apart."""
    run = good_run()
    run[3]["live_mapping"]["component_id"] = "component:robot_4"
    run[4]["peer_slam"]["by_peer"] = {"robot_4": 2}
    result = judge(run)
    assert result["merged_with"] == []
    assert result["registered_with"] == ["robot_0"]
    assert "merge" in " ".join(report.report_failures(result))


def test_a_merge_is_a_shared_component_at_one_sample():
    run = [
        state(0, "robot_0", 0.0),
        state(0, "robot_1", 0.0),
        state(0, "robot_4", -4.0, flight("flying")),
        # Same component id, but at different moments: never merged.
        state(10, "robot_0", 1.0, component=SHARED),
        state(20, "robot_0", 2.0),
        state(20, "robot_4", -3.0, flight("flying"), component=SHARED),
        state(30, "robot_1", 3.0, component="component:second"),
        state(30, "robot_4", -2.0, flight("flying"), component="component:second"),
    ]
    assert report.merged_with(run, "robot_4", ["robot_0", "robot_1"]) == {"robot_1"}


def test_a_robot_without_a_mapping_authority_shares_nothing():
    run = good_run()
    run[4]["live_mapping"] = None
    assert judge(run)["merged_with"] == []


# ------------------------------------------------------------------- ahead


def test_a_trailing_drone_is_not_ahead():
    """The review's counterexample: robot_0 from x = -14.5 to 10, the drone
    following it from -18.5 to 9. Each moved farther from its own start
    (24.5 m, 27.5 m), but the drone never led."""
    run = [
        state(0, "robot_0", -14.5),
        state(0, "robot_4", -18.5, flight("flying")),
        state(60, "robot_0", 10.0),
        state(60, "robot_4", 9.0, flight("flying")),
    ]
    result = judge(run)
    assert result["reference"] == [-14.5, 0.0]
    assert result["ground_farthest_m"] == pytest.approx(24.5)
    assert result["drone_farthest_m"] == pytest.approx(23.5)
    assert "ahead" in " ".join(report.report_failures(result))


def test_the_reference_is_the_mean_of_the_ground_starts():
    run = [
        state(0, "robot_0", -14.5),
        state(0, "robot_1", -16.5),
        state(0, "robot_4", -18.5, flight("flying")),
        state(60, "robot_4", 20.5, flight("flying")),
    ]
    result = report.run_report(run, "robot_4", ["robot_0", "robot_1"], reserve_s=120.0)
    assert result["reference"] == [-15.5, 0.0]
    assert result["drone_farthest_m"] == pytest.approx(36.0)


def test_ahead_prefers_world_ground_truth_to_the_dashboard_frame():
    run = [
        state(0, "robot_0", -14.5),
        state(0, "robot_4", -18.5, flight("flying")),
        # The dashboard shows the drone far ahead (its drift, say)...
        state(60, "robot_4", 80.0, flight("flying")),
    ]
    # ...but ground truth has it behind robot_0.
    trajectory = [
        (1000.0, "robot_0", -14.5, 0.0),
        (1000.0, "robot_4", -18.5, 0.0),
        (1060.0, "robot_0", 10.0, 0.0),
        (1060.0, "robot_4", 5.0, 0.0),
    ]
    result = judge(run, trajectory=trajectory)
    assert result["position_source"] == "ground_truth"
    assert result["drone_farthest_m"] == pytest.approx(19.5)
    assert "ahead" in " ".join(report.report_failures(result))


def test_ground_truth_loads_from_the_trial_trajectory(tmp_path):
    path = tmp_path / "trajectory.csv"
    path.write_text(
        "sim_s,robot,x,y,z,yaw,wall_s,roll,pitch\n"
        "0.1,robot_0,-14.5,1.0,0.3,0.0,17.0,0.0,0.0\n"
        "0.2,robot_4,-18.5,0.0,1.2,0.0,17.1,,\n"
        "bad,robot_4,1,1,1,0,17.2,,\n"
    )
    assert report.load_trajectory(path) == [
        (0.1, "robot_0", -14.5, 1.0),
        (0.2, "robot_4", -18.5, 0.0),
    ]


# ------------------------------------------------------------------ window


def test_only_the_trials_window_is_judged():
    """Recording goes on while the maps settle and archive after the stop; a
    relaunch then is past the 20-minute deadline and does not count."""
    run = good_run()
    window = (1000.0, 1000.0 + 1071.0)  # the relaunch lands 1 s after it
    result = judge(run, window=window)
    assert result["relaunched"] is False
    assert result["after_window"] == {"records": 1, "relaunched": True}
    assert "relaunch" in " ".join(report.report_failures(result))
    trajectory = [(1000.0, "robot_0", 0.0, 0.0), (5000.0, "robot_0", 999.0, 0.0)]
    assert judge(run, window=window, trajectory=trajectory)["ground_farthest_m"] == 0


def test_records_without_a_simulation_time_are_outside_any_window():
    run = good_run()
    for record in run:
        record["sim_s"] = None
    assert judge(run, window=(0.0, 1e9))["automatic_landings"] == []


def test_the_blocked_fleet_award_check_is_skipped_not_failed():
    result = judge(good_run())
    assert "N/A (blocked)" in result["skipped"]["fleet_award"]
    assert report.report_failures(result) == []


# --------------------------------------------------------------------- CLI


def write_run(directory, records, minutes, trajectory=None):
    directory.mkdir()
    (directory / "robot_states.jsonl").write_text(
        "".join(json.dumps(r) + "\n" for r in records)
    )
    (directory / "start.json").write_text(
        json.dumps({"sim_s": 1000.0, "parameters": {"minutes": minutes}})
    )
    if trajectory is not None:
        (directory / "trajectory.csv").write_text(
            "sim_s,robot,x,y,z,yaw,wall_s,roll,pitch\n"
            + "".join(f"{s},{r},{x},{y},0,0,0,," + "\n" for s, r, x, y in trajectory)
        )
    return directory


def test_judge_reads_a_trial_run_with_its_window_and_ground_truth(tmp_path, capsys):
    run = write_run(
        tmp_path / "run",
        good_run(),
        minutes=20,
        trajectory=[
            (1000.0, "robot_0", 0.0, 0.0),
            (1000.0, "robot_4", 0.0, 0.0),
            (1020.0, "robot_0", 25.0, 0.0),
            (1020.0, "robot_4", 60.0, 0.0),
        ],
    )
    assert report.main(["judge", str(run), "--ground", "robot_0"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["window_sim_s"] == [1000.0, 2200.0]
    assert result["position_source"] == "ground_truth"
    short = write_run(tmp_path / "short", good_run(), minutes=17.85)
    assert report.main(["judge", str(short), "--ground", "robot_0"]) == 2
    assert "relaunch" in " ".join(json.loads(capsys.readouterr().out)["failures"])


def test_judge_exits_nonzero_on_a_failed_criterion(tmp_path, capsys):
    run = good_run()
    run[9]["flight"]["state"] = "landed"
    path = tmp_path / "run.jsonl"
    path.write_text("\n".join(json.dumps(r) for r in run) + "\n")
    assert report.main(["judge", str(path), "--ground", "robot_0"]) == 2
    assert "relaunch" in json.loads(capsys.readouterr().out)["failures"][0]
    path.write_text("\n".join(json.dumps(r) for r in good_run()) + "\n")
    assert report.main(["judge", str(path), "--ground", "robot_0"]) == 0
