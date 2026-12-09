"""The live SubT run's success criteria, from recorded robot_state."""

import importlib.util
import json
import math
from pathlib import Path

import pytest

PATH = Path(__file__).parents[2] / "scripts/drone_run_report.py"
spec = importlib.util.spec_from_file_location("drone_run_report", PATH)
report = importlib.util.module_from_spec(spec)
spec.loader.exec_module(report)

SHARED = "component:shared"
# Swarm-SLAM's pre-solution sentinel: a robot's own map before any solution.
PRE_SOLUTION = [0, -1]


def state(t, robot, x, flight=None, by_peer=None, component=None, order=None):
    """A robot_states.jsonl record; `sim_s` runs with `t`. Each robot is
    alone in its own component, before any solution, unless told otherwise;
    in SHARED it holds optimizer 7's accepted solution at clock 12."""
    if order is None:
        order = [12, 7] if component == SHARED else PRE_SOLUTION
    return {
        "t": t,
        "sim_s": 1000.0 + t,
        "robot_id": robot,
        "pose": {"x": x, "y": 0.0, "z": 1.3 if flight else 0.2, "yaw": 0.0},
        "flight": flight,
        "peer_slam": {"by_peer": by_peer or {}},
        "live_mapping": {
            "component_id": component or f"component:{robot}",
            "solution_order": order,
        },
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


def test_an_anchors_pre_solution_product_is_not_a_merge():
    """The review's case: the drone adopted a joint solution anchored at
    robot_0 (same component ID), but robot_0 still publishes its
    pre-solution product; the merged view waits for a common accepted
    solution."""
    run = good_run()
    run[4]["live_mapping"]["solution_order"] = PRE_SOLUTION
    result = judge(run)
    assert result["merged_with"] == []
    assert "merge" in " ".join(report.report_failures(result))


@pytest.mark.parametrize(
    "drone_order, ground_order, merged",
    [
        ([40, 7], [12, 7], True),  # one optimizer, reports apart
        ([40, 7], [40, 8], False),  # different optimizers
        ([40, 7], None, False),  # no accepted solution known
        ([40, 7], [0, -1], False),
        ([0, -1], [0, -1], False),
        ([40, 7], [40], False),  # malformed
    ],
)
def test_a_merge_needs_a_common_accepted_solution(drone_order, ground_order, merged):
    run = good_run()
    run[3]["live_mapping"]["solution_order"] = drone_order
    run[4]["live_mapping"]["solution_order"] = ground_order
    assert (judge(run)["merged_with"] == ["robot_0"]) is merged


def test_a_pre_solution_publisher_in_the_component_holds_the_merge_back():
    """The assembler judges every publisher of the component together."""
    run = [
        state(0, "robot_0", 0.0, component=SHARED),
        state(0, "robot_1", 0.0, component=SHARED, order=PRE_SOLUTION),
        state(0, "robot_4", 0.0, flight("flying"), component=SHARED),
    ]
    assert report.merged_with(run, "robot_4", ["robot_0", "robot_1"]) == set()


SESSION = "6f6afc5c-9a34-4eb4-8243-731629872d25"


def assembler_accepts(orders):
    """Whether the merged-view assembler
    (swarmdeck_server/api/replica_components.py, ComponentCatalogue._resolve)
    assembles one component whose publishers hold `orders` (None: the
    envelope carries no solution_order)."""
    from swarmdeck_server.api.replica_components import (
        ComponentCatalogue,
        solution_order,
    )

    def normalizer(envelope):
        # As _normalize_envelope derives the two order fields.
        return {
            "robot_id": envelope["robot_id"],
            "session_id": SESSION,
            "map_epoch": 1,
            "run_id": "run",
            "revision": 1,
            "snapshot_id": envelope["robot_id"],
            "generated_at_ns": 1,
            "solution_order": solution_order(envelope),
            "solution_order_known": (
                "solution_order" in envelope and envelope["solution_order"] is not None
            ),
            "components": {
                SHARED: {"frame_id": "frame", "submaps": (), "tombstones": ()}
            },
        }

    envelopes = [
        {"robot_id": f"robot_{i}", "session_id": SESSION, "solution_order": order}
        for i, order in enumerate(orders)
    ]
    try:
        ComponentCatalogue(envelopes, normalizer=normalizer)._resolve((SESSION, SHARED))
    except (LookupError, ValueError):
        return False
    return True


@pytest.mark.parametrize(
    "orders",
    [
        [[3, 7], [5, 7]],
        [[3, 7], [3, 7], [9, 7]],
        [[3, 7], [3, 8]],
        [[3, 7], [0, -1]],
        [[0, -1], [0, -1]],
        [[3, 7], None],
        [None, None],
        [[3, 7]],
        [[0, -1]],
        [[3, 7], [3]],
        [[3, 7], [-1, 7]],
    ],
)
def test_the_merge_rule_is_the_merged_view_assemblers(orders):
    """The judge replicates the assembler's rule (it runs on the host without
    the server package); this pins the two together."""
    assert report.common_accepted_solution(orders) is assembler_accepts(orders)


def test_a_merge_is_a_shared_component_at_one_sample():
    run = [
        state(0, "robot_0", 0.0),
        state(0, "robot_1", 0.0),
        state(0, "robot_4", -4.0, flight("flying")),
        # Same component id, but at different moments: never merged.
        state(10, "robot_0", 1.0, component=SHARED),
        state(20, "robot_0", 2.0),
        state(20, "robot_4", -3.0, flight("flying"), component=SHARED),
        state(30, "robot_1", 3.0, component="component:second", order=[5, 3]),
        state(
            30,
            "robot_4",
            -2.0,
            flight("flying"),
            component="component:second",
            order=[6, 3],
        ),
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
    assert result["reference"] == [-16.5, 0.0]
    assert result["ground_farthest_m"] == pytest.approx(26.5)
    assert result["drone_farthest_m"] == pytest.approx(25.5)
    assert "ahead" in " ".join(report.report_failures(result))


def test_the_reference_is_the_mean_of_every_start_drone_included():
    run = [
        state(0, "robot_0", -14.5),
        state(0, "robot_1", -16.5),
        state(0, "robot_4", -18.5, flight("flying")),
        state(60, "robot_4", 20.5, flight("flying")),
    ]
    result = report.run_report(run, "robot_4", ["robot_0", "robot_1"], reserve_s=120.0)
    assert result["reference"] == [-16.5, 0.0]
    assert result["drone_farthest_m"] == pytest.approx(37.0)


SUBT_STARTS = {
    "robot_0": (-14.5, 1.0),
    "robot_1": (-14.5, -1.0),
    "robot_2": (-16.5, 1.0),
    "robot_3": (-16.5, -1.0),
    "robot_4": (-18.0, -3.0),
}


def test_the_subt_drone_pad_keeps_the_take_off_radius_clear():
    """The pad keeps the geometry-derived radius from the hangar walls and
    every ground robot's body, bounded by its spec's half-diagonal."""
    import yaml

    from adapters.drone_config import DroneConfig
    from adapters.landing_ground import takeoff_clearance_radius
    from swarmdeck_ros.src.swarmdeck_sim.scenario.spawn_fleet import robot_spec

    config = yaml.safe_load(
        (Path(__file__).parents[2] / "configs/5robot_subt_drone.yaml").read_text()
    )
    poses = config["map"]["start_poses"]
    pad = poses["robot_4"]
    assert (pad["x"], pad["y"]) == SUBT_STARTS["robot_4"]
    assert pad["z"] == 0.05
    # Facing the 3.3 m gate at (-10.5, 0) (diag-drone3 §1.4): the first
    # scouting plan, straight ahead, heads for the gate, not the front wall.
    assert pad["yaw"] == pytest.approx(
        math.atan2(0.0 - pad["y"], -10.5 - pad["x"]), abs=1e-3
    )
    spec = robot_spec("drone")
    flight = DroneConfig.from_session(
        config["fleet"], spec.flight, spec.footprint_radius, spec.base_height
    )
    radius = takeoff_clearance_radius(
        flight.takeoff_height_m, flight.base_height_m + spec.lidar_z
    )
    assert radius == pytest.approx(1.755)
    assert pad["x"] - (-20.0) > radius  # back wall
    assert 5.5 - abs(pad["y"]) > radius  # side walls
    for robot, pose in poses.items():
        if robot == "robot_4":
            continue
        platform = config["fleet"]["robot_types"].get(
            robot, config["fleet"]["robot_type"]
        )
        body_spec = robot_spec(platform)
        allowance = math.hypot(body_spec.length, body_spec.width) / 2
        gap = math.hypot(pose["x"] - pad["x"], pose["y"] - pad["y"])
        assert gap - allowance > radius, robot


def test_a_stationary_fleet_with_the_drone_over_its_pad_is_not_ahead():
    """configs/5robot_subt_drone.yaml's starts: the drone behind the fleet is
    farther from the fleet's centre than any ground robot without having
    explored anything."""
    trajectory = [
        (1000.0 + t, robot, x + (0.3 if robot == "robot_4" and t else 0.0), y)
        for t in (0.0, 600.0)
        for robot, (x, y) in SUBT_STARTS.items()
    ]
    result = report.run_report(
        [], "robot_4", sorted(SUBT_STARTS)[:4], reserve_s=120.0, trajectory=trajectory
    )
    assert result["drone_farthest_m"] > result["ground_farthest_m"]
    assert "ahead" in " ".join(report.report_failures(result))


@pytest.mark.parametrize("lead_m, ahead", [(5.5, True), (4.5, False)])
def test_ahead_needs_a_lead_of_more_than_five_metres(lead_m, ahead):
    run = [
        state(0, "robot_0", -14.5),
        state(0, "robot_4", -18.5, flight("flying")),
        state(60, "robot_0", 10.0),  # 26.5 m from the reference, -16.5
        state(60, "robot_4", 10.0 + lead_m, flight("flying")),
    ]
    result = judge(run)
    assert report.AHEAD_MARGIN_M == 5.0
    failures = " ".join(report.report_failures(result))
    assert ("ahead" not in failures) is ahead


def test_ahead_is_judged_at_the_same_time_not_on_whole_run_maxima():
    """The operator's ruling (diag-drone4 §5 D6): a 9-minute battery-limited
    sortie is not compared with 20 minutes of ground driving. The drone is
    ahead when, at some time while it flies, its farthest distance by then
    exceeds every ground robot's farthest by then by more than 5 m."""
    run = [
        state(0, "robot_0", 0.0),
        state(0, "robot_4", 0.0, flight("flying")),
        state(100, "robot_0", 20.0),
        state(100, "robot_4", 60.0, flight("flying")),  # 40 m ahead then
        state(700, "robot_4", 0.0, flight("landed")),
        state(1000, "robot_0", 150.0),  # far beyond the drone, later
    ]
    result = judge(run)
    assert result["ahead_metric"] == "same_time"
    assert result["drone_farthest_m"] == 60.0
    assert result["ground_farthest_m"] == 150.0  # whole-run, for context
    assert result["drone_lead_m"] == pytest.approx(40.0)
    assert result["drone_lead_at_s"] == 1100.0
    assert "ahead" not in " ".join(report.report_failures(result))


def test_a_lead_while_the_drone_is_landed_does_not_count():
    """Only times while it flies: a drone on a pad far from the fleet leads
    a fleet that has not left yet (reference 10 m: 20 m against 10 m)."""
    run = [
        state(0, "robot_0", 0.0),
        state(0, "robot_1", 0.0),
        state(0, "robot_4", 30.0, flight("landed")),
        state(10, "robot_0", 40.0),
        state(20, "robot_4", 30.0, flight("flying")),  # 20 m against 30 m
        state(30, "robot_4", 42.0, flight("flying")),  # 32 m against 30 m
    ]
    result = report.run_report(run, "robot_4", ["robot_0", "robot_1"], 120.0)
    assert result["drone_lead_m"] == pytest.approx(2.0)
    assert result["drone_lead_at_s"] == 1030.0
    assert "ahead" in " ".join(report.report_failures(result))


def test_same_time_ahead_on_ground_truth_uses_the_records_flight_times():
    """A trial: positions from trajectory.csv, the drone's flights from its
    robot_state records, on one simulated clock."""
    run = [
        state(0, "robot_4", -18.5, flight("landed")),
        state(10, "robot_4", -18.5, flight("flying")),
        state(300, "robot_4", 40.0, flight("landed")),
    ]
    trajectory = [
        (1000.0, "robot_0", -14.5, 0.0),
        (1000.0, "robot_4", -18.5, 0.0),
        (1100.0, "robot_0", 0.0, 0.0),
        (1100.0, "robot_4", 30.0, 0.0),  # flying: 46.5 m against 16.5 m
        (1400.0, "robot_0", 80.0, 0.0),
    ]
    result = judge(run, trajectory=trajectory)
    assert result["drone_lead_m"] == pytest.approx(30.0)
    assert result["drone_lead_at_s"] == 1100.0
    assert "ahead" not in " ".join(report.report_failures(result))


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
    assert result["drone_farthest_m"] == pytest.approx(21.5)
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


@pytest.mark.parametrize(
    "outcome, failure",
    [
        (
            {"error": "the space above is not clear"},
            "trial did not start: the space above is not clear",
        ),
        ({"error": None}, "trial did not start"),
        (None, "trial did not start"),
    ],
)
def test_judge_reports_a_trial_that_never_started(tmp_path, outcome, failure):
    import subprocess
    import sys

    if outcome is not None:
        (tmp_path / "outcome.json").write_text(json.dumps(outcome))
    process = subprocess.run(
        [sys.executable, str(PATH), "judge", str(tmp_path)],
        capture_output=True,
        text=True,
    )
    assert process.returncode == 2, process.stderr
    assert json.loads(process.stdout)["failures"] == [failure]
    assert process.stderr == ""


def test_judge_exits_nonzero_on_a_failed_criterion(tmp_path, capsys):
    run = good_run()
    run[9]["flight"]["state"] = "landed"
    path = tmp_path / "run.jsonl"
    path.write_text("\n".join(json.dumps(r) for r in run) + "\n")
    assert report.main(["judge", str(path), "--ground", "robot_0"]) == 2
    assert "relaunch" in json.loads(capsys.readouterr().out)["failures"][0]
    path.write_text("\n".join(json.dumps(r) for r in good_run()) + "\n")
    assert report.main(["judge", str(path), "--ground", "robot_0"]) == 0


# Flags (diag-drone3 fix 9): what failed silently in run drone-3mps.


def blocked(record):
    return {**record, "exploration_status": "blocked"}


def test_a_drone_blocked_while_airborne_is_flagged():
    run = [
        state(0, "robot_4", 0.0, flight("flying")),
        blocked(state(30, "robot_4", 4.8, flight("flying"))),
        blocked(state(576, "robot_4", 4.8, flight("flying"))),
        blocked(state(577, "robot_4", 4.8, flight("returning"))),
        blocked(state(590, "robot_4", 0.0, flight("landed", recharge=300.0))),
    ]
    flags = report.drone_flags(run, "robot_4")
    assert flags["blocked_airborne"] == [{"t": 30, "sim_s": 1030.0, "duration_s": 547}]
    assert "blocked while airborne for 547 s" in " ".join(flags["flags"])


def test_a_landing_that_starts_no_recharge_is_flagged():
    run = [
        state(0, "robot_4", 0.0, flight("flying")),
        state(10, "robot_4", -1.1, flight("landing")),
        state(20, "robot_4", -1.1, flight("landed", 116.5, alerts=["no_recharge"])),
        state(600, "robot_4", -1.1, flight("landed", 116.5, alerts=["no_recharge"])),
    ]
    flags = report.drone_flags(run, "robot_4")
    assert flags["landed_without_recharge"] == [
        {
            "t": 20,
            "sim_s": 1020.0,
            "alert": "no_recharge",
            "landed_away": False,
            "why": None,
        }
    ]
    assert "landed with no recharge" in " ".join(flags["flags"])


def test_a_landing_away_because_the_battery_no_longer_covered_the_return_is_flagged():
    """The supervisor's `landing_away` (return-persist): the return was given
    up for a safe site wherever the drone was, before the reserve."""
    run = [
        state(0, "robot_4", 0.0, flight("flying")),
        state(5, "robot_4", 40.0, flight("returning", 300.0, alerts=["return_retry"])),
        state(10, "robot_4", 40.0, flight("landing", 140.0, alerts=["landing_away"])),
        state(20, "robot_4", 40.0, flight("landed", 135.0, alerts=["no_recharge"])),
    ]
    flags = report.drone_flags(run, "robot_4")
    assert flags["landed_without_recharge"] == [
        {
            "t": 20,
            "sim_s": 1020.0,
            "alert": "no_recharge",
            "landed_away": True,
            "why": "the battery no longer covered the return",
        }
    ]
    text = " ".join(flags["flags"])
    assert "landed away: the battery no longer covered the return" in text


def test_a_good_run_raises_no_flags():
    flags = report.drone_flags(good_run(), "robot_4")
    assert flags == {
        "no_plan": [],
        "no_plan_periods": 0,
        "no_plan_returns": 0,
        "no_plan_landings": 0,
        "blocked_airborne": [],
        "landed_without_recharge": [],
        # Not recorded by this run's adapter.
        "occupied_starts": None,
        "short_of_goal_s": None,
        **{
            key: None
            for key in (
                "settling_s",
                "clearance_refusals",
                "failed_sites",
                "arrival_d2",
                "arrival_0_5m",
                "arrival_stopped_short",
                "intermediate",
                "ego_resends",
                "ego_handshake_resends",
                "ego_session_resends",
                "ego_restarts",
                "scouting_exclusion_publications",
                "lookahead_requests",
                "continuations",
                "continuations_refused",
                "continuations_same_target",
            )
        },
        "min_wall_clearance_m": None,
        "ego_down": [],
        "flags": [],
    }


def test_the_nearest_the_drone_came_to_seen_walls_is_reported_and_flagged():
    """Lane drone-door: passing walls at the footprint budget (no margin on
    top), the drone's tracking error is what is left; the adapter's
    `min_wall_clearance_m` is reported, flagged under the budget."""
    from adapters.drone_config import FOOTPRINT_RADIUS_M, adapter_pass_clearance_m

    assert report.WALL_CELL_BUDGET_M == adapter_pass_clearance_m(FOOTPRINT_RADIUS_M)
    run = [state(t, "robot_4", 5.0, flight("flying")) for t in (0, 10, 20)]
    for record, nearest in zip(run, (1.2, 0.19, None)):
        record["flight"]["min_wall_clearance_m"] = nearest
    flags = report.drone_flags(run, "robot_4")
    assert flags["min_wall_clearance_m"] == 0.19
    assert "came within 0.19 m of a seen wall's cells" in " ".join(flags["flags"])
    assert report.run_report(run, "robot_4", [], 0.0)["min_wall_clearance_m"] == 0.19
    run[1]["flight"]["min_wall_clearance_m"] = 0.31
    assert not any(
        "seen wall" in f for f in report.drone_flags(run, "robot_4")["flags"]
    )


def counted(record, occupied, short):
    record["flight"].update(occupied_starts=occupied, short_of_goal_s=short)
    return record


def test_occupied_starts_and_time_short_of_goals_are_flagged():
    """diag-drone4 §5 G3: four occupied starts and about 4 min hovering
    short of EGO goals went unflagged in run drone-r2. The adapter's
    counters are cumulative; the window counts what they gained in it,
    across an adapter restart too."""
    run = [
        counted(state(0, "robot_4", 0.0, flight("flying")), 2, 30.0),
        counted(state(100, "robot_4", 5.0, flight("flying")), 4, 150.5),
        counted(state(200, "robot_4", 5.0, flight("flying")), 1, 10.0),  # restart
        counted(state(300, "robot_4", 5.0, flight("flying")), 1, 12.0),
    ]
    flags = report.drone_flags(run, "robot_4")
    assert flags["occupied_starts"] == 3
    assert flags["short_of_goal_s"] == pytest.approx(132.5)
    text = " ".join(flags["flags"])
    assert "3 occupied start(s)" in text
    assert "132 s hovering short of EGO goals" in text


def test_settling_is_reported_but_not_flagged_as_waste():
    keys = (
        "settling_s",
        "clearance_refusals",
        "failed_sites",
        "arrival_d2",
        "arrival_0_5m",
        "intermediate",
        "ego_resends",
        "ego_handshake_resends",
        "ego_session_resends",
        "ego_restarts",
        "scouting_exclusion_publications",
    )
    run = [state(t, "robot_4", 5.0, flight("flying")) for t in (0, 10)]
    for i, record in enumerate(run):
        record["flight"].update({key: i * 3 for key in keys})
        record["flight"]["short_of_goal_s"] = 0
    flags = report.drone_flags(run, "robot_4")
    result = report.run_report(run, "robot_4", [], 0.0)
    for key in keys:
        assert flags[key] == 3
        assert result[key] == 3
    assert not flags["flags"]


def test_a_ground_robot_that_never_leaves_its_start_area_is_flagged():
    """diag-drone4 §0: robot_3 (the Spot) moved 1.09 m in the whole run,
    never farther than 0.64 m from its start. Flagged, never failed."""
    run = good_run() + [
        state(0, "robot_3", -16.5),
        state(500, "robot_3", -15.9),
    ]
    result = report.run_report(run, "robot_4", ["robot_0", "robot_3"], 120.0)
    assert result["stayed_at_start"] == [
        {"robot": "robot_3", "farthest_m": pytest.approx(0.6)}
    ]
    assert "robot_3 never left its start area (0.6 m" in " ".join(result["flags"])
    assert "robot_3" not in " ".join(report.report_failures(result))


def test_the_judge_reports_the_flags_but_fails_on_the_criteria_only():
    result = judge(good_run())
    assert result["flags"] == []
    run = good_run()
    run.insert(5, blocked(state(21, "robot_4", 60.0, flight("flying"))))
    run.insert(6, blocked(state(40, "robot_4", 60.0, flight("flying"))))
    result = judge(run)
    assert result["flags"] and not report.report_failures(result)


def swapped(record, pct):
    record["flight"]["battery_pct"] = pct
    return record


def test_an_instant_battery_swap_is_a_recharge():
    """Review r0 M1: with recharge_s 0 the battery is full at touchdown and
    no countdown is ever recorded; that is a recharge, not its absence."""
    run = [
        swapped(state(0, "robot_4", 0.0, flight("flying")), 20.0),
        swapped(state(10, "robot_4", 0.0, flight("landing")), 19.5),
        swapped(state(20, "robot_4", 0.0, flight("landed")), 100.0),
        swapped(state(22, "robot_4", 0.0, flight("taking_off")), 100.0),
    ]
    assert report.drone_flags(run, "robot_4")["landed_without_recharge"] == []
    assert report.relaunched_after_recharge(run, "robot_4")


def test_a_landing_whose_battery_stays_low_is_still_flagged():
    run = [
        swapped(state(0, "robot_4", 0.0, flight("flying")), 20.0),
        swapped(state(20, "robot_4", 0.0, flight("landed")), 19.4),
        swapped(state(40, "robot_4", 0.0, flight("landed")), 19.4),
    ]
    assert report.drone_flags(run, "robot_4")["landed_without_recharge"]


def test_an_instant_swap_after_a_short_flight_is_a_recharge():
    """Review r1 M3: landed at 99.8 % and swapped to 100 %: an increase to
    full charge on the ground, whatever it started from."""
    run = [
        swapped(state(0, "robot_4", 0.0, flight("flying")), 99.8),
        swapped(state(10, "robot_4", 0.0, flight("landed")), 100.0),
        swapped(state(12, "robot_4", 0.0, flight("taking_off")), 100.0),
    ]
    assert report.drone_flags(run, "robot_4")["landed_without_recharge"] == []
    assert report.relaunched_after_recharge(run, "robot_4")


def test_a_full_battery_that_never_drained_is_no_recharge():
    run = [
        swapped(state(0, "robot_4", 0.0, flight("flying")), 100.0),
        swapped(state(10, "robot_4", 0.0, flight("landed")), 100.0),
    ]
    assert report.drone_flags(run, "robot_4")["landed_without_recharge"]


def test_each_ego_down_period_is_counted_and_flagged():
    """Lane ego-health: EGO-Planner down while airborne (the supervisor's
    `ego_down` alert), each period with its length and how it ended."""
    run = [
        state(0, "robot_4", 0.0, flight("flying")),
        state(10, "robot_4", 5.0, flight("flying", alerts=["ego_down"])),
        state(14, "robot_4", 5.0, flight("flying", alerts=["ego_down"])),
        state(16, "robot_4", 5.0, flight("flying", alerts=["ego_recovered"])),
        state(100, "robot_4", 8.0, flight("flying", alerts=["ego_down"])),
        state(
            121,
            "robot_4",
            8.0,
            flight("landing", 600.0, alerts=["ego_down", "landing_away"]),
        ),
        state(130, "robot_4", 8.0, flight("landed", 590.0, alerts=["no_recharge"])),
    ]
    flags = report.drone_flags(run, "robot_4")
    assert flags["ego_down"] == [
        {"t": 10, "sim_s": 1010.0, "duration_s": 6, "ended": "recovered"},
        {"t": 100, "sim_s": 1100.0, "duration_s": 30, "ended": "landed"},
    ]
    text = " ".join(flags["flags"])
    assert "EGO-Planner down 2 time(s) while airborne" in text
    assert "landed away: the trajectory planner was down" in text
    assert "battery no longer covered" not in text
    result = report.run_report(run, "robot_4", [], 120.0)
    assert result["ego_down"] == flags["ego_down"]


def test_a_landing_away_keeps_its_initiating_reason_through_a_recovery():
    """Review r1 #5: EGO back during the landing it caused clears
    `ego_down`; the landing stays one for a planner down."""
    run = [
        state(0, "robot_4", 0.0, flight("flying")),
        state(10, "robot_4", 5.0, flight("flying", alerts=["ego_down"])),
        state(
            31,
            "robot_4",
            5.0,
            flight("landing", 600.0, alerts=["ego_down", "landing_away"]),
        ),
        state(
            33,
            "robot_4",
            5.0,
            flight("landing", 598.0, alerts=["ego_recovered", "landing_away"]),
        ),
        state(40, "robot_4", 5.0, flight("landed", 590.0, alerts=["no_recharge"])),
    ]
    flags = report.drone_flags(run, "robot_4")
    assert flags["landed_without_recharge"][0]["why"] == (
        "the trajectory planner was down"
    )


def test_the_landing_away_reason_comes_from_its_message():
    landing = flight("landing", 600.0)
    landing["alerts"] = [
        {
            "code": "landing_away",
            "level": "warn",
            "message": "Trajectory planner down for 20 s: landing at a safe site "
            "5.0 m from home; no recharge will follow",
        }
    ]
    run = [
        state(0, "robot_4", 0.0, flight("flying")),
        state(10, "robot_4", 5.0, landing),
        state(20, "robot_4", 5.0, flight("landed", 590.0)),
    ]
    flags = report.drone_flags(run, "robot_4")
    assert flags["landed_without_recharge"][0]["why"] == (
        "the trajectory planner was down"
    )


def test_an_explicit_battery_landing_is_not_blamed_on_a_planner_down_too():
    """Review r2 #2: the battery landing began within the outage grace;
    `ego_down` is raised with it, but the landing says why it was made."""
    landing = flight("landing", 130.0, alerts=["ego_down"])
    landing["alerts"].append(
        {
            "code": "landing_away",
            "level": "warn",
            "message": "Battery no longer covers the return with a landing to "
            "spare (130 s left; home needs 140 s, this site 125 s, reserve "
            "included): landing at a safe site 30.0 m from home; no recharge "
            "will follow",
        }
    )
    run = [
        state(0, "robot_4", 0.0, flight("flying")),
        state(5, "robot_4", 30.0, flight("returning", 140.0, alerts=["ego_down"])),
        state(10, "robot_4", 30.0, landing),
        state(20, "robot_4", 30.0, flight("landed", 125.0)),
    ]
    flags = report.drone_flags(run, "robot_4")
    assert flags["landed_without_recharge"][0]["why"] == (
        "the battery no longer covered the return"
    )


def test_no_plan_period_counts_include_active_waiting_and_escalations():
    run = []
    for t, status, nav, name, alerts in [
        (0, "waiting", "idle", "flying", []),
        (30, "exploring", "active", "flying", []),
        (40, "waiting", "succeeded", "flying", []),
        (101, "stopped", "idle", "returning", ["no_plan"]),
        (110, "stopped", "failed", "returning", ["no_plan", "return_retry"]),
        (140, "stopped", "idle", "landing", ["no_plan", "landing_away"]),
        (150, "stopped", "idle", "landed", []),
    ]:
        row = state(t, "robot_4", 8, flight(name, alerts=alerts))
        row.update(exploration_status=status, nav_status=nav)
        for alert in row["flight"]["alerts"]:
            if alert["code"] == "landing_away":
                alert["message"] = (
                    "No plan and return refused for 30 s: landing at a safe site"
                )
        run.append(row)
    flags = report.drone_flags(run, "robot_4")
    assert flags["no_plan_periods"] == 2
    assert flags["no_plan_returns"] == 1
    assert flags["no_plan_landings"] == 1
    assert flags["no_plan"][1]["duration_s"] == 61
    assert flags["no_plan"][1]["escalations"] == ["return", "landing_away"]


def test_no_plan_reporting_excludes_ego_down_and_executing_paths():
    rows = [
        state(0, "robot_4", 8, flight("flying", alerts=["ego_down"])),
        state(100, "robot_4", 8, flight("flying")),
    ]
    for row in rows:
        row.update(exploration_status="waiting", nav_status="active")
    assert report.drone_flags(rows, "robot_4")["no_plan_periods"] == 0


def test_no_plan_landing_reason_is_not_mislabelled_battery():
    f = flight("landing", alerts=["landing_away", "no_plan"])
    f["alerts"][0][
        "message"
    ] = "No plan and return refused for 30 s: landing at a safe site"
    assert report._landing_away_reason(f) == "no plan and return refused"


@pytest.mark.parametrize("new_telemetry", [False, True])
def test_no_plan_report_does_not_credit_battery_return_or_emergency(new_telemetry):
    rows = []
    for t, name, codes in [
        (0, "flying", []),
        (100, "returning", ["low_battery_return"]),
        (140, "emergency_landing", ["emergency_landing"]),
    ]:
        row = state(t, "robot_4", 8, flight(name, alerts=codes))
        row.update(
            exploration_status="waiting" if name == "flying" else "stopped",
            nav_status="idle",
        )
        if new_telemetry:
            row["flight"]["no_plan_s"] = 0 if name == "flying" else None
        rows.append(row)
    flags = report.drone_flags(rows, "robot_4")
    assert flags["no_plan_periods"] == 1
    assert flags["no_plan_returns"] == flags["no_plan_landings"] == 0


def test_no_plan_report_does_not_credit_battery_landing_after_no_plan_return():
    rows = [
        state(0, "robot_4", 8, flight("flying")),
        state(100, "robot_4", 8, flight("returning", alerts=["no_plan"])),
        state(140, "robot_4", 8, flight("landing", alerts=["no_plan", "landing_away"])),
    ]
    rows[0].update(exploration_status="waiting", nav_status="idle")
    rows[2]["flight"]["alerts"][1]["message"] = "Battery no longer covers the return"
    flags = report.drone_flags(rows, "robot_4")
    assert flags["no_plan_returns"] == 1
    assert flags["no_plan_landings"] == 0


def test_no_plan_report_credits_explicit_vertical_descent():
    rows = [
        state(0, "robot_4", 8, flight("flying")),
        state(100, "robot_4", 8, flight("returning", alerts=["no_plan"])),
        state(140, "robot_4", 8, flight("landing", alerts=["landing_away"])),
    ]
    rows[0].update(exploration_status="waiting", nav_status="idle")
    rows[2]["flight"]["alerts"][0]["message"] = "no route and no site: vertical descent"
    flags = report.drone_flags(rows, "robot_4")
    assert flags["no_plan_returns"] == flags["no_plan_landings"] == 1
    assert report._landing_away_reason(rows[2]["flight"]) == report.LANDED_AWAY_NO_PLAN


def test_reads_archived_wall_refusal_evidence_when_present(tmp_path):
    assert report.wall_refusal_evidence(tmp_path, "robot_4") is None
    (tmp_path / "obstacle_cells.jsonl").write_text(
        json.dumps(
            dict(
                robot_id="robot_4",
                reason="narrow free run",
                offenders=[dict(distance_m=0.18)],
                cells=[],
            )
        )
        + "\n"
    )
    (tmp_path / "obstacle_cells_stats.json").write_text(
        json.dumps(dict(dropped=3, malformed=2))
    )
    result = report.wall_refusal_evidence(tmp_path, "robot_4")
    assert result["events"] == 1 and result["archive_dropped"] == 3
    assert result["malformed"] == 2
    assert result["min_offender_distance_m"] == 0.18


# ------------------------------------------- lane drone-smooth: stop-and-go


def scouting(t, x, status="exploring", state_name="flying", z=1.3):
    record = state(t, "robot_4", x, flight(state_name))
    record["exploration_status"] = status
    record["pose"]["z"] = z
    return record


def test_time_below_0_2_mps_while_exploring_is_measured_per_stop():
    """The stop-and-go between scouting routes (lane drone-smooth): each
    stretch the drone, flying and exploring, moved slower than 0.2 m/s."""
    run = [
        scouting(0.0, 0.0),
        scouting(1.0, 1.0),
        scouting(2.0, 2.0),
        # Stopped 1.5 s between two routes.
        scouting(2.5, 2.02),
        scouting(3.0, 2.03),
        scouting(3.5, 2.04),
        scouting(4.5, 3.0),
        # A climb is motion too.
        scouting(5.5, 3.0, z=2.3),
        # Stopped again, 1 s.
        scouting(6.0, 3.0, z=2.3),
        scouting(6.5, 3.0, z=2.3),
        scouting(7.5, 4.0, z=2.3),
        # Hovering while exploration is blocked, then landed: not counted.
        scouting(8.5, 4.0, status="blocked", z=2.3),
        scouting(20.0, 4.0, status="blocked", z=2.3),
        scouting(30.0, 4.0, state_name="landed", z=0.1),
        scouting(40.0, 4.0, state_name="landed", z=0.1),
    ]
    stops = report.exploring_stops(run, "robot_4")
    assert stops["below_0_2_mps_s"] == pytest.approx(2.5)
    assert stops["stops"] == 2
    assert stops["median_stop_s"] == pytest.approx(1.25)
    assert stops["longest_stop_s"] == pytest.approx(1.5)
    assert stops["exploring_s"] == pytest.approx(7.5)
    assert judge(run)["exploring_stops"] == stops


def test_route_continuity_counters_are_reported():
    run = good_run()
    run[3]["flight"].update(continuations=0, lookahead_requests=0)
    run.append(
        state(
            600,
            "robot_4",
            40.0,
            {
                **flight("flying"),
                "continuations": 7,
                "lookahead_requests": 9,
                "arrival_stopped_short": 2,
            },
        )
    )
    result = judge(run)
    assert result["continuations"] == 7
    assert result["lookahead_requests"] == 9
