"""The full-run trial's metrics and pure runner helpers, without a stack."""

import json
import math
import os
import struct
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from tools import sim_trial, sim_trial_metrics as metrics, sim_trial_recorder


@pytest.fixture(autouse=True)
def no_processes(monkeypatch):
    """No test here may start docker, sim-up or any other process."""

    def refuse(*args, **kwargs):
        raise AssertionError(f"a test started a process: {args}")

    monkeypatch.setattr(sim_trial.subprocess, "run", refuse)
    monkeypatch.setattr(sim_trial.subprocess, "Popen", refuse)


def sdpg(surfaces, free, occupied=()):
    meta = {
        "resolution_m": 0.2,
        "occupied_count": len(occupied),
        "free_count": len(free),
        "surface_count": len(surfaces),
    }
    header = json.dumps(meta).encode()
    body = b"".join(struct.pack("<qqq", *v) for v in occupied)
    body += b"".join(struct.pack("<qqq", *v) for v in free)
    body += b"".join(struct.pack("<qqd", *v) for v in surfaces)
    return b"SDMGRID1" + struct.pack("<I", len(header)) + header + body


def test_sdpg_parses_the_native_layout_and_rejects_a_short_file():
    raw = sdpg([(1, 2, -0.1)], [(1, 2, 0), (1, 2, 1)], [(5, 5, 5)])
    meta, occupied, free, surfaces = metrics.parse_sdpg(raw)
    assert meta["resolution_m"] == 0.2
    assert occupied.tolist() == [[5, 5, 5]]
    assert free.tolist() == [[1, 2, 0], [1, 2, 1]]
    assert surfaces["z"].tolist() == [-0.1]
    with pytest.raises(ValueError):
        metrics.parse_sdpg(raw[:-1])
    with pytest.raises(ValueError):
        metrics.parse_sdpg(b"NOTAGRID" + raw[8:])


def test_floor_needs_two_free_voxels_above_and_keeps_the_highest_surface():
    # Surface z -0.1 lies in level -1: needs levels 0 and 1 free. Cell (2, 0)
    # has two surfaces; the upper (level 0, needs 1 and 2) is the floor.
    surfaces = np.array(
        [(0, 0, -0.1), (1, 0, -0.1), (2, 0, 0.1), (2, 0, 0.15)],
        dtype=[("x", "<i8"), ("y", "<i8"), ("z", "<f8")],
    )
    free = np.array([(0, 0, 0), (0, 0, 1), (1, 0, 0), (2, 0, 1), (2, 0, 2)])
    points = metrics.floor_points(surfaces, free)
    assert np.allclose(points, [[0.1, 0.1, -0.1], [0.5, 0.1, 0.15]])
    assert metrics.floor_points(surfaces[:0], free).shape == (0, 3)


def test_floor_columns_are_placed_in_the_world_and_deduplicated():
    points = [(0.1, 0.1, 0.0), (0.15, 0.12, 0.0), (1.1, 0.1, 0.0)]
    assert metrics.floor_columns(points, metrics.se2_matrix(0, 0, 0)) == {
        (0, 0),
        (5, 0),
    }
    # A quarter turn about the origin and a shift of (-14.5, 1).
    placed = metrics.floor_columns(
        [(1.1, 0.1, 0.0)], metrics.se2_matrix(-14.5, 1.0, math.pi / 2)
    )
    assert placed == {(math.floor(-14.6 / 0.2), math.floor(2.1 / 0.2))}


def test_redriven_counts_own_and_peer_tracks_older_than_a_minute():
    rows = [(0, 0, 0, 0, 0), (60, 1, 1, 0, 0), (61, 1, 2, 0, 0), (62, 1, 4.1, 0, 0)]
    totals = metrics.redriven(rows)
    assert totals[0]["redriven_m"] == 0
    # 60 -> 61 ends 2 m from robot 0's point, which is 61 s old by then.
    assert totals[1]["redriven_m"] == pytest.approx(1.0)
    assert totals[1]["distance_m"] == pytest.approx(3.1)
    # A robot's own track counts too, once old enough.
    own = [(0, "r", 0, 0, 0), (30, "r", 5, 0, 0), (100, "r", 0.5, 0, 0)]
    assert metrics.redriven(own)["r"]["redriven_m"] == pytest.approx(4.5)
    # Height separates floors.
    floors = [(0, "a", 0, 0, 0), (100, "b", 0, 0, 5), (101, "b", 0.5, 0, 5)]
    assert metrics.redriven(floors)["b"]["redriven_m"] == 0


def test_stuck_minutes_need_a_whole_minute_within_half_a_metre():
    rows = []
    for t in range(0, 180):
        # Robot a: parked for the first minute, drives in the second, rocks
        # 0.3 m in the third.
        x = 0.0 if t < 60 else (t - 60) * 0.5 if t < 120 else 30 + 0.3 * (t % 2)
        rows.append((1000.0 + t, "a", x, 0.0, 0.0))
        rows.append((1000.0 + t, "b", t * 1.0, 0.0, 0.0))
    stuck = metrics.stuck_robot_minutes(rows, 1000.0, 1180.0)
    assert stuck == {"a": 2, "b": 0}
    # Samples outside the trial are ignored.
    assert metrics.stuck_robot_minutes(rows, 1000.0, 1060.0) == {"a": 1, "b": 0}


def test_wall_to_sim_follows_a_changing_real_time_factor():
    to_sim = metrics.wall_to_sim([(100.0, 10.0), (110.0, 20.0), (130.0, 30.0)])
    assert to_sim(105.0) == pytest.approx(15.0)
    assert to_sim(120.0) == pytest.approx(25.0)
    assert to_sim(140.0) == pytest.approx(40.0)
    with pytest.raises(ValueError):
        metrics.wall_to_sim([])


def test_the_real_time_factor_is_judged_against_the_configured_one():
    # A scenario paced at 0.7: three minutes held, one at 0.6, one at 0.9.
    pairs, wall, sim = [], 1000.0, 80.0
    for factor in (0.7, 0.7, 0.6, 0.9, 0.7):
        for _ in range(600):
            pairs.append((wall, sim))
            sim, wall = sim + 0.1, wall + 0.1 / factor
    pairs.append((wall, sim))
    rtf = metrics.realtime_factor(pairs, 80.0, 380.0, 0.7)
    assert rtf["by_minute"] == pytest.approx([0.7, 0.7, 0.6, 0.9, 0.7], abs=0.005)
    assert (rtf["configured"], rtf["below"], rtf["above"]) == (0.7, [3], [4])
    assert rtf["overall"] == pytest.approx(
        300 / (180 / 0.7 + 100 + 60 / 0.9), abs=0.002
    )
    note = sim_trial.realtime_factor_note(rtf)
    assert "real-time factor 0.71 of 0.7" in note
    assert "BELOW it in minutes 3: rerun" in note and "ABOVE it in minutes 4" in note
    # Within 5 % of the factor is held (fleet6-integ4-r1: 0.679 of 0.7 in its
    # worst minute); an unpaced run (factor 0) is never flagged.
    held = metrics.realtime_factor(pairs[:1201], 80.0, 200.0, 0.73)
    assert held["below"] == held["above"] == []
    assert "rerun" not in sim_trial.realtime_factor_note(held)
    assert metrics.realtime_factor(pairs[:1201], 80.0, 200.0, 0.74)["below"] == [1, 2]
    unpaced = metrics.realtime_factor(pairs, 80.0, 380.0, 0)
    assert unpaced["below"] == unpaced["above"] == []
    # A run saved before the factor was recorded is judged against real time.
    assert sim_trial.realtime_factor_note(None) == ""
    fleet, single = (
        "/app/configs/6robot_subt_drone.yaml",
        "/app/configs/1robot_subt_bunker.yaml",
    )
    assert sim_trial.configured_simulation(fleet, "realtime_factor", 1.0) == 0.6
    assert sim_trial.configured_simulation(single, "realtime_factor", 1.0) == 1.0
    assert sim_trial.configured_simulation(None, "realtime_factor", 1.0) == 1.0
    # the fleet scenario states its odometry drift; a scenario that does not has none
    assert sim_trial.configured_simulation(fleet, "odometry_drift_percent", 0.0) == 0.2
    assert sim_trial.configured_simulation(single, "odometry_drift_percent", 0.0) == 0.0


def test_stalled_executor_ticks_are_counted_and_flagged():
    lines = [
        (
            1010.0,
            "[WARN] [1.0] [swarmdeck_adapter_sim]: [robot_1] executor tick ran 31.6 s after the one before",
        ),
        (
            1010.0,
            "[WARN] [1.0] [swarmdeck_adapter_sim]: [robot_0] executor tick ran 31.6 s after the one before",
        ),
        (
            1200.0,
            "[WARN] [1.0] [swarmdeck_adapter_sim]: [robot_1] executor tick ran 182.6 s after the one before",
        ),
        (
            1201.0,
            "[WARN] [1.0] [swarmdeck_adapter_sim]: [robot_1] robot did not move as commanded",
        ),
    ]
    stalls = metrics.tick_gaps(lines, lambda wall: wall - 500.0)
    assert stalls["missed_s"] == {"robot_0": 31.6, "robot_1": 214.2}
    assert stalls["gaps"][2] == {"robot": "robot_1", "sim_s": 700.0, "gap_s": 182.6}
    note = sim_trial.tick_gap_note(stalls)
    assert "executor ticks STALLED 214 s (robot_1, 2 gaps): rerun" in note
    assert stalls["spoiling"] == 3
    assert sim_trial.tick_gap_note(metrics.tick_gaps(lines[3:], float)) == ""
    assert sim_trial.tick_gap_note(None) == ""
    # Late, but not for long enough to spoil the run: reported, not flagged.
    late = metrics.tick_gaps(
        [(10.0, "[robot_2] executor tick ran 1.4 s after the one before")] * 2, float
    )
    assert late["spoiling"] == 0
    assert (
        sim_trial.tick_gap_note(late) == ", executor ticks late 2 times, 1.4 s at most"
    )


def test_log_window_uses_docker_timestamps():
    lines = [
        "2026-09-27T11:11:19.647818431Z [WARN] early",
        "2026-09-27T11:11:21.000000000Z [WARN] inside",
        "no timestamp",
        "2026-09-27T11:11:30Z [WARN] late",
    ]
    start = metrics.log_wall_s(lines[1]) - 0.5
    inside = metrics.window_lines(lines, start, start + 5)
    assert [line for _, line in inside] == [lines[1]]


# Lines exactly as the simulation adapter logged them in run 9.
SIM_LOG = [
    "2026-09-27T10:58:58.514088447Z [WARN] [1790506738.514002759] "
    "[swarmdeck_adapter_sim]: [robot_2] tilt 25° past the 25° limit (roll -23°, "
    "pitch 12°); replanning; cancelling the route as a controller no-progress "
    "failure",
    "2026-09-27T10:58:58.514399337Z [WARN] [1790506738.514370563] "
    "[swarmdeck_adapter_sim]: [robot_2] skipping wedge escape: tilt failure; "
    "leaving recovery to the planner",
    "2026-09-27T11:05:42.926700964Z [WARN] [1790507142.926603989] "
    "[swarmdeck_adapter_sim]: [robot_2] tilt rising 12° in 0.1 s without progress "
    "(0.08 m; roll -2°, pitch 13°); cancelling the route as a controller "
    "no-progress failure",
    "2026-09-27T11:11:19.647818431Z [WARN] [1790507479.646961034] "
    "[swarmdeck_adapter_sim]: [robot_0] tilt 32° exceeds the 30° terminal limit "
    "(roll -13°, pitch 29°); cancelling the route as a controller no-progress "
    "failure",
    "2026-09-27T11:11:19.650770095Z [WARN] [1790507479.649937555] "
    "[swarmdeck_adapter_sim]: [robot_0] exploration: controller failed without "
    "no-progress evidence: tilt 32° exceeds the 30° terminal limit (roll -13°, "
    "pitch 29°)",
]


def test_tilt_trips_are_classified_and_located_on_the_ground_truth():
    walls = [metrics.log_wall_s(line) for line in SIM_LOG]
    to_sim = metrics.wall_to_sim([(walls[0], 100.0), (walls[0] + 1000, 1100.0)])
    rows = [
        (100.0, "robot_2", 98.9, -4.4, -3.0),
        (504.0, "robot_2", 58.0, -75.0, -4.0),
        (841.0, "robot_0", 16.9, -61.7, -4.7),
    ]
    trips = metrics.tilt_trips(list(zip(walls, SIM_LOG)), to_sim, rows)
    assert [(t["robot"], t["kind"]) for t in trips] == [
        ("robot_2", "limit"),
        ("robot_2", "rising"),
        ("robot_0", "terminal"),
    ]
    assert (trips[0]["x"], trips[0]["y"]) == (98.9, -4.4)
    assert (trips[2]["x"], trips[2]["y"], trips[2]["z"]) == (16.9, -61.7, -4.7)
    assert trips[2]["sim_s"] == pytest.approx(100.0 + walls[3] - walls[0])
    assert metrics.tilt_trips(list(zip(walls, SIM_LOG)), to_sim)[0]["x"] is None


# Lines exactly as the simulation adapter logged them in run 13 (diag-run13),
# plus the tilted-recovery line the adapter logs since sd-run13.
RUN13_SIM_LOG = [
    "2026-09-29T00:41:29.031009754Z [WARN] [1790642489.030961688] "
    "[swarmdeck_adapter_sim]: [robot_2] skipping wedge escape: roll or pitch "
    "exceeds 8°; leaving recovery to the planner",
    "2026-09-29T00:41:29.033412465Z [WARN] [1790642489.033369881] "
    "[swarmdeck_adapter_sim]: [robot_2] exploration: controller failed; "
    "requesting a fresh MGG plan: Controller patience exceeded; error_code=104; "
    "tilted recovery; replanning",
    "2026-09-29T00:16:39.928490616Z [WARN] [1790640999.927440659] "
    "[swarmdeck_adapter_sim]: [robot_2] yielding to peer robot_3 (predicted gap "
    "0.87 m < 0.91 m within horizon 1.63 s; now 2.13 m, pose age 0.33 s, speed "
    "0.00 m/s); cancelling the route as a peer yield",
    "2026-09-29T00:16:39.932697014Z [WARN] [1790640999.932481914] "
    "[swarmdeck_adapter_sim]: [robot_2] exploration: yielding to peer robot_3 "
    "(predicted gap 0.87 m < 0.91 m within horizon 1.63 s; now 2.13 m, pose age "
    "0.33 s, speed 0.00 m/s); holding 4.0 s before a fresh MGG plan",
    "2026-09-29T00:16:41.000000000Z [WARN] [1] [swarmdeck_adapter_sim]: "
    "[robot_1] waiting for peer robot_3 to depart (departure priority: waiting "
    "1.0 s more for the higher id to stand still; predicted gap 0.50 m, required "
    "0.91 m, horizon 1.80 s; now 1.60 m, pose age 0.10 s, speed 0.00 m/s); "
    "cancelling the route as a departure-priority wait",
    "2026-09-29T01:00:30.100000000Z [INFO] [1] [swarmdeck_adapter_sim]: "
    "[robot_0] reservation invalidated by material map correction: token (1, "
    "531600000000); correction revision 3 -> 4",
]

TILTED_RECOVERY_LINE = (
    "2026-09-30T00:41:29.031009754Z [WARN] [1] [swarmdeck_adapter_sim]: "
    "[robot_2] tilted recovery (roll 3°, pitch -11°): Controller patience "
    "exceeded; error_code=104"
)


def _timed(lines):
    return [(metrics.log_wall_s(line), line) for line in lines]


FIXTURES = Path(__file__).parent / "fixtures"


def test_tilted_recovery_zones_count_as_tilt_trips():
    to_sim = lambda wall: wall - 1790640000.0  # noqa: E731
    trips = metrics.tilt_trips(_timed(RUN13_SIM_LOG), to_sim)
    # Run 13's off-2 Scout: 0 trips reported, though its zone boxed it in.
    assert [(t["robot"], t["kind"]) for t in trips] == [("robot_2", "tilted_recovery")]
    assert trips[0]["sim_s"] == pytest.approx(2489.031, abs=1e-3)
    # Since sd-run13 each tilted recovery logs one line of its own; the older
    # "skipping wedge escape" line then accompanies only a refused retreat.
    current = [TILTED_RECOVERY_LINE, RUN13_SIM_LOG[0]]
    (trip,) = metrics.tilt_trips(_timed(current), to_sim)
    assert trip["kind"] == "tilted_recovery"
    assert trip["reason"] == (
        "tilted recovery (roll 3°, pitch -11°): Controller patience exceeded; "
        "error_code=104"
    )


def test_peer_stops_and_reservation_invalidations_are_counted_per_robot():
    counts = metrics.adapter_events(_timed(RUN13_SIM_LOG))
    assert counts == {
        "robot_0": {"yields": 0, "priority_waits": 0, "reservation_invalidations": 1},
        "robot_1": {"yields": 0, "priority_waits": 1, "reservation_invalidations": 0},
        "robot_2": {"yields": 1, "priority_waits": 0, "reservation_invalidations": 0},
    }


MGG_PREFIX = "2026-09-29T01:00:32.140078311Z [mggplanner_node-1] [WARN] [1] "


def test_no_map_refusals_come_from_the_planner_log():
    lines = [
        "2026-09-29T00:01:33.365651348Z [mggplanner_node-1] [WARN] [1] "
        "[robot_1.mgg.mggplanner_node]: plan request refused: no map",
        MGG_PREFIX + "[robot_0.mgg.mggplanner_node]: plan request refused: no map",
        MGG_PREFIX + "[robot_0.mgg.mgg_pci]: planner returned no path; retrying "
        "in 1.0 s",
    ]
    assert metrics.no_map_refusals(_timed(lines)) == {"robot_0": 1, "robot_1": 1}


def test_departures_observe_drone_first_instead_of_inferred_fleet_order():
    events = [
        {"kind": "local_request", "robot_id": f"robot_{robot}", "wall": wall}
        for wall, robot in [(100.1, 4), (100.2, 0), (130.2, 1), (160.2, 2), (190.2, 3)]
    ]
    events.append({"kind": "local_request", "robot_id": "robot_4", "wall": 200.0})
    events.insert(1, {"kind": "local_plan", "robot_id": "robot_5", "wall": 100.15})
    assert metrics.departures(events, lambda wall: wall - 100.0) == pytest.approx(
        {
            "robot_4": 0.1,
            "robot_0": 0.2,
            "robot_1": 30.2,
            "robot_2": 60.2,
            "robot_3": 90.2,
        }
    )


def test_the_cslam_gate_counts_come_from_the_last_pre_solve():
    def gate(stamp, decisions):
        return (
            f"2026-09-29T00:11:{stamp}Z [pose_graph_manager-4] [INFO] [1] "
            "[r0.pose_graph_manager]: Inter-robot gate pre-solve 387.152 ms "
            "decisions=" + json.dumps([{"decision": d} for d in decisions])
        )

    lines = [
        gate("10.0", ["first_link", "refused"]),
        "2026-09-29T00:11:10.5Z [pose_graph_manager-4] [INFO] [1] unrelated",
        gate("11.7", ["first_link", "admitted", "admitted", "refused", "pcm_admitted"]),
    ]
    # Every solve re-decides every candidate: the last line is the trial's.
    assert metrics.cslam_gate_decisions(_timed(lines)) == {
        "first_link": 1,
        "admitted": 2,
        "refused": 1,
        "pcm_admitted": 1,
    }
    assert metrics.cslam_gate_decisions([]) == {}


def test_stuck_minutes_start_at_each_robots_own_departure():
    # Run 13: robots 2 and 3 are released 61 and 91 s after the start, so
    # their first minute parked at the spawn is the stagger, not stuck.
    rows = parked(0, 91, "late") + [
        (float(t), "late", (t - 91) * 0.5, 0.0, 0.0) for t in range(91, 240)
    ]
    rows += parked(0, 240, "boxed")  # released at 30 s and never moved
    rows += parked(0, 240, "unreleased")
    stuck = metrics.stuck_robot_minutes(
        rows, 0.0, 240.0, departures={"late": 91.0, "boxed": 30.0}
    )
    # "late": minutes from 91 s, all driving; "boxed": the three whole minutes
    # from 30 s; a robot never released keeps the trial's clock.
    assert stuck == {"late": 0, "boxed": 3, "unreleased": 4}
    assert metrics.stuck_robot_minutes(rows, 0.0, 240.0)["late"] == 1


def test_coverage_targets_come_from_mggs_target_lines():
    # fleet6-integ12-r1's MGG log: the first line of each way a coverage target
    # was taken or ended. MGG logs no "low-gain local path handed over" or
    # "repositioning over the global graph" line since it removed the legacy
    # planner paths, so integ11/12 reported 0 handoffs.
    lines = (
        (FIXTURES / "fleet6_integ12_r1_coverage_targets.log").read_text().splitlines()
    )
    assert metrics.coverage_targets(_timed(lines)) == {
        "robot_0": {"taken": 1, "ended": {}},
        "robot_1": {"taken": 1, "ended": {"arrived": 1, "no longer a frontier": 1}},
        "robot_2": {
            "taken": 3,
            "ended": {
                "stalled near it, given up": 1,
                "stalled on the way, released": 1,
            },
        },
        "robot_3": {"taken": 0, "ended": {"another robot's, released": 1}},
    }
    assert metrics.coverage_targets([]) == {}


# fleet6-integ12-r1's own MGG log lines: its first local_request of robot_0,
# robot_1 (released 30 s later) and the drone robot_5, robot_1's first three
# local plans, two of its coverage_progress events and the drone's one, the
# drone's first two drone_goal events and local plans, robot_1's first two
# mapping_age lines.
INTEG12_MGG_LOG = FIXTURES / "fleet6_integ12_r1_mgg.log"


def test_planning_times_and_departures_come_from_mggs_events(tmp_path):
    # MGG logs no "plan request: …; N ms (global" line since it removed the
    # ground plan service: integ12's summaries said "plan median None ms (0
    # plans)" and no robot departed, so its staggered release counted as stuck.
    log = INTEG12_MGG_LOG.read_text()
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs" / "fleet6-integ12-mgg-1.log").write_text(log)
    sim_trial.extract_exploration_events(tmp_path)
    # The run's start.json / end.json wall times and two of its recorder samples.
    start_wall, end_wall = 1795244885.4844933, 1795246920.538604
    to_sim = metrics.wall_to_sim(
        [
            (1795244897.425, 42.4),
            (1795244897.592, 42.5),
            (1795244947.593, 72.5),
            (1795244947.758, 72.6),
        ]
    )
    events = metrics.window_events(
        tmp_path / "exploration_events.jsonl",
        start_wall,
        end_wall,
        metrics.PLANNING_EVENT_KINDS,
    )
    departures = metrics.departures(events, to_sim)
    assert departures == {
        "robot_5": pytest.approx(42.48, abs=0.01),
        "robot_0": pytest.approx(42.48, abs=0.01),
        "robot_1": pytest.approx(72.52, abs=0.01),
    }
    times = metrics.planning_times_ms(
        events, metrics.window_lines(log.splitlines(), start_wall, end_wall)
    )
    assert times == {
        "local_plan": {
            "robot_5": [0.005648, 302.549347],
            "robot_1": [92.450153, 46.193301, 81.458303],
        },
        "drone_goal": {"robot_5": [0.071379, 37.004006]},
        # The drone's coverage_progress (select_ms 0.0) is not a selection.
        "coverage_select": {"robot_1": [0.013878, 0.025398]},
        # The first mapping_age line precedes the run's start.
        "map_install": {"robot_1": [9.0]},
    }
    planning = metrics.planning_stats(times)
    assert planning["local_plan"]["fleet"] == {
        "count": 5,
        "p50_ms": 81.5,
        "p95_ms": 260.5,
        "max_ms": 302.5,
    }
    assert planning["local_plan"]["per_robot"]["robot_1"] == {
        "count": 3,
        "p50_ms": 81.5,
        "p95_ms": 91.4,
        "max_ms": 92.5,
    }
    assert sim_trial.planning_note(planning) == (
        "planning local plan p50 81.5 / p95 260.5 ms (5); coverage select p50 0.0 "
        "/ p95 0.0 ms (2); drone goal p50 18.5 / p95 35.2 ms (2); map install p50 "
        "9.0 / p95 9.0 ms (1)"
    )
    assert sim_trial.planning_note({}) == "planning not timed (no MGG events)"


def test_local_input_callbacks_count_toward_the_planning_period():
    # The local planner node runs its scan, odometry and feedback callbacks on
    # the planning cycle's thread: MGG (fleet-inputcost) reports their time
    # since the previous cycle in local_plan, and the period's work is both.
    # An older MGG's local_plan has no input_callbacks_ms: cycle time only.
    def plan(robot, duration_ms, **extra):
        payload = {"duration_ms": duration_ms, "session_id": "s", "request_id": "r"}
        return {
            "kind": "local_plan",
            "robot_id": robot,
            "payload": {**payload, **extra},
        }

    events = [
        plan("robot_0", 80.0, input_callbacks_ms=150.0),
        plan("robot_0", 90.0, input_callbacks_ms=0.0),
        plan("robot_1", 70.0),
    ]
    times = metrics.planning_times_ms(events, [])
    assert times == {
        "local_plan": {"robot_0": [80.0, 90.0], "robot_1": [70.0]},
        "local_inputs": {"robot_0": [150.0, 0.0]},
        "local_period": {"robot_0": [230.0, 90.0]},
    }
    assert sim_trial.planning_note(metrics.planning_stats(times)) == (
        "planning local plan p50 80.0 / p95 89.0 ms (3); local inputs p50 75.0 / "
        "p95 142.5 ms (2); local period p50 160.0 / p95 223.0 ms (2)"
    )


def test_snapshot_copies_only_coherent_products(tmp_path):
    import hashlib

    mission = "m"
    root = tmp_path / "maps" / mission / "robot_0" / "planning" / "mola"
    (root / "components").mkdir(parents=True)
    grid = sdpg([(0, 0, -0.1)], [(0, 0, 0), (0, 0, 1)])
    (root / "components" / "a.sdpg").write_bytes(grid)
    source = json.dumps({"snapshot_id": "s1"}).encode()
    (root / "source.json").write_bytes(source)
    index = {
        "source_sha256": hashlib.sha256(source).hexdigest(),
        "source_snapshot_id": "s1",
        "artifacts": [
            {
                "component_id": "component:a",
                "revision": 3,
                "planner": {
                    "path": "components/a.sdpg",
                    "sha256": hashlib.sha256(grid).hexdigest(),
                },
            }
        ],
    }
    (root / "index.json").write_text(json.dumps(index))
    broken = tmp_path / "maps" / mission / "robot_1" / "planning" / "mola"
    broken.mkdir(parents=True)
    (broken / "source.json").write_bytes(source)
    (broken / "index.json").write_text(json.dumps({**index, "source_sha256": "0"}))

    out = tmp_path / "out"
    summary = metrics.snapshot(tmp_path / "maps", mission, out, keep_grids=True)
    component = summary["robots"]["robot_0"]["components"]["component:a"]
    assert component["floor_points"] == 1 and component["revision"] == 3
    points = np.load(out / "robot_0" / component["file"])
    assert np.allclose(points, [[0.1, 0.1, -0.1]])
    assert (out / "robot_0" / component["file"].replace(".npy", ".sdpg.gz")).exists()
    assert summary["robots"]["robot_1"] == {"error": "no coherent product"}


# ------------------------------------------------------------ runner helpers


def test_mgg_switches_pass_through_to_the_launch_environment():
    base = {"PATH": "/bin", "SWARMDECK_MGG_FLEET": "1"}
    assert sim_trial.mgg_environment(None, None, base) == base
    environment = sim_trial.mgg_environment("0", None, base)
    assert environment["SWARMDECK_MGG_TOUR"] == "0"
    assert environment["SWARMDECK_MGG_FLEET"] == "1"
    assert sim_trial.mgg_environment(None, "0", base)["SWARMDECK_MGG_FLEET"] == "0"
    assert base == {"PATH": "/bin", "SWARMDECK_MGG_FLEET": "1"}


def test_fleet_readiness_names_the_first_robot_holding_it_back():
    ready = {
        "online": True,
        "navigation_ready": True,
        "capabilities": ["navigate", "explore"],
        "live_mapping": {"component_id": "c"},
    }
    robots = [{"robot_id": "robot_0", **ready}, {"robot_id": "robot_1", **ready}]
    assert sim_trial.fleet_ready(robots, ["robot_0", "robot_1"]) == (True, "ready")
    assert sim_trial.fleet_ready(robots[:1], ["robot_0", "robot_1"]) == (
        False,
        "not connected: robot_1",
    )
    for field, reason in (
        ("online", "offline"),
        ("navigation_ready", "navigation not ready"),
        ("capabilities", "cannot explore"),
        ("live_mapping", "has no mapping authority"),
    ):
        robots[1] = {"robot_id": "robot_1", **ready, field: None}
        assert sim_trial.fleet_ready(robots, ["robot_0", "robot_1"]) == (
            False,
            f"robot_1 {reason}",
        )


def test_component_placement_composes_ground_truth_and_authority():
    # Parked at world (-14.5, 1) facing +y; its odometry reads (0, 0, 0).
    row = (5.0, "robot_0", -14.5, 1.0, 0.15, math.pi / 2)
    nav = sim_trial.world_from_navigation(row, {"x": 0.0, "y": 0.0, "yaw": 0.0})
    assert nav == pytest.approx((-14.5, 1.0, math.pi / 2, 0.15))
    # The component is the navigation frame shifted by (2, 0).
    component_from_navigation = [
        [1.0, 0.0, 0.0, 2.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    placement = sim_trial.world_from_component(nav, component_from_navigation)
    # Component point (2, 0) is the navigation origin: the robot's start.
    T = np.array(metrics.se2_matrix(*placement))
    assert (T @ [2.0, 0.0, 0.0, 1.0])[:2] == pytest.approx([-14.5, 1.0])
    assert (T @ [3.0, 0.0, 0.0, 1.0])[:2] == pytest.approx([-14.5, 2.0])


def _write_run(run, *, floor_x):
    snapshots = run / "snapshots"
    for name, sim_s, count in (("0000", 100.0, 1), ("0060", 160.0, 3)):
        directory = snapshots / name / "robot_0"
        directory.mkdir(parents=True)
        np.save(
            directory / "c.npy",
            np.array([(floor_x + 0.2 * i + 0.1, 0.1, 0.0) for i in range(count)]),
        )
        (snapshots / name / "summary.json").write_text(
            json.dumps(
                {
                    "robots": {
                        "robot_0": {"components": {"component:a": {"file": "c.npy"}}},
                        "robot_1": {"error": "no coherent product"},
                    }
                }
            )
        )
        (snapshots / name / "clock.json").write_text(json.dumps({"sim_s": sim_s}))
        (snapshots / name / "fleet.json").write_text(
            json.dumps(
                {
                    "robots": [
                        {
                            "robot_id": "robot_0",
                            "live_mapping": {
                                "component_id": "component:a",
                                "T_component_navigation": metrics.se2_matrix(0, 0, 0),
                            },
                        }
                    ]
                }
            )
        )
    start = {
        "sim_s": 100.0,
        "wall_s": 1000.0,
        "mission": "m",
        "world_from_navigation": {"robot_0": [0.0, 0.0, 0.0, 0.0]},
        "robots": ["robot_0"],
    }
    (run / "start.json").write_text(json.dumps(start))
    (run / "end.json").write_text(json.dumps({"sim_s": 160.0, "wall_s": 1060.0}))
    with (run / "trajectory.csv").open("w") as stream:
        stream.write("sim_s,robot,x,y,z,yaw,wall_s\n")
        for t in range(100, 161):
            stream.write(f"{t},robot_0,0.0,0.0,0.0,0.0,{900 + t}\n")
    (run / "logs").mkdir()
    inside = "1970-01-01T00:16:50.000000000Z "  # wall 1010 s, inside the run
    (run / "logs" / "swarmdeck-sim-1.log").write_text(
        SIM_LOG[0]
        + "\n"
        + inside
        + "[WARN] [1] [swarmdeck_adapter_sim]: [robot_0] yielding to peer robot_1 "
        "(predicted gap 0.87 m < 0.91 m within horizon 1.63 s; now 2.13 m, pose "
        "age 0.33 s, speed 0.00 m/s); cancelling the route as a peer yield\n"
    )
    (run / "logs" / "swarmdeck-peer0-1.log").write_text(
        inside + "[INFO] [1] [r0.pose_graph_manager]: Inter-robot gate pre-solve "
        '1.0 ms decisions=[{"decision":"refused"},{"decision":"admitted"},'
        '{"decision":"admitted"}]\n'
    )
    (run / "mgg.log").write_text(
        inside + "[mggplanner_node-1] [WARN] [1] [robot_0.mgg.mggplanner_node]: "
        "plan request refused: no map\n"
    )
    request = dict(
        v=1,
        kind="local_request",
        robot_id="robot_0",
        stamp=110.0,
        wall=1010.0,
        boot="08ea1a5cfb194b8680748ce57c78cbca",
        seq=0,
        payload=dict(
            continuation=False,
            frame_id="robot_0/odom",
            mode="explore",
            pose=dict(x=0.0, y=0.0, z=0.0, yaw=0.0),
            request_id="r",
            session_id="s",
            stamp=110.0,
        ),
    )
    (run / "logs" / "swarmdeck-mgg-1.log").write_text(
        inside + "[mgg_local_planner_node-3] [INFO] [1] "
        "[robot_0.mgg.local_planner.mggplanner_node]: SDEVT1 "
        + json.dumps(request, separators=(",", ":"))
        + "\n"
    )


def test_analyze_scores_a_saved_run_and_pairs_runs(tmp_path):
    first, second = tmp_path / "a", tmp_path / "b"
    first.mkdir()
    second.mkdir()
    _write_run(first, floor_x=0.0)
    _write_run(second, floor_x=0.4)
    result = sim_trial.analyze(first)
    saved = json.loads((first / "metrics.json").read_text())
    assert saved["coverage"] == [
        {
            "snapshot": "0000",
            "sim_s": 0.0,
            "cells": 1,
            "area_m2": 0.04,
            "placed_robots": ["robot_0"],
            "unplaced_robots": {"robot_1": "not in the fleet"},
        },
        {
            "snapshot": "0060",
            "sim_s": 60.0,
            "cells": 3,
            "area_m2": 0.12,
            "placed_robots": ["robot_0"],
            "unplaced_robots": {"robot_1": "not in the fleet"},
        },
    ]
    # Released at its first local_request, 10 s in: no whole minute is left.
    assert saved["per_robot"]["robot_0"]["departure_s"] == 10.0
    assert saved["stuck_robot_minutes"] == 0
    assert saved["yield_count"] == 1 and saved["priority_wait_count"] == 0
    assert saved["reservation_invalidation_count"] == 0
    assert saved["no_map_refusal_count"] == 1
    assert saved["cslam_gate"] == {"refused": 1, "admitted": 2}
    assert saved["adapter_events"]["robot_0"]["yields"] == 1
    assert saved["no_map_refusals"] == {"robot_0": 1}
    assert saved["redriven_m"] == 0.0
    # The run-9 trip is outside this run's wall window.
    assert saved["tilt_trip_count"] == 0
    # Its one local_request times no planning stage.
    assert saved["planning"] == {}
    line = sim_trial.summary_line(result)
    assert "stuck 0 robot-min" in line
    assert (
        "yields 1, priority waits 0, reservation invalidations 0, no-map refusals "
        "1, C-SLAM gate refused 1 / admitted 2" in line
    )
    paired = sim_trial.paired_fractions([result, sim_trial.analyze(second)])
    # a covers columns 0-2, b columns 2-4: the union holds 5.
    assert paired["union_area_m2"] == pytest.approx(0.2)
    assert paired["runs"]["a"][-1]["fraction"] == pytest.approx(3 / 5)
    assert paired["runs"]["b"][0]["fraction"] == pytest.approx(1 / 5)


def test_a_recorder_clock_gap_leaves_only_the_exploration_score_unavailable(
    tmp_path,
):
    """fleet6-integ15-r3: the recorder logged sim 1083.5 s at wall
    1795322620.320 and next sim 1084.5 s at 1795322622.667, and robot_0's
    unstamped tilt event fell 0.143 s into that 2.3 s gap."""
    run = tmp_path / "r3"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    # The same gap, shifted to wall 900 s + sim s: sim 130 s at wall 1030 s,
    # sim 131 s 2.347 s later, and the rest of the run 1.347 s later.
    with (run / "trajectory.csv").open("w") as stream:
        stream.write("sim_s,robot,x,y,z,yaw,wall_s\n")
        for t in range(100, 161):
            wall = 900 + t + (1.347 if t > 130 else 0.0)
            stream.write(f"{t},robot_0,0.0,0.0,0.0,0.0,{wall}\n")
    tilt = dict(
        v=1,
        kind="safety",
        robot_id="robot_0",
        stamp=None,
        wall=1030.143231,
        boot="644a24fa264c42ae99ae1ed3809b8bcc",
        seq=14615,
        payload={"type": "tilt", "cause": "unknown"},
    )
    # As the simulator logged it, unstamped, at its own Docker wall time.
    with (run / "logs" / "swarmdeck-sim-1.log").open("a") as stream:
        stream.write(
            "1970-01-01T00:17:10.143297677Z SDEVT1 "
            + json.dumps(tilt, separators=(",", ":"))
            + "\n"
        )
    result = sim_trial.analyze(run)
    saved = json.loads((run / "metrics.json").read_text())
    assert saved["exploration_v2"] == {
        "unavailable": "wall 1030.143231 is in a 2.3 s recorder clock gap"
    }
    assert saved["yield_count"] == 1 and saved["cslam_gate"]["admitted"] == 2
    assert sim_trial.summary_line(result).endswith(
        ", exploration score UNAVAILABLE "
        "(wall 1030.143231 is in a 2.3 s recorder clock gap): rerun"
    )


def _quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return SimpleNamespace(
        w=cr * cp * cy + sr * sp * sy,
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
    )


def _ground_truth(stamp_ns, x=1.0, roll=0.0, pitch=0.0, yaw=0.0):
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(
                sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000
            )
        ),
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=-2.0, z=0.3),
                orientation=_quaternion(roll, pitch, yaw),
            )
        ),
    )


def test_the_recorder_keeps_the_first_pose_of_every_tenth_of_a_second():
    """10 Hz, or every pose when the simulator publishes slower."""
    sampler = sim_trial_recorder.GroundTruthSampler(rate_hz=10.0)
    # The ARGoS bridge publishes at its exchange rate; 20 Hz here.
    kept = [
        t for t in range(0, 2_000_000_000, 50_000_000) if sampler.keep("robot_0", t)
    ]
    assert kept == list(range(0, 2_000_000_000, 100_000_000))
    # Each robot has its own clock; an old or repeated stamp is never kept.
    assert sampler.keep("robot_1", 50_000_000)
    assert not sampler.keep("robot_0", 1_900_000_000)
    # A 4 Hz publisher keeps every pose.
    slow = sim_trial_recorder.GroundTruthSampler(rate_hz=10.0)
    stamps = range(0, 2_000_000_000, 250_000_000)
    assert all(slow.keep("robot_0", t) for t in stamps)
    with pytest.raises(ValueError):
        sim_trial_recorder.GroundTruthSampler(rate_hz=0.0)


def test_the_recorder_exits_at_its_sim_cutoff_on_a_frozen_clock(monkeypatch, tmp_path):
    """Review r0: the stop-file check overwrote the cutoff's done=True with
    False, and a clock frozen at the cutoff never calls back again."""
    import sys
    from types import ModuleType

    callbacks, spins = {}, []
    frozen = SimpleNamespace(clock=SimpleNamespace(sec=30, nanosec=0))
    node = SimpleNamespace(
        create_subscription=lambda _type, topic, callback, _qos: callbacks.update(
            {topic: callback}
        ),
        destroy_node=lambda: None,
    )

    def spin_once(_node, timeout_sec):
        spins.append(timeout_sec)
        assert len(spins) <= 3, "the recorder ignored its --until-sim-s cutoff"
        callbacks["/clock"](frozen)

    rclpy = ModuleType("rclpy")
    rclpy.init = lambda: None
    rclpy.create_node = lambda _name: node
    rclpy.spin_once = spin_once
    rclpy.try_shutdown = lambda: None
    qos = ModuleType("rclpy.qos")
    qos.qos_profile_sensor_data = None
    nav_msgs, nav_messages = ModuleType("nav_msgs"), ModuleType("nav_msgs.msg")
    nav_messages.Odometry = object
    rosgraph, rosgraph_messages = (
        ModuleType("rosgraph_msgs"),
        ModuleType("rosgraph_msgs.msg"),
    )
    rosgraph_messages.Clock = object
    for name, module in {
        "rclpy": rclpy,
        "rclpy.qos": qos,
        "nav_msgs": nav_msgs,
        "nav_msgs.msg": nav_messages,
        "rosgraph_msgs": rosgraph,
        "rosgraph_msgs.msg": rosgraph_messages,
    }.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setattr(
        sys,
        "argv",
        ["sim_trial_recorder", str(tmp_path), "--robots", "robot_0"]
        + ["--until-sim-s", "30"],
    )

    assert sim_trial_recorder.main() == 0
    assert len(spins) == 1
    assert not (tmp_path / "stop").exists()
    assert json.loads((tmp_path / "clock.json").read_text())["sim_s"] == 30.0


def test_a_trajectory_row_carries_roll_and_pitch_rounded_to_a_tenth_of_a_mm():
    message = _ground_truth(
        12_345_678_901,
        x=1.234567891,
        roll=math.radians(3.0),
        pitch=math.radians(-11.0),
        yaw=math.radians(35.0),
    )
    row = sim_trial_recorder.trajectory_row(message, "robot_2", 1790640004.94712)
    assert sim_trial_recorder.COLUMNS == [
        "sim_s",
        "robot",
        "x",
        "y",
        "z",
        "yaw",
        "wall_s",
        "roll",
        "pitch",
    ]
    assert row[:3] == [12.346, "robot_2", 1.2346]
    assert row[6] == 1790640004.947
    assert row[5] == pytest.approx(math.radians(35.0), abs=1e-4)
    assert row[7] == pytest.approx(math.radians(3.0), abs=1e-4)
    assert row[8] == pytest.approx(math.radians(-11.0), abs=1e-4)


def test_ten_hz_ground_truth_stays_under_60_kb_per_robot_minute(tmp_path):
    import csv

    sampler = sim_trial_recorder.GroundTruthSampler(rate_hz=10.0)
    path = tmp_path / "trajectory.csv"
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(sim_trial_recorder.COLUMNS)
        # One robot for a minute at 20 Hz, driving and tilting like a Scout.
        for tick in range(1200):
            stamp = 600_000_000_000 + tick * 50_000_000
            if sampler.keep("robot_0", stamp):
                message = _ground_truth(
                    stamp,
                    x=-16.5 + 0.03 * tick,
                    roll=0.01 * math.sin(tick),
                    pitch=-0.2 + 0.001 * tick,
                    yaw=0.6 + 0.0001 * tick,
                )
                writer.writerow(
                    sim_trial_recorder.trajectory_row(
                        message, "robot_0", 1790640004.0 + tick * 0.05
                    )
                )
    rows, pairs = sim_trial.read_trajectory(path)
    assert len(rows) == 600 and len(pairs) == 600
    assert path.stat().st_size < 60_000
    assert rows[1][6:] == (
        pytest.approx(0.01 * math.sin(2), abs=1e-4),
        pytest.approx(-0.2 + 0.002, abs=1e-4),
    )


def test_a_one_hz_trajectory_still_reads_without_roll_and_pitch(tmp_path):
    path = tmp_path / "trajectory.csv"
    path.write_text(
        "sim_s,robot,x,y,z,yaw,wall_s\n1.0,robot_0,-14.5,1.0,0.19,0.0,1790640004.9\n"
    )
    rows, _ = sim_trial.read_trajectory(path)
    assert rows == [(1.0, "robot_0", -14.5, 1.0, 0.19, 0.0, None, None)]


def test_redriven_and_stuck_minutes_score_the_first_sample_of_each_second():
    """The metrics defined on 1 Hz ground truth are unchanged at 10 Hz."""
    one_hz = [(float(t), "a", t * 0.5, 0.0, 0.0) for t in range(0, 180)]
    one_hz += [(float(t), "b", 0.0, 0.0, 0.0) for t in range(0, 180)]
    ten_hz = [
        (t / 10.0, robot, x0 + (0.05 * (t % 10) if robot == "a" else 0.0), y, z)
        for t in range(0, 1800)
        for (_s, robot, x0, y, z) in one_hz
        if _s == t // 10
    ]
    assert len(ten_hz) == 10 * len(one_hz)
    thinned = metrics.per_second(ten_hz)
    assert sorted(thinned) == sorted(one_hz)
    assert metrics.redriven(thinned) == metrics.redriven(one_hz)
    assert metrics.stuck_robot_minutes(
        thinned, 0.0, 180.0
    ) == metrics.stuck_robot_minutes(one_hz, 0.0, 180.0)


def test_cli_rejects_a_nonpositive_duration():
    with pytest.raises(SystemExit):
        sim_trial.main(["run", "--minutes", "0"])


def test_calibration_undoes_the_dashboard_transform_of_the_fleet_pose():
    # /api/fleet (state.robot_state) shows a robot's pose in the dashboard's
    # shared frame and says how: navigation_transform. The robot's own
    # navigation-frame pose is (1, 2) facing 0.3 rad.
    local = (1.0, 2.0, 0.3, 0.1)
    shown_from_navigation = (-14.5, 1.0, 0.5, 0.15)
    shown = sim_trial.compose_se2(shown_from_navigation, local)
    state = {
        "robot_id": "robot_0",
        "pose": {"x": shown[0], "y": shown[1], "yaw": shown[2], "z": shown[3]},
        "navigation_transform": dict(
            zip(("x", "y", "yaw", "z"), shown_from_navigation)
        ),
    }
    pose = sim_trial.navigation_pose(state)
    assert (pose["x"], pose["y"], pose["yaw"], pose["z"]) == pytest.approx(local)
    # Ground truth: the robot stands at world (3, 4) facing 1.0 rad.
    row = (5.0, "robot_0", 3.0, 4.0, 0.2, 1.0)
    world_from_nav = sim_trial.calibrate_world_from_navigation(row, state)
    # The navigation-frame pose, placed in the world, is the ground truth.
    placed = sim_trial.compose_se2(world_from_nav, local)
    assert placed == pytest.approx((3.0, 4.0, 1.0, 0.2))
    # A robot shown in the merged frame carries no transform: its pose is
    # already its navigation-frame pose.
    merged = {"robot_id": "robot_1", "pose": {"x": 1.0, "y": 2.0, "yaw": 0.3}}
    assert sim_trial.navigation_pose(merged)["x"] == 1.0


def run_args(tmp_path, *extra):
    return sim_trial.parser().parse_args(
        ["run", "--run-dir", str(tmp_path / "run"), *extra]
    )


@pytest.mark.parametrize(
    "flag, value",
    [
        ("--minutes", "0"),
        ("--minutes", "-1"),
        ("--minutes", "31"),
        ("--minutes", "inf"),
        ("--minutes", "nan"),
        ("--snapshot-interval", "0"),
        ("--snapshot-interval", "nan"),
        ("--ready-timeout", "0"),
        ("--ready-timeout", "inf"),
        ("--archive-wait", "-1"),
        ("--archive-wait", "nan"),
        ("--snapshot-timeout", "0"),
        ("--snapshot-timeout", "inf"),
    ],
)
def test_trial_timings_are_finite_and_bounded(tmp_path, flag, value):
    with pytest.raises(SystemExit):
        sim_trial.validate_timings(run_args(tmp_path, flag, value))


def test_trial_default_and_short_timings_are_accepted(tmp_path):
    sim_trial.validate_timings(run_args(tmp_path))
    sim_trial.validate_timings(run_args(tmp_path, "--minutes", "3"))
    sim_trial.validate_timings(run_args(tmp_path, "--minutes", "20"))


def test_a_blocked_snapshot_does_not_delay_the_stop(tmp_path):
    import threading
    import time

    args = run_args(tmp_path, "--minutes", "2", "--snapshot-interval", "30")
    trial = sim_trial.Trial(args)
    trial.run.mkdir(parents=True)
    t0 = time.monotonic()
    # 100 simulated seconds per wall second: 2 minutes pass in 1.2 s.
    trial.clock = lambda: {"sim_s": 1000.0 + (time.monotonic() - t0) * 100.0}
    release = threading.Event()
    snapshots, commands = [], []

    def blocked_snapshot(name, keep_grids=False):
        snapshots.append(name)
        release.wait(30)

    trial.snapshot = blocked_snapshot
    trial.gui = lambda action, log: commands.append((action, time.monotonic()))
    try:
        end = trial.explore(1000.0)
    finally:
        release.set()
    action, stopped_at = commands[-1]
    assert action == "stop"
    # The deadline falls 1.2 s after t0; the stop may not wait for the
    # snapshot that is still blocked.
    assert stopped_at - t0 < 1.2 + 5.0
    assert snapshots[0] == "0030"
    assert end["skipped_snapshots"]  # later samples found the worker busy
    assert end["sim_s"] >= 1120.0


CLEANUP_PHASES = (
    "stop_recorder",
    "copy_trajectory",
    "stop_publishers",
    "save_maps",
    "save_logs",
)


def lifecycle_trial(tmp_path, monkeypatch, *, failing, main_error, keep_stack=False):
    extra = ["--keep-stack"] if keep_stack else []
    trial = sim_trial.Trial(run_args(tmp_path, *extra))
    calls = []

    def step(name):
        def action(*args, **kwargs):
            calls.append(name)
            if name == failing:
                raise OSError(f"{name} failed: disk full")

        return action

    def run_trial():
        calls.append("run_trial")
        trial.mission = "m"
        trial.recorder_dir = tmp_path / "recorder"
        trial.exploring = True  # Explore was sent
        if main_error:
            raise sim_trial.TrialError("the simulation clock stopped")
        trial.exploring = False

    trial.run_trial = run_trial
    for name in (*CLEANUP_PHASES, "teardown"):
        setattr(trial, name, step(name))
    trial.gui = lambda action, log: calls.append(f"gui:{action}")
    monkeypatch.setattr(
        sim_trial, "analyze", lambda run: calls.append("analyze") or {"run": "x"}
    )
    monkeypatch.setattr(sim_trial, "summary_line", lambda result: "")
    return trial, calls


@pytest.mark.parametrize("failing", [*CLEANUP_PHASES, "teardown"])
@pytest.mark.parametrize("main_error", [False, True])
def test_every_cleanup_phase_runs_and_teardown_always_happens(
    tmp_path, monkeypatch, failing, main_error
):
    trial, calls = lifecycle_trial(
        tmp_path, monkeypatch, failing=failing, main_error=main_error
    )
    if main_error:
        with pytest.raises(sim_trial.TrialError):
            trial.execute()
    else:
        trial.execute()
    for name in (*CLEANUP_PHASES, "teardown"):
        assert name in calls
    assert calls.index("teardown") > max(calls.index(p) for p in CLEANUP_PHASES)
    # The map archive is taken only once nothing publishes any more.
    assert calls.index("stop_publishers") < calls.index("save_maps")
    outcome = json.loads((trial.run / "outcome.json").read_text())
    assert outcome["phases"][failing].startswith("failed: OSError")
    assert all(
        outcome["phases"][name] == "ok"
        for name in (*CLEANUP_PHASES, "teardown")
        if name != failing
    )
    # Publishers that may still be running invalidate the run, even though
    # every artifact is still collected.
    assert outcome["completed"] is (not main_error and failing != "stop_publishers")
    if failing == "stop_publishers" and not main_error:
        assert outcome["error"].startswith("publishers not stopped")
    # Only an exceptional exit, while exploring, sends the extra stop.
    assert ("gui:stop" in calls) is main_error
    assert ("analyze" in calls) is (not main_error)


def test_an_exceptional_exit_stops_exploration_even_when_keeping_the_stack(
    tmp_path, monkeypatch
):
    trial, calls = lifecycle_trial(
        tmp_path, monkeypatch, failing=None, main_error=True, keep_stack=True
    )
    with pytest.raises(sim_trial.TrialError):
        trial.execute()
    assert calls.index("gui:stop") < calls.index("stop_recorder")
    outcome = json.loads((trial.run / "outcome.json").read_text())
    assert outcome["phases"]["stop_explore"] == "ok"
    assert "TrialError" in outcome["error"]


# ------------------------------------------------------------ map saving


def write_product(peer, product, artifacts, source=b'{"snapshot_id":"s"}'):
    import hashlib

    root = peer / product
    (root / "components").mkdir(parents=True, exist_ok=True)
    for name in artifacts:
        (root / "components" / name).write_bytes(b"artifact " + name.encode())
    (root / "source.json").write_bytes(source)
    index = {
        "source_sha256": hashlib.sha256(source).hexdigest(),
        "source_snapshot_id": "s",
        "artifacts": [
            {"path": f"components/{name}", "planner": {"path": f"components/{name}"}}
            for name in artifacts
        ],
    }
    (root / "index.json").write_text(json.dumps(index))
    return index


def test_product_state_names_each_index_and_the_snapshot(tmp_path):
    peer = tmp_path / "m" / "robot_0"
    write_product(peer, "planning/mola", ["a.sdpg"])
    write_product(peer, "mola", ["a.metricmap"])
    (peer / "snapshot.json").write_bytes(b'{"snapshot_id":"s"}')
    state = metrics.product_state(tmp_path, "m")
    robot = state["robot_0"]
    assert robot["snapshot_sha256"] == robot["archive"]["source_sha256"]
    assert robot["planning"]["sha256"] != robot["archive"]["sha256"]
    assert metrics.product_state(tmp_path, "absent") == {}


def test_products_settle_once_unchanged_for_the_settle_time():
    clock = [0.0]
    states = iter([{"a": 1}, {"a": 2}, {"a": 3}] + [{"a": 3}] * 20)
    settled, state = sim_trial.wait_settled(
        lambda: next(states),
        settle_s=5.0,
        timeout_s=60.0,
        clock=lambda: clock[0],
        sleep=lambda s: clock.__setitem__(0, clock[0] + s),
    )
    assert settled and state == {"a": 3}
    assert clock[0] < 15.0
    # A publisher that never stops is given up on at the bound.
    clock[0] = 0.0
    counter = iter(range(1000))
    settled, _ = sim_trial.wait_settled(
        lambda: {"a": next(counter)},
        settle_s=5.0,
        timeout_s=60.0,
        clock=lambda: clock[0],
        sleep=lambda s: clock.__setitem__(0, clock[0] + s),
    )
    assert not settled and 60.0 <= clock[0] < 65.0


def product(snapshot, archive_source):
    return {
        "snapshot_sha256": snapshot,
        "archive": (
            None
            if archive_source is None
            else {"sha256": "i-" + archive_source, "source_sha256": archive_source}
        ),
    }


ROBOTS = ["robot_0", "robot_1", "robot_2"]


def test_archive_publication_needs_the_target_snapshot_of_every_robot():
    targets = {"robot_0": "s1", "robot_1": "s1", "robot_2": "s1"}
    after = {
        "robot_0": product("s1", "s1"),  # republished from the target
        "robot_1": product("s1", "s0"),  # a stale in-flight build finished
        "robot_2": product("s2", "s2"),  # moved on: built from a newer one
    }
    assert sim_trial.archive_published(ROBOTS, targets, after) == {
        "robot_0": True,
        "robot_1": False,
        "robot_2": True,
    }


def test_a_disappearing_peer_or_an_empty_state_is_never_published():
    targets = {robot: "s1" for robot in ROBOTS}
    after = {"robot_0": product("s1", "s1"), "robot_1": product("s1", "s1")}
    published = sim_trial.archive_published(ROBOTS, targets, after)
    assert published == {"robot_0": True, "robot_1": True, "robot_2": False}
    assert sim_trial.archive_published(ROBOTS, targets, {}) == dict.fromkeys(
        ROBOTS, False
    )
    # No snapshot at the request: no target, nothing counts as published.
    assert sim_trial.archive_published(
        ["robot_0"], {"robot_0": None}, {"robot_0": product(None, None)}
    ) == {"robot_0": False}
    assert not sim_trial.all_published({})


def test_request_archive_polls_until_every_expected_robot_is_current(tmp_path):
    trial = sim_trial.Trial(run_args(tmp_path, "--archive-wait", "10"))
    trial.run.mkdir(parents=True)
    trial.robots = ["robot_0", "robot_1"]
    states = iter(
        [
            # At the request: robot_0's archive is stale, robot_1 current.
            {"robot_0": product("s1", "s0"), "robot_1": product("t1", "t1")},
            # robot_1 disappears from the volume; robot_0 not yet rebuilt.
            {"robot_0": product("s1", "s0")},
            {"robot_0": product("s1", "s1")},
            {"robot_0": product("s1", "s1"), "robot_1": product("t1", "t1")},
        ]
    )
    trial.product_state = lambda: next(states)
    calls = []
    trial.docker = lambda *arguments, **kwargs: calls.append(arguments)
    sleeps = []
    trial.request_archive(sleep=sleeps.append)
    assert trial.maps_report["archive_targets"] == {"robot_0": "s1", "robot_1": "t1"}
    assert trial.maps_report["archive_published"] == {
        "robot_0": True,
        "robot_1": True,
    }
    assert len(sleeps) == 3
    assert calls[0][0] == "exec"


def make_tgz(path, root, mission):
    import tarfile

    with tarfile.open(path, "w:gz") as archive:
        archive.add(root / mission, arcname=mission)


def test_archive_check_finds_an_artifact_pruned_while_copying(tmp_path):
    maps = tmp_path / "maps"
    peer = maps / "m" / "robot_0"
    write_product(peer, "planning/mola", ["a.sdpg", "b.sdpg"])
    write_product(peer, "mola", ["a.metricmap"])
    make_tgz(tmp_path / "ok.tgz", maps, "m")
    assert metrics.archive_problems(tmp_path / "ok.tgz", "m") == []
    # The worker pruned b.sdpg after tar had read the index naming it.
    (peer / "planning/mola/components/b.sdpg").unlink()
    make_tgz(tmp_path / "pruned.tgz", maps, "m")
    assert metrics.archive_problems(tmp_path / "pruned.tgz", "m") == [
        "missing m/robot_0/planning/mola/components/b.sdpg"
    ]
    (tmp_path / "broken.tgz").write_bytes(b"not a tar")
    assert metrics.archive_problems(tmp_path / "broken.tgz", "m") == [
        "unreadable archive"
    ]


def test_archive_check_finds_an_index_and_source_of_different_generations(
    tmp_path,
):
    # The publisher replaces source.json and index.json separately: an
    # archive taken in between holds generation 2's source under generation
    # 1's index, with every member present.
    maps = tmp_path / "maps"
    peer = maps / "m" / "robot_0"
    write_product(peer, "planning/mola", ["a.sdpg"], source=b'{"snapshot_id":"g1"}')
    (peer / "planning/mola/source.json").write_bytes(b'{"snapshot_id":"g2"}')
    write_product(peer, "mola", ["a.metricmap"])
    make_tgz(tmp_path / "mixed.tgz", maps, "m")
    assert metrics.archive_problems(tmp_path / "mixed.tgz", "m") == [
        "source mismatch m/robot_0/planning/mola"
    ]


def publisher_docker(calls, running=()):
    """Mocked docker: ``stop`` succeeds, ``inspect`` reports each container
    stopped unless it is in ``running`` ("missing" containers: not found)."""

    def docker(*arguments, **kwargs):
        calls.append((arguments, kwargs))
        if arguments[0] == "inspect":
            name = arguments[-1]
            if name in running:
                return "missing" if running[name] == "missing" else "true\n"
            return "false\n"
        return SimpleNamespace(returncode=0)

    return docker


def test_publishers_are_stopped_and_confirmed_before_the_archive(tmp_path):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.robots = ["robot_0", "robot_1", "robot_2"]
    calls = []
    trial.docker = publisher_docker(calls)
    trial.stop_publishers()
    (arguments, kwargs), *inspections = calls
    publishers = (
        "swarmdeck-mapping-1",
        "swarmdeck-peer0-1",
        "swarmdeck-peer1-1",
        "swarmdeck-peer2-1",
    )
    assert arguments == ("stop", "-t", "30", *publishers)
    assert kwargs["timeout"] > 30
    assert [a[-1] for a, _ in inspections] == list(publishers)
    assert all(a[:3] == ("inspect", "-f", "{{.State.Running}}") for a, _ in inspections)
    assert trial.publishers_stopped is True


@pytest.mark.parametrize(
    "running, shown",
    [
        ({"swarmdeck-peer1-1": "true"}, "swarmdeck-peer1-1 running"),
        ({"swarmdeck-peer1-1": "missing"}, "swarmdeck-peer1-1 not found"),
    ],
)
def test_publishers_not_confirmed_stopped_invalidate_archive_and_run(
    tmp_path, monkeypatch, running, shown
):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.robots = ["robot_0", "robot_1"]
    calls = []
    trial.docker = publisher_docker(calls, running)
    tar = []

    def run_trial():
        trial.mission = "m"

    trial.run_trial = run_trial
    trial.save_logs = lambda: None
    trial.teardown = lambda: calls.append((("teardown",), {}))

    def save_maps_docker(*arguments, **kwargs):
        if arguments[0] == "run":
            tar.append(arguments)
            maps = tmp_path / "maps"
            write_product(maps / "m" / "robot_0", "planning/mola", ["a.sdpg"])
            make_tgz(trial.run / "peer_maps-m.tgz", maps, "m")
            return SimpleNamespace(returncode=0)
        return publisher_docker(calls, running)(*arguments, **kwargs)

    trial.docker = save_maps_docker
    seen = {}
    monkeypatch.setattr(
        sim_trial,
        "analyze",
        lambda run: seen.update(outcome=json.loads((run / "outcome.json").read_text()))
        or {"complete": False},
    )
    monkeypatch.setattr(sim_trial, "summary_line", lambda result: "")
    trial.execute()
    # The archive is still collected, best effort, and the stack torn down...
    assert len(tar) == 1
    assert (("teardown",), {}) in calls
    # ...but neither the archive nor the run counts as successful.
    maps = json.loads((trial.run / "maps.json").read_text())
    assert maps["ok"] is False
    assert maps["reason"] == f"publishers not stopped: {shown}"
    outcome = seen["outcome"]
    assert outcome["completed"] is False
    assert outcome["error"] == f"publishers not stopped: {shown}"
    assert outcome["phases"]["stop_publishers"].startswith("failed: TrialError")
    assert outcome["phases"]["save_maps"].startswith("failed: TrialError")


def test_an_incomplete_outcome_makes_the_metrics_incomplete(tmp_path):
    run = tmp_path / "a"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    (run / "outcome.json").write_text(
        json.dumps(
            {
                "completed": False,
                "error": "publishers not stopped: swarmdeck-peer1-1 running",
                "phases": {},
            }
        )
    )
    result = sim_trial.analyze(run)
    saved = json.loads((run / "metrics.json").read_text())
    assert saved["complete"] is False
    assert saved["coverage_stale"] is False  # the coverage itself is fine
    assert saved["incomplete_reason"] == (
        "publishers not stopped: swarmdeck-peer1-1 running"
    )
    assert "INCOMPLETE" in sim_trial.summary_line(result)


def map_saving_trial(tmp_path, tar_returncode, *, mixed=False):
    """A trial whose one tar call archives a fixture volume."""
    trial = sim_trial.Trial(run_args(tmp_path, "--archive-wait", "0"))
    trial.run.mkdir(parents=True)
    trial.mission = "m"
    trial.publishers_stopped = True  # stop_publishers confirmed it
    maps = tmp_path / "maps"
    peer = maps / "m" / "robot_0"
    write_product(peer, "planning/mola", ["a.sdpg", "b.sdpg"])
    if mixed:
        (peer / "planning/mola/source.json").write_bytes(b'{"snapshot_id":"g2"}')
    calls = []

    def docker(*arguments, **kwargs):
        assert arguments[-1].startswith("tar czf ")
        calls.append(arguments)
        make_tgz(trial.run / f"peer_maps-{trial.mission}.tgz", maps, "m")
        return SimpleNamespace(returncode=tar_returncode)

    trial.docker = docker
    return trial, calls


def test_a_coherent_archive_is_taken_once(tmp_path):
    trial, calls = map_saving_trial(tmp_path, 0)
    trial.save_maps()
    report = json.loads((trial.run / "maps.json").read_text())
    assert report["ok"] is True
    assert report["archive"] == {"returncode": 0, "problems": []}
    assert len(calls) == 1


def test_an_incoherent_archive_fails_the_phase(tmp_path):
    trial, _ = map_saving_trial(tmp_path, 0, mixed=True)
    assert trial.phase("save_maps", trial.save_maps) is False
    assert trial.phases["save_maps"].startswith("failed: TrialError")
    report = json.loads((trial.run / "maps.json").read_text())
    assert report["ok"] is False
    assert report["archive"]["problems"] == ["source mismatch m/robot_0/planning/mola"]


def test_a_failed_tar_is_reported_without_raising_past_the_phase(tmp_path):
    trial, calls = map_saving_trial(tmp_path, 2)
    assert trial.phase("save_maps", trial.save_maps) is False
    assert trial.phases["save_maps"].startswith("failed: TrialError")
    report = json.loads((trial.run / "maps.json").read_text())
    assert report["ok"] is False
    assert report["archive"] == {"returncode": 2, "problems": None}
    assert len(calls) == 1


def test_a_final_snapshot_must_hold_every_expected_robot(tmp_path):
    directory = tmp_path / "0180"
    directory.mkdir()
    assert "no summary" in sim_trial.validate_snapshot(directory, ["robot_0"])
    summary = {
        "robots": {
            "robot_0": {"components": {"component:a": {"file": "c.npy"}}},
            "robot_1": {"error": "no coherent product"},
        }
    }
    (directory / "summary.json").write_text(json.dumps(summary))
    assert sim_trial.validate_snapshot(directory, ["robot_0"]) is None
    assert "robot_1" in sim_trial.validate_snapshot(directory, ["robot_0", "robot_1"])
    assert "robot_2" in sim_trial.validate_snapshot(directory, ["robot_0", "robot_2"])
    (directory / "status.json").write_text(json.dumps({"returncode": 125}))
    assert "125" in sim_trial.validate_snapshot(directory, ["robot_0"])
    (directory / "status.json").write_text(json.dumps({"error": "timed out"}))
    assert "timed out" in sim_trial.validate_snapshot(directory, ["robot_0"])


def test_a_failed_final_snapshot_marks_the_coverage_stale(tmp_path):
    run = tmp_path / "a"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    complete = sim_trial.analyze(run)
    assert complete["complete"] is True and complete["coverage_stale"] is False
    # The final capture failed: its helper wrote no summary.
    (run / "snapshots" / "0060" / "summary.json").unlink()
    (run / "snapshots" / "0060" / "status.json").write_text(
        json.dumps({"returncode": 1})
    )
    result = sim_trial.analyze(run)
    saved = json.loads((run / "metrics.json").read_text())
    assert saved["complete"] is False
    assert saved["coverage_stale"] is True
    assert saved["final_snapshot"] == "0060"
    assert "0060" in saved["final_snapshot_error"]
    # The last coverage there is, from minute 0, is named as such.
    assert saved["final_coverage_snapshot"] == "0000"
    assert saved["final_area_m2"] == 0.04
    assert "STALE" in sim_trial.summary_line(result)


def final_fleet(run, change):
    path = run / "snapshots" / "0060" / "fleet.json"
    fleet = json.loads(path.read_text())
    change(fleet)
    path.write_text(json.dumps(fleet))


def drop_transform(fleet):
    del fleet["robots"][0]["live_mapping"]["T_component_navigation"]


def other_component(fleet):
    fleet["robots"][0]["live_mapping"]["component_id"] = "component:b"


@pytest.mark.parametrize(
    "change, reason",
    [
        (
            lambda fleet: fleet.update(robots=[], error="timed out"),
            "robot_0 placement: fleet read failed: timed out",
        ),
        (lambda fleet: fleet.update(robots=[]), "robot_0 placement: not in the fleet"),
        (drop_transform, "robot_0 placement: no T_component_navigation"),
        (
            other_component,
            "robot_0 placement: component:b not in the snapshot",
        ),
    ],
)
def test_final_coverage_without_placement_is_stale_not_zero(tmp_path, change, reason):
    run = tmp_path / "a"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    final_fleet(run, change)
    sim_trial.analyze(run)
    saved = json.loads((run / "metrics.json").read_text())
    assert saved["complete"] is False
    assert saved["coverage_stale"] is True
    assert saved["final_snapshot_error"] == f"snapshot 0060: {reason}"
    assert (
        saved["coverage"][-1]["unplaced_robots"]["robot_0"]
        == reason.split("placement: ")[1]
    )


def test_a_placed_robot_with_no_floor_is_a_legitimate_zero(tmp_path):
    run = tmp_path / "a"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    np.save(run / "snapshots" / "0060" / "robot_0" / "c.npy", np.zeros((0, 3)))
    sim_trial.analyze(run)
    saved = json.loads((run / "metrics.json").read_text())
    assert saved["complete"] is True and saved["coverage_stale"] is False
    assert saved["final_area_m2"] == 0.0
    assert saved["coverage"][-1]["placed_robots"] == ["robot_0"]
    assert "robot_0" not in saved["coverage"][-1]["unplaced_robots"]


def parked(start, stop, robot="a"):
    return [(float(t), robot, 0.0, 0.0, 0.0) for t in range(start, stop)]


def test_a_partial_minute_is_not_a_stuck_minute():
    # Two stationary seconds are not a stuck minute.
    assert metrics.stuck_robot_minutes(parked(0, 2), 0.0, 2.0) == {"a": 0}
    # A tail after the last whole minute (the stop overran by 30 s) counts
    # nothing, however still the robot is.
    assert metrics.stuck_robot_minutes(parked(0, 90), 0.0, 90.0) == {"a": 1}


def test_a_minute_with_a_recording_gap_is_not_a_stuck_minute():
    rows = [row for row in parked(0, 120) if not 10 <= row[0] < 25]
    # Minute 0 lost 15 s of samples; minute 1 is whole.
    assert metrics.stuck_robot_minutes(rows, 0.0, 120.0) == {"a": 1}
    # Too few samples, even evenly spread (one every 5 s), are not enough.
    sparse = [row for row in parked(0, 60) if row[0] % 5 == 0]
    assert metrics.stuck_robot_minutes(sparse, 0.0, 60.0) == {"a": 0}


def helper_trial(tmp_path, run_error):
    """A trial whose ``docker run`` raises ``run_error``; records calls."""
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.run.mkdir(parents=True)
    trial.mission = "m"
    calls = []

    def docker(*arguments, **kwargs):
        calls.append((arguments, kwargs))
        if arguments[0] == "run":
            raise run_error
        return SimpleNamespace(returncode=0)

    trial.docker = docker
    return trial, calls


def run_name(arguments):
    return arguments[arguments.index("--name") + 1]


@pytest.mark.parametrize(
    "role, action",
    [
        ("products", lambda trial: trial.product_state()),
        ("tar", lambda trial: trial.save_maps()),
    ],
)
@pytest.mark.parametrize(
    "run_error",
    [
        sim_trial.subprocess.TimeoutExpired(["docker", "run"], 60),
        OSError("docker CLI crashed"),
    ],
)
def test_a_failed_helper_container_is_force_removed(tmp_path, role, action, run_error):
    trial, calls = helper_trial(tmp_path, run_error)
    with pytest.raises(type(run_error)):
        action(trial)
    (run, run_kwargs), (remove, remove_kwargs) = calls
    name = run_name(run)
    assert f"-{role}-" in name
    assert "--rm" in run and run_kwargs["timeout"] > 0
    assert remove == ("rm", "-f", name)
    assert 0 < remove_kwargs["timeout"] <= 30
    assert remove_kwargs.get("check") is False


def test_a_failing_cleanup_never_hides_the_helper_error(tmp_path):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.run.mkdir(parents=True)
    trial.mission = "m"
    removals = []

    def docker(*arguments, **kwargs):
        if arguments[0] == "rm":
            removals.append(arguments)
            raise sim_trial.subprocess.TimeoutExpired(["docker", "rm"], 30)
        raise sim_trial.subprocess.TimeoutExpired(["docker", "run"], 60)

    trial.docker = docker
    with pytest.raises(sim_trial.subprocess.TimeoutExpired) as error:
        trial.product_state()
    assert error.value.cmd == ["docker", "run"]
    assert len(removals) == 1


def test_helper_names_are_unique_per_call(tmp_path):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.run.mkdir(parents=True)
    trial.mission = "m"
    names = []

    def docker(*arguments, **kwargs):
        names.append(run_name(arguments))
        return "{}"

    trial.docker = docker
    trial.product_state()
    trial.product_state()
    assert len(set(names)) == 2


def test_a_timed_out_snapshot_helper_is_removed_and_recorded(tmp_path):
    trial, calls = helper_trial(
        tmp_path, sim_trial.subprocess.TimeoutExpired(["docker", "run"], 120)
    )
    trial.clock = lambda: {"sim_s": 5.0}
    trial.fleet = lambda: []
    trial.snapshot("0060")
    (run, _), (remove, remove_kwargs) = calls
    assert "-snapshot-" in run_name(run)
    assert remove == ("rm", "-f", run_name(run))
    status = json.loads((trial.run / "snapshots/0060/status.json").read_text())
    assert status["error"] == "timed out after 120 s"


def test_the_map_archive_runs_as_root_and_hands_the_file_back(tmp_path):
    """The mapping workers write root-only (0600) epoch files, so a tar
    running as the host user cannot read them (run 10)."""
    trial, calls = map_saving_trial(tmp_path, 0)
    trial.save_maps()
    (arguments,) = calls
    user = arguments[arguments.index("-u") + 1]
    assert user == "0:0"
    script = arguments[-1]
    assert "tar czf /out/peer_maps-m.tgz" in script
    assert f"chown {os.getuid()}:{os.getgid()} /out/peer_maps-m.tgz" in script
    # tar's own status decides, whatever chown does.
    assert script.rstrip().endswith('exit "$status"')


def test_a_run_can_be_stopped_by_signal_even_from_the_background(monkeypatch):
    """A job started in the background by a non-interactive shell inherits
    SIGINT as ignored (run 10), and SIGTERM would kill it without saving.
    Both must interrupt, so the save and teardown phases still run."""
    import signal

    installed = {}
    monkeypatch.setattr(
        signal, "signal", lambda number, handler: installed.__setitem__(number, handler)
    )
    sim_trial.interrupt_on_signals()
    assert set(installed) == {signal.SIGINT, signal.SIGTERM}
    for handler in installed.values():
        with pytest.raises(KeyboardInterrupt):
            handler(signal.SIGTERM, None)


def test_recorder_subscribes_to_a_drone_and_records_flight_at_ten_hz(
    monkeypatch, tmp_path
):
    """Run the recorder callbacks for a mixed fleet, preserving flight pose."""
    import csv
    import sys
    from types import ModuleType
    from unittest.mock import Mock

    callbacks = {}
    node = Mock()

    def subscribe(_kind, topic, callback, _qos):
        callbacks[topic] = callback
        return callback

    node.create_subscription.side_effect = subscribe
    ros = ModuleType("rclpy")
    ros.init = Mock()
    ros.create_node = Mock(return_value=node)
    ros.try_shutdown = Mock()
    qos = ModuleType("rclpy.qos")
    qos.qos_profile_sensor_data = object()
    nav = ModuleType("nav_msgs.msg")
    nav.Odometry = object
    graph = ModuleType("rosgraph_msgs.msg")
    graph.Clock = object
    for name, module in (
        ("rclpy", ros),
        ("rclpy.qos", qos),
        ("nav_msgs.msg", nav),
        ("rosgraph_msgs.msg", graph),
    ):
        monkeypatch.setitem(sys.modules, name, module)

    def spin_once(_node, timeout_sec):
        assert set(callbacks) == {
            "/robot_0/ground_truth",
            "/drone_1/ground_truth",
            "/clock",
        }
        for i in range(20):
            stamp = i * 50_000_000
            callbacks["/robot_0/ground_truth"](_ground_truth(stamp))
            drone = _ground_truth(stamp, roll=0.12, pitch=-0.23, yaw=0.34)
            drone.pose.pose.position.z = 1.2 + i * 0.05
            callbacks["/drone_1/ground_truth"](drone)
        callbacks["/clock"](SimpleNamespace(clock=SimpleNamespace(sec=1, nanosec=0)))
        (tmp_path / "stop").touch()

    ros.spin_once = spin_once
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "sim_trial_recorder",
            str(tmp_path),
            "--robots",
            "robot_0",
            "drone_1",
        ],
    )
    assert sim_trial_recorder.main() == 0
    with (tmp_path / "trajectory.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    ground = [r for r in rows if r["robot"] == "robot_0"]
    drone = [r for r in rows if r["robot"] == "drone_1"]
    assert len(ground) == len(drone) == 10
    assert [float(r["sim_s"]) for r in drone] == pytest.approx(
        [i / 10 for i in range(10)]
    )
    assert [float(r["z"]) for r in drone] == pytest.approx(
        [1.2 + i / 10 for i in range(10)]
    )
    assert all(float(r["z"]) == 0.3 for r in ground)
    assert all(
        [float(r[k]) for k in ("roll", "pitch", "yaw")]
        == pytest.approx([0.12, -0.23, 0.34])
        for r in drone
    )
    clock = json.loads((tmp_path / "clock.json").read_text())
    assert clock["robots"]["drone_1"][4] == 2.1


# ------------------------------------------------------------ the drone


def fleet_robot(robot_id, flight_state=None, **extra):
    capabilities = ["navigate", "explore"]
    if flight_state is not None:
        capabilities += ["battery", "flight"]
    return {
        "robot_id": robot_id,
        "capabilities": capabilities,
        "pose": {"x": 1.0, "y": 2.0, "z": 0.2, "yaw": 0.0},
        "flight": (
            None
            if flight_state is None
            else {"state": flight_state, "takeoff_reason": None, "alerts": []}
        ),
        **extra,
    }


def test_gui_commands_are_the_dashboards_explore_and_flight_messages():
    assert sim_trial.gui_commands("start", []) == [{"type": "start_explore"}]
    assert sim_trial.gui_commands("stop", ["robot_0", "robot_1"]) == [
        {"type": "stop_explore", "robot_id": "robot_0"},
        {"type": "stop_explore", "robot_id": "robot_1"},
    ]
    assert sim_trial.gui_commands("takeoff", ["robot_4"]) == [
        {"type": "flight_command", "robot_id": "robot_4", "action": "takeoff"}
    ]
    with pytest.raises(ValueError):
        sim_trial.gui_commands("takeoff", [])


def test_the_gui_client_sends_the_commands_it_is_given(tmp_path):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.run.mkdir(parents=True)
    calls = []
    trial.docker = lambda *arguments, **kw: calls.append(arguments)
    trial.gui("takeoff", "commands.jsonl", ["robot_4"])
    trial.gui("start", "commands.jsonl")
    takeoff, start = calls
    assert takeoff[:4] == ("exec", "swarmdeck-server-1", "python", "-c")
    assert json.loads(takeoff[5]) == sim_trial.gui_commands("takeoff", ["robot_4"])
    assert json.loads(start[5]) == [{"type": "start_explore"}]


def test_drones_are_the_robots_that_fly():
    robots = [fleet_robot("robot_0"), fleet_robot("robot_4", "landed")]
    assert sim_trial.fleet_drones(robots) == ["robot_4"]


def test_drones_count_as_airborne_once_flying():
    robots = [fleet_robot("robot_0"), fleet_robot("robot_4", "taking_off")]
    assert sim_trial.drones_airborne(robots, ["robot_4"]) == (
        False,
        "robot_4 taking_off",
    )
    robots[1]["flight"].update(state="landed", takeoff_reason="recharging (40 s left)")
    assert sim_trial.drones_airborne(robots, ["robot_4"]) == (
        False,
        "robot_4 landed: recharging (40 s left)",
    )
    robots[1]["flight"]["state"] = "flying"
    assert sim_trial.drones_airborne(robots, ["robot_4"]) == (True, "flying")
    assert sim_trial.drones_airborne(robots[:1], ["robot_4"]) == (
        False,
        "robot_4 not connected",
    )


def test_drones_take_off_before_exploration_and_are_waited_for(tmp_path):
    trial = sim_trial.Trial(run_args(tmp_path))
    states = iter(["landed", "taking_off", "flying"])
    sent = []
    trial.fleet = lambda: [fleet_robot("robot_0"), fleet_robot("robot_4", next(states))]
    trial.gui = lambda action, log, robots=None: sent.append((action, robots))
    assert trial.take_off_drones(["robot_4"], sleep=lambda s: None) == ["robot_4"]
    assert sent == [("takeoff", ["robot_4"])]
    assert trial.drones_launched == ["robot_4"]


def test_a_ground_fleet_sends_no_flight_command_and_polls_nothing(tmp_path):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.fleet = lambda: pytest.fail("no fleet request for a ground fleet")
    trial.gui = lambda *a, **kw: pytest.fail("no command for a ground fleet")
    assert trial.take_off_drones([], sleep=lambda s: None) == []
    assert trial.drones_launched == []


def test_a_drone_that_does_not_take_off_fails_the_trial(tmp_path):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.fleet = lambda: [fleet_robot("robot_4", "landed")]
    trial.gui = lambda action, log, robots=None: None
    clock = iter(range(0, 10_000, 10))
    with pytest.raises(sim_trial.TrialError, match="robot_4 landed"):
        trial.take_off_drones(
            ["robot_4"], sleep=lambda s: None, clock=lambda: next(clock)
        )


def test_the_launched_drones_are_known_before_the_take_off_is_sent(tmp_path):
    """A take-off whose sending fails half-way may still have reached the
    drone: it counts as commanded."""
    trial = sim_trial.Trial(run_args(tmp_path))

    def gui(action, log, robots=None):
        assert trial.drones_launched == ["robot_4"]
        raise KeyboardInterrupt("signal 15")

    trial.gui = gui
    with pytest.raises(KeyboardInterrupt):
        trial.take_off_drones(["robot_4"], sleep=lambda s: None)


def drive_trial(tmp_path, statuses, poses, timeout="180"):
    """A one-robot trial whose navigation frame is the world turned 90 deg and
    shifted by (10, 0); each poll reads the next nav status and ground truth."""
    trial = sim_trial.Trial(
        run_args(tmp_path, "--drive-to", "10,5,0", "--drive-timeout", timeout)
    )
    trial.robots = ["robot_0"]
    posts = []
    sim = iter(range(0, 10_000, 30))
    pose = iter(poses)
    status = iter(statuses)
    trial.post = lambda path, body=None: posts.append((path, body)) or {}
    trial.clock = lambda: {
        "sim_s": next(sim),
        "robots": {"robot_0": [0, 0, *next(pose), 0.0, 0.0]},
    }
    trial.fleet = lambda: [{"robot_id": "robot_0", "nav_status": next(status)}]
    world_from_navigation = {"robot_0": (10.0, 0.0, math.pi / 2, 0.0)}
    return trial, posts, world_from_navigation


def test_the_drive_in_sends_the_world_goal_in_the_navigation_frame(tmp_path):
    trial, posts, frame = drive_trial(
        tmp_path, ["idle", "active", "succeeded"], [(4, 0), (4, 0), (6, 2), (9.5, 4.8)]
    )
    record = trial.drive_in(frame, sleep=lambda s: None)
    ((path, goal),) = posts
    assert path == "/api/robot/robot_0/goal"
    assert goal["explore_if_unknown"] is True
    assert (goal["x"], goal["y"], goal["yaw"]) == pytest.approx(
        (5.0, 0.0, -math.pi / 2)
    )
    assert record["nav_status"] == "succeeded"
    assert record["arrived"] is True
    assert record["distance_m"] == pytest.approx(0.54)


def test_a_drive_in_that_fails_short_of_the_goal_sends_it_again(tmp_path):
    far, near = (6, 2), (9.6, 5.2)
    statuses = ["active", "failed", "failed", "active", "succeeded"]
    trial, posts, frame = drive_trial(tmp_path, statuses, [far] * 5 + [near])
    record = trial.drive_in(frame, sleep=lambda s: None)
    assert [path for path, _ in posts] == ["/api/robot/robot_0/goal"] * 2
    assert record["goals_sent"] == 2
    assert record["arrived"] is True


def test_a_drive_in_that_fails_at_the_goal_counts_as_arrived(tmp_path):
    trial, posts, frame = drive_trial(
        tmp_path, ["active", "failed"], [(4, 0), (6, 2), (10.5, 5.5)]
    )
    record = trial.drive_in(frame, sleep=lambda s: None)
    assert len(posts) == 1
    assert (record["nav_status"], record["arrived"]) == ("failed", True)


def test_a_drive_in_still_running_at_its_timeout_is_stopped_and_not_arrived(tmp_path):
    trial, posts, frame = drive_trial(
        tmp_path, ["active"] * 10, [(4, 0)] * 10, timeout="60"
    )
    record = trial.drive_in(frame, sleep=lambda s: None)
    assert [path for path, _ in posts] == [
        "/api/robot/robot_0/goal",
        "/api/robot/robot_0/stop",
    ]
    assert record["nav_status"] == "timeout"
    assert record["arrived"] is False


class Response:
    """The stop endpoint's answer: HTTP 200 whether or not it reached the
    robot (swarmdeck_server/api/teleop_routes.py, post_robot_stop)."""

    def __init__(self, robot="robot_4", undelivered=()):
        self.body = json.dumps(
            {"ok": True, "stopped": [robot], "undelivered": list(undelivered)}
        ).encode()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def read(self):
        return self.body


def drone_trial(tmp_path, monkeypatch, failure, undelivered=(), real_teardown=False):
    """A trial whose take-off wait ends with `failure`, with --keep-stack.
    With `real_teardown`, the teardown runs, with `sim-up --down` recorded in
    `downs` instead of run."""
    trial = sim_trial.Trial(run_args(tmp_path, "--keep-stack"))
    sent = []

    def urlopen(request, timeout=None):
        sent.append((request.get_method(), request.full_url))
        return Response(undelivered=undelivered)

    monkeypatch.setattr(sim_trial.urllib.request, "urlopen", urlopen)
    trial.downs = []
    monkeypatch.setattr(
        sim_trial.subprocess,
        "run",
        lambda command, **kw: trial.downs.append(command),
    )
    for name in (*CLEANUP_PHASES, *(() if real_teardown else ("teardown",))):
        setattr(trial, name, lambda *a, **kw: None)
    trial.fleet = lambda: [fleet_robot("robot_4", "taking_off")]
    trial.gui = lambda action, log, robots=None: None
    clock = iter(range(0, 10_000, 10))

    def sleep(_s):
        if failure is KeyboardInterrupt:
            raise KeyboardInterrupt("signal 2")

    def run_trial():
        trial.mission = "m"
        trial.take_off_drones(["robot_4"], sleep=sleep, clock=lambda: next(clock))

    trial.run_trial = run_trial
    monkeypatch.setattr(sim_trial, "analyze", lambda run: {"run": "x"})
    monkeypatch.setattr(sim_trial, "summary_line", lambda result: "")
    return trial, sent


@pytest.mark.parametrize("failure", [sim_trial.TrialError, KeyboardInterrupt])
def test_a_launched_drone_is_stopped_on_an_exceptional_exit(
    tmp_path, monkeypatch, failure
):
    """A take-off that times out or is interrupted leaves the drone climbing
    or flying under its own controller, which survives loss of contact; the
    operator's stop hovers it (never lands it)."""
    trial, sent = drone_trial(tmp_path, monkeypatch, failure)
    with pytest.raises(failure):
        trial.execute()
    assert sent == [("POST", "http://127.0.0.1:8080/api/robot/robot_4/stop")]
    outcome = json.loads((trial.run / "outcome.json").read_text())
    assert outcome["phases"]["stop_drones"] == "ok"


def test_a_drone_is_stopped_after_exploration_started_too(tmp_path, monkeypatch):
    trial, sent = drone_trial(tmp_path, monkeypatch, None)
    trial.fleet = lambda: [fleet_robot("robot_4", "flying")]
    calls = []
    trial.gui = lambda action, log, robots=None: calls.append(action)
    launched = trial.run_trial

    def run_trial():
        launched()
        trial.exploring = True
        raise sim_trial.TrialError("the simulation clock stopped")

    trial.run_trial = run_trial
    with pytest.raises(sim_trial.TrialError):
        trial.execute()
    assert calls == ["takeoff", "stop"]
    assert sent == [("POST", "http://127.0.0.1:8080/api/robot/robot_4/stop")]


def test_a_completed_trial_sends_no_drone_stop(tmp_path, monkeypatch):
    trial, sent = drone_trial(tmp_path, monkeypatch, None)
    trial.fleet = lambda: [fleet_robot("robot_4", "flying")]
    trial.execute()
    assert sent == []


def test_an_undelivered_stop_fails_the_stop_phase(tmp_path, monkeypatch):
    """The endpoint answers 200 and names the robots the stop did not reach."""
    trial, sent = drone_trial(
        tmp_path, monkeypatch, sim_trial.TrialError, undelivered=["robot_4"]
    )
    with pytest.raises(sim_trial.TrialError):
        trial.execute()
    assert sent == [("POST", "http://127.0.0.1:8080/api/robot/robot_4/stop")]
    outcome = json.loads((trial.run / "outcome.json").read_text())
    assert outcome["phases"]["stop_drones"].startswith("failed: TrialError")
    assert "robot_4" in outcome["phases"]["stop_drones"]
    assert "undelivered" in outcome["phases"]["stop_drones"]


def test_an_unreadable_stop_answer_fails_the_stop_phase(tmp_path, monkeypatch):
    trial, _sent = drone_trial(tmp_path, monkeypatch, sim_trial.TrialError)
    garbled = Response()
    garbled.body = b"<html>proxy error</html>"
    monkeypatch.setattr(
        sim_trial.urllib.request, "urlopen", lambda request, timeout=None: garbled
    )
    with pytest.raises(sim_trial.TrialError):
        trial.execute()
    outcome = json.loads((trial.run / "outcome.json").read_text())
    assert outcome["phases"]["stop_drones"].startswith("failed: TrialError")


def teardown_commands(tmp_path, monkeypatch, project, *extra, failing=None):
    """The docker commands a teardown of ``project`` runs after `sim-up
    --down`, with a network and two volumes of the project left behind."""
    if project is not None:
        monkeypatch.setenv("COMPOSE_PROJECT", project)
    trial = sim_trial.Trial(run_args(tmp_path, *extra))
    trial.run.mkdir(parents=True)
    commands = []
    left = {
        "network": "abc123\n",
        "volume": f"{project}_peer_maps\n{project}_swarmdeck_runtime\n",
    }

    def run(command, **kw):
        commands.append(list(command))
        if command[0] == "docker" and command[2] == failing:
            raise sim_trial.subprocess.CalledProcessError(1, command)
        return SimpleNamespace(
            stdout=left.get(command[1], "") if "ls" in command else ""
        )

    monkeypatch.setattr(sim_trial.subprocess, "run", run)
    trial.teardown()
    return trial, [c for c in commands if c[0] == "docker"], commands


def test_teardown_removes_the_stacks_network_and_volumes(tmp_path, monkeypatch):
    """Docker's address pools ran out on 2026-11-18: every trial project and
    slot had left its network and volumes behind."""
    trial, docker, commands = teardown_commands(tmp_path, monkeypatch, "lane-slot1")
    label = "label=com.docker.compose.project=lane-slot1"
    assert commands[0][-1] == "--down"  # Containers first.
    assert docker == [
        ["docker", "network", "ls", "-q", "--filter", label],
        ["docker", "network", "rm", "abc123"],
        ["docker", "volume", "ls", "-q", "--filter", label],
        [
            "docker",
            "volume",
            "rm",
            "lane-slot1_peer_maps",
            "lane-slot1_swarmdeck_runtime",
        ],
    ]


@pytest.mark.parametrize(
    "project, extra",
    [
        (None, ()),  # The operator's stack keeps its maps and its network,
        ("swarmdeck", ()),
        ("swarmdeck-slot2", ()),  # in any slot;
        ("lane", ("--attach",)),  # a stack the trial did not start keeps them,
        ("lane", ("--keep-stack",)),  # and so does one that is kept.
    ],
)
def test_teardown_leaves_the_operators_an_attached_and_a_kept_stack(
    tmp_path, monkeypatch, project, extra
):
    _trial, docker, _commands = teardown_commands(
        tmp_path, monkeypatch, project, *extra
    )
    assert docker == []


@pytest.mark.parametrize("failing", ["ls", "rm"])
def test_what_cannot_be_removed_is_logged_and_never_raised(
    tmp_path, monkeypatch, failing
):
    trial, docker, _commands = teardown_commands(
        tmp_path, monkeypatch, "lane", failing=failing
    )
    log = (trial.run / "down.log").read_text()
    assert "lane: networks not removed" in log and "lane: volumes not removed" in log
    # The volumes are tried although the network failed.
    assert docker[-1][:3] == ["docker", "volume", failing]


def sim_up_downs(trial):
    return [c for c in trial.downs if c[-1] == "--down" and c[0].endswith("sim-up")]


@pytest.mark.parametrize("undelivered", [(), ["robot_4"]])
def test_an_interrupt_while_recharging_tears_a_kept_stack_down(
    tmp_path, monkeypatch, undelivered
):
    """Stop does not end a landed drone's recharge: it would take off again
    when the recharge completes. Nor can an undelivered stop be trusted. A
    launched drone cannot be left unattended, so --keep-stack gives way."""
    trial, sent = drone_trial(
        tmp_path, monkeypatch, None, undelivered=undelivered, real_teardown=True
    )
    trial.fleet = lambda: [fleet_robot("robot_4", "flying")]
    launched = trial.run_trial

    def run_trial():
        launched()
        trial.exploring = True
        # Later: back on its pad, recharging, relaunch pending.
        trial.fleet = lambda: [fleet_robot("robot_4", "landed")]
        raise KeyboardInterrupt("signal 2")

    trial.run_trial = run_trial
    with pytest.raises(KeyboardInterrupt):
        trial.execute()
    assert sent == [("POST", "http://127.0.0.1:8080/api/robot/robot_4/stop")]
    assert len(sim_up_downs(trial)) == 1
    outcome = json.loads((trial.run / "outcome.json").read_text())
    assert outcome["phases"]["teardown"] == "ok"
    assert outcome["teardown_reason"] == "a launched drone cannot be left unattended"
    assert (
        "a launched drone cannot be left unattended"
        in (trial.run / "down.log").read_text()
    )


def test_a_successful_trial_keeps_its_stack_with_keep_stack(tmp_path, monkeypatch):
    trial, sent = drone_trial(tmp_path, monkeypatch, None, real_teardown=True)
    trial.fleet = lambda: [fleet_robot("robot_4", "flying")]
    trial.execute()
    assert sent == []
    assert sim_up_downs(trial) == []
    outcome = json.loads((trial.run / "outcome.json").read_text())
    assert outcome["teardown_reason"] is None


def test_a_ground_trial_failure_keeps_its_stack_with_keep_stack(tmp_path, monkeypatch):
    trial, sent = drone_trial(tmp_path, monkeypatch, None, real_teardown=True)

    def run_trial():
        trial.mission = "m"
        raise sim_trial.TrialError("the simulation clock stopped")

    trial.run_trial = run_trial
    with pytest.raises(sim_trial.TrialError):
        trial.execute()
    assert sent == [] and sim_up_downs(trial) == []


def test_the_drone_stop_comes_before_every_lengthy_cleanup_phase(tmp_path, monkeypatch):
    """A landed drone's relaunch is cancelled by the stop (the adapter's
    FlightSupervisor.stop); it must arrive before recorder shutdown, publisher
    shutdown, map archival and log collection, which can take minutes."""
    trial, sent = drone_trial(tmp_path, monkeypatch, None, real_teardown=True)
    order = []
    for name in CLEANUP_PHASES:
        setattr(trial, name, lambda name=name: order.append(name))
    trial.state_recorder = SimpleNamespace(is_alive=lambda: False)
    trial.stop_state_recorder = lambda: order.append("stop_state_recorder")
    trial.recorder_dir = tmp_path / "recorder"
    stop_drones = trial.stop_drones
    trial.stop_drones = lambda: order.append("stop_drones") or stop_drones()
    trial.gui = lambda action, log, robots=None: order.append(f"gui:{action}")
    trial.fleet = lambda: [fleet_robot("robot_4", "flying")]
    launched = trial.run_trial

    def run_trial():
        launched()
        trial.exploring = True
        raise KeyboardInterrupt("signal 2")

    trial.run_trial = run_trial
    with pytest.raises(KeyboardInterrupt):
        trial.execute()
    assert sent == [("POST", "http://127.0.0.1:8080/api/robot/robot_4/stop")]
    first_cleanup = min(
        order.index(name) for name in ("stop_state_recorder", *CLEANUP_PHASES)
    )
    assert order.index("stop_drones") < first_cleanup
    assert order.index("gui:stop") < order.index("stop_drones")


@pytest.mark.parametrize("interrupted", ["stop_explore", "stop_drones"])
def test_an_interrupt_during_the_stops_still_tears_a_kept_stack_down(
    tmp_path, monkeypatch, interrupted
):
    """Ctrl-C while a stop is pending escapes the phase; the teardown
    requirement was latched before either stop was sent."""
    trial, _sent = drone_trial(tmp_path, monkeypatch, None, real_teardown=True)
    trial.fleet = lambda: [fleet_robot("robot_4", "flying")]
    launched = trial.run_trial

    def run_trial():
        launched()
        trial.exploring = True
        raise sim_trial.TrialError("the simulation clock stopped")

    def interrupt(*args, **kwargs):
        raise KeyboardInterrupt("signal 2")

    trial.run_trial = run_trial
    trial.gui = lambda action, log, robots=None: (
        interrupt() if action == "stop" and interrupted == "stop_explore" else None
    )
    if interrupted == "stop_drones":
        trial.stop_drones = interrupt
    with pytest.raises(KeyboardInterrupt):
        trial.execute()
    assert len(sim_up_downs(trial)) == 1
    assert (
        "a launched drone cannot be left unattended"
        in (trial.run / "down.log").read_text()
    )


def test_robot_state_records_keep_what_the_drone_report_judges():
    robots = [
        fleet_robot(
            "robot_4",
            "flying",
            peer_slam={"by_peer": {"robot_0": 2}},
            home_pose={"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0},
            live_mapping={"component_id": "component:abc", "robot_id": "robot_4"},
            planned_path=[{"x": 0.0, "y": 0.0}] * 500,
        )
    ]
    (record,) = sim_trial.robot_state_records(robots, 12.5, 1034.0)
    assert record["t"] == 12.5 and record["sim_s"] == 1034.0
    assert record["robot_id"] == "robot_4"
    assert record["flight"]["state"] == "flying"
    assert record["peer_slam"]["by_peer"] == {"robot_0": 2}
    assert record["pose"] == robots[0]["pose"]
    assert "home_pose" in record
    assert record["live_mapping"]["component_id"] == "component:abc"
    assert "planned_path" not in record


def test_the_state_recorder_writes_robot_states_until_stopped(tmp_path):
    import threading

    trial = sim_trial.Trial(run_args(tmp_path))
    trial.run.mkdir(parents=True)
    stop = threading.Event()
    polls = []

    def fleet():
        polls.append(1)
        if len(polls) == 3:
            stop.set()
        if len(polls) == 2:
            raise OSError("server restarting")
        return [fleet_robot("robot_0"), fleet_robot("robot_4", "landed")]

    trial.fleet = fleet
    trial.clock = lambda: {"sim_s": 100.0 + len(polls)}
    trial.record_states(stop, period_s=0.0)
    lines = (trial.run / "robot_states.jsonl").read_text().splitlines()
    records = [json.loads(line) for line in lines]
    assert [r["robot_id"] for r in records] == ["robot_0", "robot_4"] * 2
    assert records[-1]["flight"]["state"] == "landed"


def test_run_trial_records_states_and_launches_drones_before_explore(
    tmp_path, monkeypatch
):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.run.mkdir(parents=True)
    calls = []
    trial.launch = lambda: calls.append("launch")
    trial.describe_stack = lambda: {}
    trial.robots = ["robot_0", "robot_4"]
    trial.mission = "m"
    trial.start_recorder = lambda: calls.append("recorder")
    trial.wait_ready = lambda: calls.append("ready")
    trial.start_state_recorder = lambda: calls.append("states")
    polls = []
    trial.fleet = lambda: (
        polls.append(1)
        or [
            fleet_robot("robot_0"),
            fleet_robot("robot_4", "landed"),
        ]
    )
    trial.clock = lambda: {
        "sim_s": 310.0 if "gui:start" in calls else 10.0,
        "robots": {r: [10.0, r, 0.0, 0.0, 0.0, 0.0] for r in trial.robots},
    }
    trial.snapshot = lambda name, keep_grids=False: calls.append(f"snapshot:{name}")
    trial.take_off_drones = lambda drones: calls.append(("takeoff", drones)) or drones
    trial.gui = lambda action, log, robots=None: calls.append(f"gui:{action}")

    def explore(start_sim):
        # Five minutes of simulated preparation/takeoff do not consume
        # any of the requested exploration duration.
        assert start_sim == 310.0
        calls.append("explore")
        (trial.run / "end.json").write_text(json.dumps({"sim_s": 1210.0}))

    trial.explore = explore
    trial.wait_for_snapshot = lambda: None
    trial.settle_products = lambda: None
    trial.request_archive = lambda: None
    monkeypatch.setattr(sim_trial, "validate_snapshot", lambda *a: None)
    trial.run_trial()
    takeoff = ("takeoff", ["robot_4"])
    assert calls.index("states") < calls.index(takeoff) < calls.index("gui:start")
    start = json.loads((trial.run / "start.json").read_text())
    assert start["sim_s"] == 10.0  # parked calibration stays immutable
    assert start["exploration_start_sim_s"] == 310.0
    assert start["drones"] == ["robot_4"]
    # The drones come from the parked fleet state it read for calibration.
    assert len(polls) == 1


def test_a_ground_only_run_asks_the_fleet_once(tmp_path, monkeypatch):
    trial = sim_trial.Trial(run_args(tmp_path))
    trial.run.mkdir(parents=True)
    trial.launch = lambda: None
    trial.describe_stack = lambda: {}
    trial.robots = ["robot_0"]
    trial.mission = "m"
    trial.start_recorder = trial.wait_ready = trial.start_state_recorder = lambda: None
    polls, commands = [], []
    trial.fleet = lambda: polls.append(1) or [fleet_robot("robot_0")]
    trial.clock = lambda: {
        "sim_s": 10.0,
        "robots": {"robot_0": [10.0, "robot_0", 0, 0, 0, 0]},
    }
    trial.snapshot = lambda name, keep_grids=False: None
    trial.gui = lambda action, log, robots=None: commands.append(action)

    def explore(start_sim):
        (trial.run / "end.json").write_text(json.dumps({"sim_s": 1210.0}))

    trial.explore = explore
    trial.wait_for_snapshot = trial.settle_products = trial.request_archive = lambda: (
        None
    )
    monkeypatch.setattr(sim_trial, "validate_snapshot", lambda *a: None)
    trial.run_trial()
    assert len(polls) == 1
    assert commands == ["start"]
    assert json.loads((trial.run / "start.json").read_text())["drones"] == []


def test_the_state_recorder_is_stopped_whatever_ends_the_trial(tmp_path, monkeypatch):
    trial, calls = lifecycle_trial(tmp_path, monkeypatch, failing=None, main_error=True)
    started = trial.run_trial

    def run_trial():
        trial.start_state_recorder()
        started()

    trial.run_trial = run_trial
    trial.fleet = lambda: []
    with pytest.raises(sim_trial.TrialError):
        trial.execute()
    outcome = json.loads((trial.run / "outcome.json").read_text())
    assert outcome["phases"]["stop_state_recorder"] == "ok"
    assert not trial.state_recorder.is_alive()


def test_analyze_flags_a_drone_blocked_while_airborne_and_a_landing_without_recharge(
    tmp_path,
):
    """diag-drone3 fix 9: both failed silently in run drone-3mps."""
    run = tmp_path / "drone"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    start = json.loads((run / "start.json").read_text())
    start["drones"] = ["robot_4"]
    (run / "start.json").write_text(json.dumps(start))

    def record(t, state, status="exploring", alerts=(), recharge=None):
        return {
            "t": t,
            "sim_s": 100.0 + t,
            "robot_id": "robot_4",
            "exploration_status": status,
            "flight": {
                "state": state,
                "remaining_s": 500.0,
                "recharge_remaining_s": recharge,
                "alerts": [{"code": code} for code in alerts],
            },
        }

    records = [
        record(0, "flying"),
        record(5, "flying", "blocked"),
        record(40, "flying", "blocked"),
        record(45, "landing", "blocked"),
        record(50, "landed", "blocked", ("no_recharge",)),
    ]
    (run / "robot_states.jsonl").write_text(
        "".join(json.dumps(r) + "\n" for r in records)
    )
    result = sim_trial.analyze(run)
    flags = json.loads((run / "metrics.json").read_text())["drone_flags"]
    assert flags["robot_4"]["blocked_airborne"][0]["duration_s"] == 40
    assert flags["robot_4"]["landed_without_recharge"][0]["t"] == 50
    line = sim_trial.summary_line(result)
    assert "robot_4 blocked while airborne for 40 s" in line
    assert "robot_4 landed with no recharge" in line


def test_analyze_of_a_run_without_drones_has_no_drone_flags(tmp_path):
    run = tmp_path / "ground"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    result = sim_trial.analyze(run)
    assert result["drone_flags"] == {}
    assert "blocked while airborne" not in sim_trial.summary_line(result)


def test_a_subt_trial_reports_the_drones_ground_truth_wall_clearance_not_its_belief(
    tmp_path, monkeypatch
):
    """fleet6-integ6-r1: the adapter's believed pose to remembered cell
    centres said 0.11 m; the truth was 0.26 m."""
    run = tmp_path / "subt"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    start = json.loads((run / "start.json").read_text())
    start["drones"] = ["robot_4"]
    start["parameters"] = {"SWARMDECK_CONFIG": "/app/configs/6robot_subt_drone.yaml"}
    (run / "start.json").write_text(json.dumps(start))
    record = {
        "t": 0,
        "sim_s": 100.0,
        "robot_id": "robot_4",
        "flight": {"state": "flying", "min_wall_clearance_m": 0.11},
    }
    (run / "robot_states.jsonl").write_text(json.dumps(record) + "\n")
    import tools.drone_clearance as drone_clearance

    truth = {
        "robot_4": {
            "exploring": {
                "min_m": 0.26,
                "t_s": 739.7,
                "at": [0, 0, 0],
                "within_rotor_s": 0.4,
            },
            "home": {
                "min_m": 0.43,
                "t_s": 1253.1,
                "at": [0, 0, 0],
                "within_rotor_s": 0.0,
            },
        }
    }
    monkeypatch.setattr(
        drone_clearance, "run_clearance", lambda run, drones, rows: truth
    )
    result = sim_trial.analyze(run)
    assert result["drone_flags"]["robot_4"]["min_wall_clearance_m"] == 0.11
    line = sim_trial.summary_line(result)
    assert "seen wall" not in line
    assert (
        "robot_4 ground-truth wall clearance: exploring 0.26 m at 740 s "
        "(0.4 s within the rotor circle), home 0.43 m at 1253 s"
    ) in line


def test_analyze_flags_a_robot_whose_map_product_stopped_building(tmp_path):
    """fleet6-integ4-r1: the drone's product stopped at the voxel budget and
    only the mapping log said so."""
    run = tmp_path / "frozen"
    run.mkdir()
    _write_run(run, floor_x=0.0)
    start = json.loads((run / "start.json").read_text())["sim_s"]
    budget = "WorkerError: native runtime resource_limit: planner materialized voxel budget exceeded"

    def record(sim_s, robot, error):
        return {
            "t": sim_s,
            "sim_s": start + sim_s,
            "robot_id": robot,
            "peer_slam": {"product_error": error},
        }

    records = [
        record(0, "robot_0", ""),
        record(0, "robot_1", None),
        # A failed build that the next one recovers from is not a stop.
        record(10, "robot_0", "WorkerError: timeout"),
        record(20, "robot_0", ""),
        record(30, "robot_1", budget),
        record(40, "robot_1", budget),
        record(40, "robot_0", ""),
    ]
    (run / "robot_states.jsonl").write_text(
        "".join(json.dumps(r) + "\n" for r in records)
    )
    result = sim_trial.analyze(run)
    assert result["map_products_stopped"] == {
        "robot_1": {"sim_s": 30.0, "error": budget}
    }
    line = sim_trial.summary_line(result)
    assert "robot_1 map product STOPPED at 30 s" in line
    assert "voxel budget exceeded" in line
    assert "robot_0 map product" not in line


def test_drone_departure_separation_uses_synchronous_samples_and_reports_gaps():
    rows = [
        (99.0, "drone", 0, 0, 0),
        (99.0, "ground", 0, 0, 0),  # before Explore: not a minimum
        (100.0, "drone", 0, 0, 4),
        (100.0, "ground", 3, 0, 0),
        (110.0, "drone", 0, 0, 2),
        (110.0, "ground", 0, 0, 0),  # horizontal minimum, but not contact
        (130.0, "drone", 0, 0, 0),
        (130.1, "ground", 0, 0, 0),  # no invented synchronous contact
        (140.0, "drone", float("nan"), 0, 0),
        (140.0, "ground", 0, 0, 0),
        (160.0, "drone", 0, 0, 0),
        (160.0, "ground", 1, 0, 0),  # 3-D minimum, inclusive deadline
        (160.1, "drone", 0, 0, 0),
        (160.1, "ground", 0, 0, 0),  # after deadline
    ]
    result = metrics.drone_departure_separation(
        rows, "drone", ["ground", "absent"], 100.0
    )
    assert result["alignment"] == "exact_sim_stamp"
    assert result["per_ground"]["ground"] == {
        "paired_samples": 3,
        "first_s": 0.0,
        "last_s": 60.0,
        "max_gap_s": 50.0,
        "min_horizontal": {"distance_m": 0.0, "after_explore_s": 10.0},
        "min_3d": {"distance_m": 1.0, "after_explore_s": 60.0},
    }
    assert result["per_ground"]["absent"] == {
        "paired_samples": 0,
        "first_s": None,
        "last_s": None,
        "max_gap_s": 60.0,
        "min_horizontal": None,
        "min_3d": None,
    }


def test_analyze_records_first_minute_separation_from_fleet_command_not_trial_start(
    tmp_path,
):
    _write_run(tmp_path, floor_x=0.0)
    start = json.loads((tmp_path / "start.json").read_text())
    start["robots"].append("robot_4")
    start["drones"] = ["robot_4"]
    (tmp_path / "start.json").write_text(json.dumps(start))
    commands = [
        {"wall_s": 1001.0, "command": {"type": "flight_command", "action": "takeoff"}},
        {"wall_s": 1002.0, "command": {"type": "start_explore", "robot_id": "robot_4"}},
        {"wall_s": 1010.0, "command": {"type": "start_explore"}},
        {"wall_s": 1040.0, "command": {"type": "start_explore"}},
    ]
    (tmp_path / "commands.jsonl").write_text("\n".join(map(json.dumps, commands)))
    with (tmp_path / "trajectory.csv").open("a") as stream:
        for t in range(100, 161):
            stream.write(f"{t},robot_4,{0 if t < 110 else 3},0,4,0,{900 + t}\n")
    result = sim_trial.analyze(tmp_path)
    saved = json.loads((tmp_path / "metrics.json").read_text())
    assert saved["drone_departure_separation"] == result["drone_departure_separation"]
    drone = saved["drone_departure_separation"]["robot_4"]
    assert drone["explore_sim_s"] == 110.0  # start.json was sim 100
    assert drone["duration_s"] == 60.0
    ground = drone["per_ground"]["robot_0"]
    assert ground["min_horizontal"] == {"distance_m": 3.0, "after_explore_s": 0.0}
    assert ground["min_3d"] == {"distance_m": 5.0, "after_explore_s": 0.0}
    assert ground["paired_samples"] == 51
    assert ground["max_gap_s"] == 10.0  # incomplete last 10 s, not a full window


@pytest.mark.parametrize(
    "commands",
    [
        None,
        [{"wall_s": 1000, "command": {"type": "start_explore", "robot_id": "robot_4"}}],
    ],
)
def test_drone_separation_without_fleet_explore_is_unknown(tmp_path, commands):
    if commands is not None:
        (tmp_path / "commands.jsonl").write_text("\n".join(map(json.dumps, commands)))
    result = sim_trial.drone_departure_separation(
        tmp_path,
        {"drones": ["robot_4"], "robots": ["robot_0", "robot_4"]},
        [],
        lambda t: t,
    )
    assert result["robot_4"]["explore_sim_s"] is None
    assert result["robot_4"]["per_ground"] == {}
    assert result["robot_4"]["unavailable"] == "no recorded fleet Explore time"


def test_extract_wall_refusal_info_events_caps_and_counts_drops():
    import io

    event = dict(
        robot_id="robot_4", at_s=12, sequence=1, cells=[dict(centre=[1, 2, 3])]
    )
    line = "[INFO] [drone]: SWARMDECK_WALL_REFUSAL " + json.dumps(event)
    second = line.replace('"sequence": 1', '"sequence": 2')
    sink = io.StringIO()
    stats = sim_trial.extract_wall_refusals(
        [line, line, "unrelated", second], sink, limit_bytes=len(json.dumps(event)) + 2
    )
    assert len(sink.getvalue().splitlines()) == 1
    assert json.loads(sink.getvalue())["cells"] == event["cells"]
    assert stats == dict(written=1, dropped=1, duplicates=1, malformed=0)
    sink = io.StringIO()
    stats = sim_trial.extract_wall_refusals([line], sink, event_limit_bytes=10)
    assert stats["dropped"] == 1 and sink.getvalue() == ""


def test_archive_operator_commands_keeps_clicks_and_refusals():
    import io
    from tools.sim_trial import archive_operator_commands

    sink = io.StringIO()
    records = [
        {"kind": "operator_command", "type": "drive", "command_id": "teleop"},
        {
            "kind": "command_result",
            "outcome": "refused",
            "reason": "mapping authority stale",
            "command_id": "explore",
        },
    ]
    lines = ["timestamp [operator-command] " + json.dumps(r) for r in records]
    assert archive_operator_commands(["other log", *lines], sink) == 2
    saved = [json.loads(line) for line in sink.getvalue().splitlines()]
    assert all(r["source"] == "server" for r in saved)
    assert saved[1]["reason"] == "mapping authority stale"


def _event_line(seq=0):
    from adapters.exploration_telemetry import EVENT_PREFIX

    return (
        EVENT_PREFIX
        + json.dumps(
            dict(
                v=1,
                kind="goal",
                robot_id="r",
                stamp=1.0,
                wall=2.0,
                boot="123456781234423482341234567890ab",
                seq=seq,
                payload=dict(goal_id=1, phase="started", reason="accepted"),
            )
        )
        + "\n"
    )


def test_event_identity_and_conflicts(tmp_path):
    logs = tmp_path / "logs"
    logs.mkdir()
    (logs / "a.log").write_text(_event_line())
    (logs / "b.log").write_text("[INFO] " + _event_line())
    sim_trial.extract_exploration_events(tmp_path)
    assert len((tmp_path / "exploration_events.jsonl").read_text().splitlines()) == 1
    (logs / "b.log").write_text(_event_line().replace('"started"', '"reached"'))
    with pytest.raises(ValueError, match="conflicting"):
        sim_trial.extract_exploration_events(tmp_path)


def test_archive_extracts_events_and_reports_truncated_tail(tmp_path):
    _write_run(tmp_path, floor_x=0)
    logs = tmp_path / "logs"
    logs.mkdir(exist_ok=True)
    path = logs / "events.log"
    path.write_text(_event_line(0) + _event_line(1) + 'SDEVT1 {"v":')
    with pytest.warns(UserWarning, match="truncated") as warnings:
        sim_trial.analyze(tmp_path)
    assert len(warnings) == 1
    events = [
        json.loads(line)
        for line in (tmp_path / "exploration_events.jsonl").read_text().splitlines()
    ]
    # _write_run's own local_request is the third.
    assert [e["seq"] for e in events if e["kind"] == "goal"] == [0, 1]
    assert (
        json.loads((tmp_path / "exploration_events_stats.json").read_text())[
            "warning_count"
        ]
        == 1
    )
    path.write_text(_event_line(0) + 'SDEVT1 {"v":\n' + _event_line(1))
    with pytest.raises(ValueError):
        sim_trial.analyze(tmp_path)


@pytest.mark.parametrize(
    "tail",
    [
        b'SDEVT1 {"v":1,"stamp":nu',
        b'SDEVT1 {"v":1,"wall":1e+',
        'SDEVT1 {"extra":"'.encode() + b"\xf0\x9f",
    ],
)
@pytest.mark.parametrize("ending", [b"", b"\n", b"\nordinary shutdown log\n"])
def test_archive_counts_incomplete_json_and_utf8_tail(tmp_path, tail, ending):
    logs = tmp_path / "logs"
    logs.mkdir()
    (logs / "a.log").write_bytes(_event_line().encode() + tail + ending)
    with pytest.warns(UserWarning, match="truncated"):
        stats = sim_trial.extract_exploration_events(tmp_path)
    assert stats == {"event_count": 1, "warning_count": 1}


def test_event_identity_conflicts_do_not_equate_boolean_and_number(tmp_path):
    logs = tmp_path / "logs"
    logs.mkdir()
    line = _event_line().replace(
        '"reason": "accepted"', '"reason": "accepted", "extra": true'
    )
    (logs / "a.log").write_text(line + line.replace('"extra": true', '"extra": 1'))
    with pytest.raises(ValueError, match="conflicting"):
        sim_trial.extract_exploration_events(tmp_path)
    assert not (tmp_path / "exploration_events.jsonl").exists()


def test_archive_rejects_escaping_log_symlink(tmp_path):
    run = tmp_path / "run"
    logs = run / "logs"
    logs.mkdir(parents=True)
    outside = tmp_path / "outside.log"
    outside.write_text(_event_line())
    (logs / "escape.log").symlink_to(outside)
    with pytest.raises(ValueError, match="escapes"):
        sim_trial.extract_exploration_events(run)


def test_save_logs_preserves_other_evidence_when_event_extraction_fails(
    tmp_path, monkeypatch
):
    trial = sim_trial.Trial.__new__(sim_trial.Trial)
    trial.run = tmp_path
    trial.project = "test"
    trial.docker = lambda *args, **kwargs: "test-mgg-1"
    trial.container = lambda role: "test-mgg-1"
    command = {"kind": "operator_command", "type": "drive", "command_id": "teleop"}
    log = "[operator-command] " + json.dumps(command) + "\nSDEVT1 invalid\n"

    def save_fake_logs(args, *, stdout, **kwargs):
        assert args == ["docker", "logs", "--timestamps", "test-mgg-1"]
        stdout.write(log)

    monkeypatch.setattr(sim_trial.subprocess, "run", save_fake_logs)
    with pytest.raises(ValueError):
        trial.save_logs()
    assert (
        json.loads((tmp_path / "commands.jsonl").read_text())["command_id"] == "teleop"
    )
    assert (tmp_path / "obstacle_cells.jsonl").exists()
    assert json.loads((tmp_path / "obstacle_cells_stats.json").read_text())
    assert (tmp_path / "mgg.log").read_text() == log
    assert not (tmp_path / "exploration_events.jsonl").exists()


@pytest.mark.parametrize(
    "explicit,enabled", [(None, True), (False, False), (True, True)]
)
def test_controller_capture_and_raw_replay_share_explicit_recording_policy(
    explicit, enabled
):
    assert sim_trial.replay_recording_enabled(explicit) is enabled


# ------------------------------------------------------------ Home phase


def test_return_home_is_the_dashboards_message_for_each_robot():
    assert sim_trial.gui_commands("home", ["robot_0", "robot_5"]) == [
        {"type": "return_home", "robot_id": "robot_0"},
        {"type": "return_home", "robot_id": "robot_5"},
    ]
    with pytest.raises(ValueError):
        sim_trial.gui_commands("home", [])


def test_a_robot_is_home_within_a_metre_and_a_drone_only_once_landed():
    parked = {"robot_0": (0.0, 0.0), "robot_1": (0.0, 2.0), "robot_5": (-3.0, 0.0)}
    positions = {"robot_0": (0.6, 0.6), "robot_1": (0.0, 3.1), "robot_5": (-3.0, 0.2)}
    flying = [fleet_robot("robot_0"), fleet_robot("robot_5", "flying")]
    assert sim_trial.not_home(positions, parked, flying) == ["robot_1", "robot_5"]
    landed = [fleet_robot("robot_5", "landed")]
    assert sim_trial.not_home(positions, parked, landed) == ["robot_1"]
    # a robot the recorder lost is not home
    assert sim_trial.not_home({}, {"robot_0": (0.0, 0.0)}, []) == ["robot_0"]


def home_trial(tmp_path, positions, timeout="300"):
    """A two-robot trial in its Home phase; each clock read advances 2 s and
    takes the next robot_1 position (robot_0 stands at home throughout)."""
    trial = sim_trial.Trial(run_args(tmp_path, "--home", timeout))
    trial.run.mkdir(parents=True)
    trial.robots = ["robot_0", "robot_1"]
    trial.parked = {"robot_0": (0.0, 0.0), "robot_1": (0.0, 2.0)}
    sent, posts = [], []
    sim = iter(range(1000, 100_000, 2))
    where = iter(positions)
    last = [positions[0]]

    def clock():
        last[0] = next(where, last[0])
        return {
            "sim_s": next(sim),
            "robots": {
                "robot_0": [0, 0, 0.1, 0.0, 0.2, 0.0],
                "robot_1": [0, 0, *last[0], 0.2, 0.0],
            },
        }

    trial.clock = clock
    trial.fleet = lambda: [fleet_robot("robot_0"), fleet_robot("robot_1")]
    trial.gui = lambda action, log, robots=None: sent.append((action, robots))
    trial.post = lambda path, body=None: posts.append(path) or {}
    return trial, sent, posts


def test_the_home_phase_ends_once_every_robot_has_been_home_for_five_seconds(
    tmp_path,
):
    trial, sent, posts = home_trial(tmp_path, [(40.0, 2.0), (20.0, 2.0), (0.5, 2.0)])
    record = trial.home(sleep=lambda s: None)
    assert sent == [("home", ["robot_0", "robot_1"])]
    assert posts == [] and trial.homing is False
    assert (record["ended"], record["away"]) == ("all home", [])
    assert record["command_sim_s"] == 1000
    # home at the third read (1004 s), settled 6 s later, then the end read
    assert record["end_sim_s"] == 1012
    assert json.loads((trial.run / "home.json").read_text()) == record


def test_a_robot_not_home_at_the_timeout_is_stopped(tmp_path):
    trial, sent, posts = home_trial(tmp_path, [(40.0, 2.0)], timeout="60")
    record = trial.home(sleep=lambda s: None)
    assert (record["ended"], record["away"]) == ("timeout", ["robot_1"])
    assert posts == ["/api/robot/robot_1/stop"]
    assert record["end_sim_s"] - record["command_sim_s"] == 62
    assert record["timeout_s"] == 60.0


def test_no_home_phase_without_the_flag_and_its_timeout_is_bounded(tmp_path):
    assert run_args(tmp_path).home == 0.0
    sim_trial.validate_timings(run_args(tmp_path, "--home", "1800"))
    with pytest.raises(SystemExit, match="--home"):
        sim_trial.validate_timings(run_args(tmp_path, "--home", "1801"))


def route_trial(tmp_path, statuses, poses):
    """A one-robot trial driven through three poses along +x of a world that
    is its navigation frame; each poll reads the next status and position."""
    trial = sim_trial.Trial(
        run_args(
            tmp_path,
            *("--drive-to", "10,0,0", "--drive-to", "20,0,0", "--drive-to", "30,0,0"),
            *("--drive-timeout", "600"),
        )
    )
    trial.robots = ["robot_0"]
    posts = []
    sim = iter(range(0, 10_000, 10))
    pose, status = iter(poses), iter(statuses)
    trial.post = lambda path, body=None: posts.append((path, body)) or {}
    trial.clock = lambda: {
        "sim_s": next(sim),
        "robots": {"robot_0": [0, 0, *next(pose), 0.0, 0.0]},
    }
    trial.fleet = lambda: [{"robot_id": "robot_0", "nav_status": next(status)}]
    return trial, posts, {"robot_0": (0.0, 0.0, 0.0, 0.0)}


def test_a_drive_route_sends_the_next_pose_three_metres_before_the_one_it_passes(
    tmp_path,
):
    xs = [0, 5, 7.5, 12, 17.2, 25, 29.8]
    statuses = ["active", "active", "active", "active", "active", "succeeded"]
    trial, posts, frame = route_trial(tmp_path, statuses, [(x, 0) for x in xs])
    record = trial.drive_in(frame, sleep=lambda s: None)
    assert [goal["x"] for _, goal in posts] == [10.0, 20.0, 30.0]
    assert (record["poses"], record["passed"], record["arrived"]) == (3, 2, True)
    assert record["goal_world"] == [30.0, 0.0, 0.0]


def test_a_drive_route_resends_a_failed_leg_and_ignores_the_status_of_the_last(
    tmp_path,
):
    # "succeeded" right after the last goal is sent is still the leg before
    xs = [0, 4, 4, 8, 18, 18, 29.5, 29.5]
    statuses = ["active", "failed", "active", "active", "succeeded", "active"]
    statuses.append("succeeded")
    trial, posts, frame = route_trial(tmp_path, statuses, [(x, 0) for x in xs])
    record = trial.drive_in(frame, sleep=lambda s: None)
    assert [goal["x"] for _, goal in posts] == [10.0, 10.0, 20.0, 30.0]
    assert (record["nav_status"], record["arrived"]) == ("succeeded", True)


def test_a_drive_route_stopped_on_the_way_has_not_arrived(tmp_path):
    trial, posts, frame = route_trial(tmp_path, ["active"] * 100, [(8, 0)] * 100)
    record = trial.drive_in(frame, sleep=lambda s: None)
    assert posts[-1][0] == "/api/robot/robot_0/stop"
    assert (record["passed"], record["arrived"]) == (1, False)
    with pytest.raises(SystemExit, match="--drive-to"):
        sim_trial.validate_timings(
            run_args(tmp_path, "--drive-to", "1,2,0", "--drive-to", "1,2")
        )


def test_the_home_phase_ends_once_no_robot_still_away_is_navigating(tmp_path):
    """A robot that stops short and reports its navigation ended is not
    waited for until the timeout; one that has not set off yet is."""
    trial, sent, posts = home_trial(tmp_path, [(40.0, 2.0)])
    statuses = iter(["failed"] * 3 + ["active"] * 5 + ["failed", "active"])
    trial.fleet = lambda: [
        fleet_robot("robot_0"),
        fleet_robot("robot_1", nav_status=next(statuses, "succeeded")),
    ]
    record = trial.home(sleep=lambda s: None)
    assert (record["ended"], record["away"]) == ("all finished", ["robot_1"])
    assert posts == ["/api/robot/robot_1/stop"]
    # it reports for good at the eleventh read (1022 s), has done so for 15 s
    # at 1038 s, then the end read
    assert record["end_sim_s"] == 1040
    assert sim_trial.navigating(
        ["robot_1", "robot_5"],
        [
            fleet_robot("robot_1", nav_status="failed"),
            fleet_robot("robot_5", "flying", nav_status="failed"),
        ],
    ) == ["robot_5"]
