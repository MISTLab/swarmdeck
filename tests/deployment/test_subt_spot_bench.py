"""Pure parts of the SubT spot bench: stall time, walking distance over the
floor raster, and tilt-trip timing. No mesh or simulator needed."""

import math

import numpy as np
import pytest

from tools import sim_trial
from tools import subt_ground_score as gt
from tools import subt_spot_bench as bench


def stops(segments, rate_hz=10.0):
    """``(t, xy)`` of a robot that alternates ``(duration_s, speed)`` segments
    along +x."""
    t, x, rows = 0.0, 0.0, []
    for duration, speed in segments:
        for _ in range(round(duration * rate_hz)):
            rows.append((t, x))
            t, x = t + 1 / rate_hz, x + speed / rate_hz
    rows.append((t, x))
    a = np.array(rows)
    return a[:, 0], np.c_[a[:, 1], np.zeros(len(a))]


def test_only_stays_of_thirty_seconds_count_as_stall():
    # a stay runs from 0.5 m before a stop to 0.5 m after it: at 1 m/s a
    # 28 s stop is a 29 s stay, a 40 s stop a 41 s one
    t, xy = stops([(10, 1.0), (40, 0.0), (10, 1.0), (28, 0.0), (10, 1.0), (60, 0.0)])
    spans = gt.stall_intervals(t, xy)
    assert len(spans) == 2, "the 28 s stop is not a stall"
    (a0, b0), (a1, b1) = spans
    assert a0 == pytest.approx(9.5, abs=0.15) and b0 == pytest.approx(50.5, abs=0.15)
    assert a1 == pytest.approx(97.5, abs=0.15) and b1 == pytest.approx(t[-1])


def test_overlapping_stays_merge_and_a_creep_out_of_the_radius_splits_them():
    # 35 s still, 0.4 m creep (inside the radius), 35 s still: one stall
    t, xy = stops([(35, 0.0), (4, 0.1), (35, 0.0)])
    spans = gt.stall_intervals(t, xy)
    assert len(spans) == 1 and spans[0][1] - spans[0][0] == pytest.approx(t[-1])
    # with a 1.2 m creep it is two stalls, 2 s of the creep between them
    t, xy = stops([(35, 0.0), (12, 0.1), (35, 0.0)])
    (a0, b0), (a1, b1) = gt.stall_intervals(t, xy)
    assert a0 == 0.0 and b1 == pytest.approx(t[-1])
    assert a1 - b0 == pytest.approx(2.0, abs=0.3)


def test_a_stall_during_the_drive_in_counts_toward_the_spot_run():
    # Drive-in goal sent at sim 20 s, exploration from 100 s, 60 s scored:
    # 10 s driving, 70 s stopped short (the drive stall), then driving on.
    t, xy = stops([(10, 1.0), (70, 0.0), (60, 1.0)])
    rows = [(20.0 + s, "robot_0", x, y, 0.0, 0.0, 0.0, 0.0) for s, (x, y) in zip(t, xy)]
    rows.append((50.0, "robot_1", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    st, sxy = bench.scored_track(rows, "robot_0", 100.0, 60.0, drive_sent_s=20.0)
    assert st[0] == pytest.approx(-80.0) and st[-1] == pytest.approx(60.0, abs=0.1)
    [(a, b)] = gt.stall_intervals(st, sxy)
    assert a == pytest.approx(-70.5, abs=0.15) and b == pytest.approx(0.5, abs=0.15)
    # Without a drive-in only the exploration window is scored: no stall.
    st, sxy = bench.scored_track(rows, "robot_0", 100.0, 60.0)
    assert st[0] >= 0 and gt.stall_intervals(st, sxy) == []


def floor_raster(cells):
    floor = np.zeros((gt.NY, gt.NX), dtype=bool)
    for i, j in cells:
        floor[j, i] = True
    return floor


def centre(i, j):
    return gt.X0 + (i + 0.5) * gt.RES, gt.Y0 + (j + 0.5) * gt.RES


def test_floor_distance_walks_around_walls_without_cutting_corners():
    # an L: 10 cells along +x, then 10 cells along +y
    cells = [(i, 0) for i in range(10)] + [(9, j) for j in range(1, 10)]
    dist = bench.floor_distance(floor_raster(cells), *centre(0, 0))
    assert dist[0, 9] == pytest.approx(9 * gt.RES)
    assert dist[9, 9] == pytest.approx(18 * gt.RES), "no straight line across"
    assert math.isinf(dist[5, 5])
    # a diagonal step needs both cells it cuts: a 2x2 block allows it
    dist = bench.floor_distance(
        floor_raster([(0, 0), (1, 0), (0, 1), (1, 1)]), *centre(0, 0)
    )
    assert dist[1, 1] == pytest.approx(gt.RES * 2**0.5)
    dist = bench.floor_distance(floor_raster([(0, 0), (1, 1)]), *centre(0, 0))
    assert math.isinf(dist[1, 1])


def test_floor_distance_from_off_floor_reaches_nothing():
    dist = bench.floor_distance(floor_raster([(1, 1)]), *centre(0, 0))
    assert np.isinf(dist).all()


def test_tips_are_placed_on_the_simulated_clock_per_robot():
    cancel = "; cancelling the route as a controller no-progress failure"
    lines = [
        f"[WARN] [1000.5] [adapter]: [robot_0] tilt 27° past the 25° limit (..){cancel}",
        "[WARN] [1000.6] [adapter]: [robot_0] local motion fenced: tilt 27° past the "
        + "25° limit (roll -3°, pitch -27°); replanning",
        f"[WARN] [1001.0] [adapter]: [robot_1] tilt 26° past the 25° limit (..){cancel}",
        "[WARN] [1002.0] [adapter]: [robot_0] tilt 31° exceeds the 30° terminal limit "
        + f"(..){cancel}",
    ]
    pairs = [(1000.0, 100.0), (1002.0, 101.0)]  # the simulation at half speed
    assert bench.tilt_events(lines, bench.TIP, "robot_0", pairs, 60.0) == [40.25]
    assert bench.tilt_events(lines, bench.TERMINAL, "robot_0", pairs, 60.0) == [41.0]
    assert bench.tilt_events(lines, bench.TIP, "robot_2", pairs, 60.0) == []


def test_a_burst_of_tip_lines_is_one_tip():
    # the adapter repeats the line every ~0.5 s while the robot stays tipped
    times = [63.1, 63.7, 64.2, 70.2, 70.7, 71.2, 77.2, 90.0]
    assert bench.bursts(times) == [63.1, 70.2, 77.2, 90.0]
    assert bench.bursts([]) == []


def test_a_hazard_west_of_the_origin_reaches_sim_trial_as_its_drive_to_pose():
    # argparse takes "-2.25,..." after a bare --drive-to for an option, so the
    # spot run exited 2 before it started (lane bunkerbody3, 2026-11-22)
    hazard = {"x": -2.25, "y": -19.56, "yaw": 3.037}
    args = sim_trial.parser().parse_args(
        ["run", "--scenario", "configs/x.yaml", *bench.drive_to_args(hazard)]
    )
    assert args.drive_to == [(-2.25, -19.56, 3.037)]
    assert bench.drive_to_args({"x": 1.0, "y": 2.0}) == []
