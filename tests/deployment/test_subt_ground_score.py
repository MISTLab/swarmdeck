"""Pure parts of the SubT ground-truth score: motion, new ground, line of
sight on a tiny synthetic floor raster, and run loading. No mesh needed."""

import json

import numpy as np
import pytest

from tools import subt_ground_score as score


def track(segments, rate_hz=10.0, start=(0.0, 0.0), yaw=0.0):
    """``(t, x, y, z, yaw)`` rows driving ``(duration_s, speed)`` segments
    along +x with a constant heading; negative speed is reversing."""
    rows, t, x = [], 0.0, start[0]
    dt = 1.0 / rate_hz
    for duration, speed in segments:
        for _ in range(round(duration * rate_hz)):
            rows.append((t, x, start[1], 0.2, yaw))
            t, x = t + dt, x + speed * dt
    rows.append((t, x, start[1], 0.2, yaw))
    return np.array(rows)


def cell_centre(i, j):
    return score.X0 + (i + 0.5) * score.RES, score.Y0 + (j + 0.5) * score.RES


def test_motion_separates_forward_stop_and_reverse():
    m = score.motion(track([(20, 1.5), (10, 0.0), (10, -0.5)]))
    assert m["duration_s"] == 40.0
    assert m["distance_m"] == pytest.approx(35.0, abs=0.1)
    # 30 s of 40 move; the 1 s window widens each stop/start by under 0.5 s,
    # at speeds between 0.1 m/s and the cruise speed
    assert m["moving_pct"] == pytest.approx(76.0, abs=2.0)
    assert m["fast_pct"] == pytest.approx(64.5, abs=2.0)
    assert m["mean_moving_mps"] == pytest.approx(1.15, abs=0.05)
    assert m["reverse_pct"] == pytest.approx(33.3, abs=2.0)
    assert m["flips_per_min"] == pytest.approx(1.5)
    # from 0.5 m before the stop (1/3 s) through the stop (10 s) to 0.5 m
    # behind it (2 s of reversing)
    assert m["longest_stay_s"] == pytest.approx(12.3, abs=0.3)
    assert m["min_z"] == 0.2


def test_reverse_follows_the_yaw_heading_not_the_world_axis():
    backwards = score.motion(track([(10, 1.0)], yaw=np.pi))
    assert backwards["reverse_pct"] == 100.0
    assert backwards["flips_per_min"] == 0.0


def test_sparse_legacy_rows_still_give_speed():
    # cmd.jsonl gt rows come every ~0.6 s: the span widens to 1.2 s
    m = score.motion(track([(30, 1.0)], rate_hz=1 / 0.6))
    assert m["moving_pct"] == 100.0
    assert m["mean_moving_mps"] == pytest.approx(1.0, abs=0.01)


def test_a_recording_gap_has_no_speed_and_no_time():
    rows = track([(10, 1.0)])
    rows[50:, 0] += 30.0  # 30 s hole in the middle
    v = score.window_velocity(rows[:, 0], rows[:, 1:3])
    assert np.isnan(v[49]).all() and np.isnan(v[50]).all()
    assert score.motion(rows)["moving_pct"] == 100.0


@pytest.mark.parametrize("step_m", [0.5, 0.05])
def test_new_ground_is_the_first_stay_in_each_cell(step_m):
    out = np.arange(0, 10 + step_m / 2, step_m)
    out_and_back = np.r_[out, out[-2::-1]]
    xy = np.c_[out_and_back, np.zeros_like(out_and_back)]
    distance, onto_new = score.new_ground(xy)
    assert distance == pytest.approx(20.0)
    # 2 m cells centred on 0, 2, ..., 10: all of the way out is new, and the
    # way back only until it leaves the last cell (x < 9); the same at any
    # sample spacing
    assert onto_new == pytest.approx(11.0)


def test_longest_stay_uses_the_stay_radius():
    t = np.arange(0, 20, 1.0)
    xy = np.c_[np.r_[np.zeros(10), np.arange(1, 11) * 2.0], np.zeros(20)]
    xy[3:9, 1] = 0.4  # wobbling within 0.5 m of the first spot
    assert score.longest_stay(t, xy) == 9.0


def test_line_of_sight_stops_at_non_floor_and_range():
    floor = np.zeros((9, 60), bool)
    floor[2:7, 5:55] = True
    floor[:, 30] = False  # a wall across the corridor
    floor[4, 24] = False  # a one-cell pillar on the robot's row
    rj, ri = score.visible(floor, 20, 4, score.view_rays(10.0))
    seen = np.zeros_like(floor)
    seen[rj, ri] = True
    assert seen[4, 20] and seen[2, 20] and seen[6, 10] and seen[2, 28]
    assert seen[4, 5]  # the corridor's end, 7.5 m away
    assert not seen[4, 26] and not seen[4, 29]  # in the pillar's shadow
    assert not seen[:, 30:].any()  # behind the wall
    assert not seen[~floor].any()
    # open floor: exactly the cells within range
    rays = score.view_rays(10.0)
    rj, ri = score.visible(np.ones((60, 60), bool), 30, 30, rays)
    assert len(ri) == len(rays[1]) == len(set(zip(ri, rj)))
    assert (np.hypot(ri - 30, rj - 30) * score.RES <= 10.0).all()
    assert (np.hypot(ri - 30, rj - 30) * score.RES > 9.5).any()


def test_off_floor_pose_sees_nothing_and_explore_counts_union():
    floor = np.zeros((9, 60), bool)
    floor[2:7, 5:55] = True
    floor[:, 30] = False
    left, right, rock = cell_centre(20, 4), cell_centre(40, 4), cell_centre(2, 0)
    samples = np.array(
        [(0.0, *rock), (10.0, *left), (20.0, *left), (70.0, *right), (130.0, *left)]
    )
    times, counts, explored = score.explore(samples, floor, 10.0)
    assert counts[0] == 0
    assert counts[1] == counts[2] > 0
    assert counts[3] > counts[2] and counts[4] == counts[3]
    assert explored.sum() == counts[-1] and not explored[~floor].any()
    # at 0 s only the off-floor pose; at 60 s the left view; at 120 s both
    assert score.minute_marks(times, counts, 130.0) == [0, counts[2], counts[3]]


def write_trajectory(run, start=None):
    (run / "recorder").mkdir()
    (run / "recorder" / "trajectory.csv").write_text(
        "sim_s,robot,x,y,z,yaw,wall_s,roll,pitch\n"
        "4.0,robot_2,7,7,0.19,0.0,99,0,0\n"
        "4.5,robot_0,0,2,0.19,0.1,99.5,0,0\n"
        "5.0,robot_0,1,2,0.19,0.1,100,0,0\n"
        "5.0,robot_4,1,2,2.5,0.0,100,0,0\n"
        "5.1,robot_1,3,4,0.19,0.0,100.1,,\n"
        "5.2,robot_0,1.1,2,0.19,0.1,100.2,0,0\n"
    )
    if start is not None:
        (run / "start.json").write_text(json.dumps(start))
    (run / "cmd.jsonl").write_text('{"k": "gt", "w": 1, "x": 0, "y": 0}\n')


def test_a_trial_is_scored_from_its_exploration_start_without_drones(tmp_path):
    start = {"sim_s": 4.0, "exploration_start_sim_s": 5.0, "drones": ["robot_4"]}
    write_trajectory(tmp_path, start)
    tracks, source, clock, origin, excluded = score.read_tracks(tmp_path)
    assert (source, clock) == ("recorder/trajectory.csv", "sim")
    assert (origin, excluded) == ("start.json exploration_start_sim_s", ["robot_4"])
    # robot_2 has only a sample before the start; robot_0 loses its first
    assert sorted(tracks) == ["robot_0", "robot_1"]
    np.testing.assert_allclose(tracks["robot_0"][:, 0], [0.0, 0.2])
    np.testing.assert_allclose(tracks["robot_1"][0], [0.1, 3, 4, 0.19, 0.0])
    window = score.first_minutes(tracks, 0.1 / 60)
    assert window["robot_0"].shape == (1, 5) and "robot_1" in window


def test_a_trial_without_the_exploration_start_uses_sim_s(tmp_path):
    write_trajectory(tmp_path, {"sim_s": 4.0})
    tracks, _, _, origin, excluded = score.read_tracks(tmp_path)
    assert (origin, excluded) == ("start.json sim_s", [])
    np.testing.assert_allclose(tracks["robot_2"][:, 0], [0.0])
    np.testing.assert_allclose(tracks["robot_0"][:, 0], [0.5, 1.0, 1.2])


def test_a_trial_without_start_json_fails(tmp_path):
    write_trajectory(tmp_path)
    with pytest.raises(FileNotFoundError, match="start.json"):
        score.read_tracks(tmp_path)


def test_legacy_cmd_jsonl_gt_rows_on_the_wall_clock(tmp_path):
    rows = [
        {"w": 1000.6, "k": "gt", "x": 1.0, "y": 0.0, "z": 0.19, "yaw": 0.0},
        {"w": 1000.5, "k": "odom", "vx": 1.0, "wz": 0.0},
        {"w": 1000.0, "k": "gt", "x": 0.0, "y": 0.0, "z": 0.19, "yaw": 0.0},
    ]
    (tmp_path / "cmd.jsonl").write_text(
        "not json\n" + "".join(json.dumps(r) + "\n" for r in rows)
    )
    tracks, source, clock, origin, excluded = score.read_tracks(tmp_path)
    assert (source, clock, origin, excluded) == (
        "cmd.jsonl",
        "wall",
        "first sample",
        [],
    )
    np.testing.assert_allclose(tracks["robot_0"][:, :2], [[0.0, 0.0], [0.6, 1.0]])


def test_the_cache_key_follows_mesh_content_and_model(tmp_path, monkeypatch):
    mesh = tmp_path / "a.glb"
    mesh.write_bytes(b"one")
    first = score.cache_path(mesh, tmp_path)
    assert first.parent == tmp_path
    mesh.write_bytes(b"two")
    second = score.cache_path(mesh, tmp_path)
    monkeypatch.setitem(score.MODEL, "headroom", 1.2)
    assert len({first, second, score.cache_path(mesh, tmp_path)}) == 3
