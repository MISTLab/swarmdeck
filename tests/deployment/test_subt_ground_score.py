"""Pure parts of the SubT ground-truth score: motion, new ground, line of
sight on a tiny synthetic floor raster, and run loading. No mesh needed."""

import json
import math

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


def test_off_floor_pose_sees_nothing_and_first_seen_keeps_the_first_time():
    floor = np.zeros((9, 60), bool)
    floor[2:7, 5:55] = True
    floor[:, 30] = False
    left, right, rock = cell_centre(20, 4), cell_centre(40, 4), cell_centre(2, 0)
    samples = np.array(
        [(0.0, *rock), (10.0, *left), (20.0, *left), (70.0, *right), (130.0, *left)]
    )
    seen = score.first_seen(samples, floor, 10.0)
    assert not np.isfinite(seen[~floor]).any()
    assert set(np.unique(seen[np.isfinite(seen)])) == {10.0, 70.0}
    left_cells, both = int((seen == 10.0).sum()), int(np.isfinite(seen).sum())
    assert 0 < left_cells < both
    # at 0 s only the off-floor pose; at 60 s the left view; at 120 s both
    assert score.minute_marks(seen, 130.0) == [0, left_cells, both]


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


def test_a_trial_is_read_from_its_exploration_start_with_its_drones(tmp_path):
    start = {"sim_s": 4.0, "exploration_start_sim_s": 5.0, "drones": ["robot_4"]}
    write_trajectory(tmp_path, start)
    (tmp_path / "end.json").write_text(json.dumps({"sim_s": 65.0}))
    recording = score.read_tracks(tmp_path)
    tracks = recording.tracks
    assert (recording.source, recording.clock) == ("recorder/trajectory.csv", "sim")
    assert recording.origin == "start.json exploration_start_sim_s"
    assert (recording.drones, recording.t0, recording.end_s) == (["robot_4"], 5.0, 60.0)
    # robot_2 has only a sample before the start; robot_0 loses its first
    assert sorted(tracks) == ["robot_0", "robot_1", "robot_4"]
    np.testing.assert_allclose(tracks["robot_0"][:, 0], [0.0, 0.2])
    np.testing.assert_allclose(tracks["robot_1"][0, :5], [0.1, 3, 4, 0.19, 0.0])
    assert np.isnan(tracks["robot_1"][0, 5:]).all()
    # home is the first recorded sample, before the origin too
    assert recording.home["robot_0"] == (0.0, 2.0, 0.19)
    assert recording.home["robot_2"] == (7.0, 7.0, 0.19)
    assert recording.clock_pairs[0] == (99.0, 4.0)
    window = score.first_minutes(tracks, 0.1 / 60)
    assert window["robot_0"].shape == (1, 7) and "robot_1" in window


def test_a_trial_without_the_exploration_start_uses_sim_s(tmp_path):
    write_trajectory(tmp_path, {"sim_s": 4.0})
    recording = score.read_tracks(tmp_path)
    tracks = recording.tracks
    assert (recording.origin, recording.drones) == ("start.json sim_s", [])
    assert recording.end_s is None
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
    recording = score.read_tracks(tmp_path)
    tracks = recording.tracks
    assert recording[1:5] == ("cmd.jsonl", "wall", "first sample", [])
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


# ----------------------------------------------------------------------- fleet

# Clear of SHARED_STEM (the hangar and the first tunnel): y = 50.
LANE_Y = 50.0


def fleet_track(segments, start, t0=0.0, rate_hz=10.0, z=0.2):
    """``(t, x, y, z, yaw, roll, pitch)`` rows driving ``(duration_s, vx, vy)``
    segments from ``start``, level."""
    rows, t, (x, y) = [], t0, start
    for duration, vx, vy in segments:
        yaw = math.atan2(vy, vx) if vx or vy else 0.0
        for _ in range(round(duration * rate_hz)):
            rows.append((t, x, y, z, yaw, 0.0, 0.0))
            t, x, y = t + 1 / rate_hz, x + vx / rate_hz, y + vy / rate_hz
    rows.append((t, x, y, z, 0.0, 0.0, 0.0))
    return np.array(rows)


def test_coverage_shares_add_up_to_the_union():
    inf = np.inf
    a = np.array([[1.0, 5.0, 9.0], [inf, inf, inf]])
    b = np.array([[3.0, 5.0, inf], [2.0, inf, inf]])
    shares = score.coverage_shares({"robot_0": a, "robot_1": b})
    # robot_0 was first on its three cells (the tie at 5 s goes to it)
    assert shares["robot_0"] == {"cells": 3, "first": 3, "already_seen": 0}
    # robot_1: one cell robot_0 had seen, the tie (neither), one of its own
    assert shares["robot_1"] == {"cells": 3, "first": 1, "already_seen": 1}
    union = np.isfinite(np.minimum(a, b)).sum()
    assert sum(share["first"] for share in shares.values()) == union == 4


def test_a_burst_over_the_tilt_limit_is_one_tip():
    track = fleet_track([(20, 1.0, 0.0)], (30.0, LANE_Y))
    track[50:56, 6] = 0.50  # 28.6 deg of pitch from 5.0 to 5.5 s
    track[65, 5] = -0.46  # 26.4 deg of roll 1 s later: the same tip
    track[120, 5] = 0.44  # 25.2 deg at 12 s: another
    track[150, 6] = 0.42  # 24.1 deg: under the limit
    first, second = score.tips(track)
    assert first == pytest.approx((5.0, 35.0, LANE_Y, 28.65), abs=0.01)
    assert second[0] == pytest.approx(12.0) and second[3] == pytest.approx(
        25.2, abs=0.1
    )
    track[:, 5:] = np.nan  # a recording without roll and pitch
    assert score.tips(track) == []


def test_redriven_metres_follow_another_robot_only_well_behind_it():
    lead = fleet_track([(60, 1.0, 0.0)], (30.0, LANE_Y))
    near_lead = score.earliest_near(lead)
    follow = fleet_track([(60, 1.0, 0.0)], (30.0, LANE_Y), t0=100.0)
    assert score.redriven_m(follow, near_lead) == pytest.approx(60.0, abs=1.0)
    # the leader did not follow its follower
    assert score.redriven_m(lead, score.earliest_near(follow)) == 0.0
    # 10 s behind is driving together, not again
    together = fleet_track([(60, 1.0, 0.0)], (30.0, LANE_Y), t0=10.0)
    assert score.redriven_m(together, near_lead) == 0.0
    # 4.5 m beside the path is not near it
    beside = fleet_track([(60, 1.0, 0.0)], (30.0, LANE_Y + 4.5), t0=100.0)
    assert score.redriven_m(beside, near_lead) == 0.0
    # the hangar and the first tunnel are everyone's way out
    stem = fleet_track([(25, 1.0, 0.0)], (-10.0, 0.0))
    again = fleet_track([(25, 1.0, 0.0)], (-10.0, 0.0), t0=100.0)
    assert score.in_stem(stem[:, 1:3]).all()
    assert score.redriven_m(again, score.earliest_near(stem)) == 0.0


def test_redriven_metres_count_a_robot_on_its_own_path_again():
    # 40 m out and 40 m back at 1 m/s: the way back is its own path from
    # where it passed over 30 s before (27 m of it, 3 m of nearness included)
    track = fleet_track([(40, 1.0, 0.0), (40, -1.0, 0.0)], (30.0, LANE_Y))
    assert score.redriven_m(track, score.earliest_near(track)) == pytest.approx(
        26.5, abs=1.5
    )


def test_blocked_seconds_are_stops_near_a_robot_after_leaving_the_start():
    peer = fleet_track([(200, 0.0, 0.0)], (62.0, LANE_Y))
    # waits 20 s, drives to 2 m from the peer, stands 40 s, backs off 10 m,
    # stands 50 s there
    robot = fleet_track(
        [(20, 0, 0), (30, 1.0, 0), (40, 0, 0), (10, -1.0, 0), (50, 0, 0)],
        (30.0, LANE_Y),
    )
    left = score.left_start_s(robot)
    assert left == pytest.approx(21.0, abs=0.2)
    seconds, by = score.stopped_near(robot, {"robot_1": peer}, left)
    assert seconds == pytest.approx(40.0, abs=1.5)
    assert by == {"robot_1": pytest.approx(40.0, abs=1.5)}
    # parked beside a neighbour before leaving is the departure order
    parked = fleet_track([(100, 0.0, 0.0)], (60.0, LANE_Y))
    assert score.left_start_s(parked) is None
    assert score.stopped_near(parked, {"robot_1": peer}, None) == (0.0, {})


def test_trail_distance_skips_side_trips_and_closes_loops():
    def path(*corners):
        legs = [
            np.linspace(a, b, int(math.dist(a, b) * 10) + 1)
            for a, b in zip(corners, corners[1:])
        ]
        return np.concatenate(legs)

    # 50 m out, 10 m into a side tunnel and back, 20 m on
    side_trip = path((0, 0), (50, 0), (50, 10), (50, 0), (70, 0))
    assert score.trail_distance(side_trip) == pytest.approx(70.0, abs=1.5)
    # a 30 m square ending 1.5 m from its start: home is across the gap
    loop = path((0, 0), (30, 0), (30, 30), (0, 30), (0, 1.5))
    assert score.trail_distance(loop) == pytest.approx(1.5, abs=1.0)


def home_recording(drone_lands=True):
    """robot_0 drives 100 m out and, told at 130 s, all the way home;
    robot_1 comes 20 m back and stops 30 m short; the drone flies 40 m out
    and back to its pad."""
    stay = 30
    ground = fleet_track(
        [(100, 1.0, 0), (stay, 0, 0), (100, -1.0, 0), (30, 0, 0)], (0.0, LANE_Y)
    )
    short = fleet_track(
        [(50, 1.0, 0), (80, 0, 0), (20, -1.0, 0), (110, 0, 0)], (0.0, LANE_Y + 4)
    )
    drone = fleet_track(
        [(40, 1.0, 0), (90, 0, 0), (40, -1.0, 0), (90, 0, 0)], (0.0, LANE_Y + 8), z=1.5
    )
    if drone_lands:
        drone[drone[:, 0] >= 180.0, 3] = 0.05
    home = {
        "robot_0": (0.0, LANE_Y, 0.2),
        "robot_1": (0.0, LANE_Y + 4, 0.2),
        "robot_5": (0.0, LANE_Y + 8, 0.05),
    }
    tracks = {"robot_0": ground, "robot_1": short, "robot_5": drone}
    return score.Recording(
        tracks, "recorder/trajectory.csv", "sim", "test", ["robot_5"], home, 1000.0,
        120.0, [],
    )  # fmt: skip


def test_home_phase_is_measured_from_the_command_per_robot(tmp_path):
    (tmp_path / "home.json").write_text(
        json.dumps(
            {
                "command_sim_s": 1130.0,
                "end_sim_s": 1260.0,
                "timeout_s": 600.0,
                "ended": "timeout",
            }
        )
    )
    states = [
        {"sim_s": 1200.0, "robot_id": "robot_1", "nav_status": "active"},
        {
            "sim_s": 1255.0,
            "robot_id": "robot_1",
            "nav_status": "failed",
            "nav_failure_reason": "controller recovery exhausted: no progress",
        },
        {"sim_s": 1290.0, "robot_id": "robot_1", "nav_status": "idle"},
    ]
    (tmp_path / "robot_states.jsonl").write_text(
        "".join(json.dumps(state) + "\n" for state in states)
    )
    home = score.score_home(tmp_path, home_recording())
    assert (home["command_s"], home["duration_s"], home["reached"]) == (130.0, 130.0, 2)
    ground, short, drone = (
        home["robots"][r] for r in ("robot_0", "robot_1", "robot_5")
    )
    # robot_0 is within 1 m of home 99 s after the command, and stays
    assert ground["reached"] and ground["time_s"] == pytest.approx(99.0, abs=0.3)
    assert ground["driven_m"] == pytest.approx(100.0, abs=0.5)
    assert ground["straight_m"] == pytest.approx(100.0, abs=0.2)
    assert ground["trail_m"] == pytest.approx(100.0, abs=1.5)
    assert ground["failure"] is None and ground["yields"] is None
    assert not short["reached"] and short["time_s"] is None
    assert short["end_distance_m"] == pytest.approx(30.0, abs=0.2)
    assert short["failure"] == (
        "controller recovery exhausted: no progress (nav_status failed)"
    )
    # the drone is over its pad at 170 s and on it at 180 s
    assert drone["kind"] == "drone" and drone["reached"]
    assert drone["time_s"] == pytest.approx(50.0, abs=0.3)
    hovering = score.score_home(tmp_path, home_recording(drone_lands=False))
    assert not hovering["robots"]["robot_5"]["reached"]
    assert hovering["robots"]["robot_5"]["failure"] == "no state recorded"
    assert score.score_home(tmp_path / "none", home_recording()) is None


def corridor_floor():
    """A 100 m x 5 m corridor along x at LANE_Y on the scorer's raster."""
    floor = np.zeros((score.NY, score.NX), bool)
    i0, j0 = score.cell_of(20.0, LANE_Y - 2.5)
    floor[j0 : j0 + 10, i0 : i0 + 200] = True
    return floor


def test_a_fleet_run_is_scored_over_its_exploration_window(tmp_path):
    t0 = 500.0
    tracks = {
        # leads down the corridor for 60 s, then stands
        "robot_0": fleet_track([(60, 1.0, 0), (90, 0, 0)], (22.0, LANE_Y)),
        # leaves 60 s later over the same ground and stops 2 m behind it
        "robot_1": fleet_track([(60, 0, 0), (58, 1.0, 0), (32, 0, 0)], (22.0, LANE_Y)),
        # the drone crosses the far end of the corridor from the air
        "robot_5": fleet_track([(150, 0.2, 0)], (88.0, LANE_Y), z=1.5),
    }
    (tmp_path / "recorder").mkdir()
    with (tmp_path / "recorder" / "trajectory.csv").open("w") as stream:
        stream.write("sim_s,robot,x,y,z,yaw,wall_s,roll,pitch\n")
        for robot, rows in tracks.items():
            for t, x, y, z, yaw, roll, pitch in rows:
                stream.write(
                    f"{t0 + t},{robot},{x},{y},{z},{yaw},{t0 + t},{roll},{pitch}\n"
                )
    (tmp_path / "start.json").write_text(
        json.dumps({"sim_s": t0, "drones": ["robot_5"]})
    )
    # the exploration ends at 120 s: the 30 s after it are not scored
    (tmp_path / "end.json").write_text(json.dumps({"sim_s": t0 + 120.0}))
    floor = corridor_floor()
    result = score.score_run(tmp_path, floor, 10.0)
    robots = result["robots"]
    assert result["duration_s"] == pytest.approx(120.0, abs=0.2)
    assert result["drones"] == ["robot_5"] and result["home"] is None
    assert robots["robot_5"]["kind"] == "drone" and robots["robot_5"]["tips"] is None
    # contributions add up to the union; the drone adds floor the ground missed
    firsts = sum(row["first_seen_pct"] for row in robots.values())
    assert firsts == pytest.approx(result["coverage_pct"], abs=0.02)
    assert result["ground_coverage_pct"] < result["coverage_pct"]
    assert result["coverage_by_minute_pct"][-1] == result["coverage_pct"]
    assert len(result["coverage_by_minute_pct"]) == 3
    # robot_1 saw nothing first: what both saw from the shared start is a tie,
    # the rest robot_0 had seen; and it drove robot_0's path again
    assert robots["robot_0"]["already_seen_pct"] < 20
    assert robots["robot_1"]["first_seen_pct"] == 0.0
    assert robots["robot_1"]["already_seen_pct"] > 75
    assert result["redriven_m"]["robot_1"]["robot_0"] == pytest.approx(58.0, abs=1.5)
    assert result["redriven_m"]["robot_0"]["robot_1"] == 0.0
    # robot_0 stalls from 60 s; robot_1 waits 60 s, then ends blocked behind it
    assert robots["robot_0"]["stall_s"] == pytest.approx(60.5, abs=1.0)
    assert robots["robot_0"]["stalls"][0]["x"] == pytest.approx(81.5, abs=0.2)
    assert robots["robot_1"]["stalls"][0]["start_s"] == 0.0
    assert robots["robot_1"]["blocked_s"] == pytest.approx(2.0, abs=1.0)
    assert robots["robot_1"]["blocked_by_s"] == {
        "robot_0": robots["robot_1"]["blocked_s"]
    }
    assert robots["robot_0"]["blocked_s"] == pytest.approx(2.0, abs=1.0)
    assert robots["robot_0"]["yields"] is None  # no adapter log in this run
    text = score.format_run(result)
    assert "ground robots alone" in text and "target 50 %" in text
    assert "stall robot_0" in text and "drones: robot_5" in text
    # --minutes narrows the window further
    minute = score.score_run(tmp_path, floor, 10.0, minutes=1)
    assert minute["duration_s"] == pytest.approx(60.0, abs=0.2)
    assert minute["coverage_pct"] < result["coverage_pct"]


def test_home_reports_the_robots_belief_beside_the_ground_truth(tmp_path):
    """robot_0 is home by ground truth, 1.2 m from its odometry origin; its
    map places the home keyframe 0.5 m from the true start pose. Its trail
    home runs back to its first sample, 40 m of drive before the origin."""
    (tmp_path / "home.json").write_text(
        json.dumps({"command_sim_s": 1130.0, "end_sim_s": 1260.0, "ended": "all home"})
    )
    turned = np.array(
        [[0.0, -1.0, 0.0, 0.5], [1.0, 0.0, 0.0, 1.2], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
    )  # fmt: skip
    states = [
        {"sim_s": 1100.0, "robot_id": "robot_0", "nav_status": "cancelled"},
        {"sim_s": 1131.0, "robot_id": "robot_0", "nav_status": "active"},
        {"sim_s": 1140.0, "robot_id": "robot_0", "nav_status": "failed"},
        {"sim_s": 1142.0, "robot_id": "robot_0", "nav_status": "active"},
        {
            "sim_s": 1232.0,
            "robot_id": "robot_0",
            "nav_status": "succeeded",
            # the robot's frame is the world shifted by its start pose
            "navigation_transform": {"x": 0.0, "y": LANE_Y, "yaw": 0.0},
            "home_pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "pose": {"x": 0.0, "y": LANE_Y + 1.2, "yaw": 0.0},
            "live_mapping": {"home": {"T_navigation_home": turned.tolist()}},
        },
        {"sim_s": 1250.0, "robot_id": "robot_0", "nav_status": "succeeded"},
    ]
    states[-1] = {**states[-2], "sim_s": 1250.0}
    (tmp_path / "robot_states.jsonl").write_text(
        "".join(json.dumps(state) + "\n" for state in states)
    )
    recording = home_recording()
    approach = fleet_track([(40, 0.0, -1.0)], (0.0, LANE_Y + 40.0), t0=-40.0)[:-1]
    recording = recording._replace(approach={"robot_0": approach})
    row = score.score_home(tmp_path, recording)["robots"]["robot_0"]
    assert row["reached"] and row["end_distance_m"] == pytest.approx(0.0, abs=0.05)
    # its belief is its distance to the goal it was given, the home keyframe
    assert row["belief_end_m"] == pytest.approx(0.5)
    assert row["odometry_end_m"] == pytest.approx(1.2)
    assert row["keyframe_error_m"] == pytest.approx(0.5, abs=0.05)
    assert (row["reported"], row["reported_s"]) == ("succeeded", 102.0)
    assert row["trail_m"] == pytest.approx(140.0, abs=1.5)
    assert row["bound_s"] == pytest.approx(310.0, abs=3.0) and row["in_time"]
    assert row["path_ratio"] == pytest.approx(100.0 / 140.0, abs=0.03)
    # no belief without the fields
    assert score.belief({}, (0.0, 0.0, 0.0))["belief_end_m"] is None


def test_the_keyframe_error_of_a_turning_robot_is_read_at_its_states_time(tmp_path):
    """g15-cap1 robot_0 (2026-11-19): 88 m from home and turning when the
    phase ended, with its home keyframe 0.1 m from its odometry origin; its
    last state, a second older than the last track sample, was paired with
    that sample's heading and the keyframe read 22.95 m off. Here robot_1
    stands 30 m out with exact odometry and turns 0.3 rad/s to the end."""
    (tmp_path / "home.json").write_text(
        json.dumps({"command_sim_s": 1130.0, "end_sim_s": 1260.0, "ended": "timeout"})
    )
    recording = home_recording()
    track = recording.tracks["robot_1"]
    turning = track[:, 0] >= 255.0
    track[turning, 4] = 0.3 * (track[turning, 0] - 255.0)
    x, y, yaw = track[np.searchsorted(track[:, 0], 259.0), [1, 2, 4]]
    state = {
        "sim_s": 1259.0,
        "robot_id": "robot_1",
        "nav_status": "active",
        "navigation_transform": {"x": 0.0, "y": LANE_Y + 4, "yaw": 0.0},
        "home_pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "pose": {"x": float(x), "y": float(y), "yaw": float(yaw)},
        "live_mapping": {"home": {"T_navigation_home": np.eye(4).tolist()}},
    }
    (tmp_path / "robot_states.jsonl").write_text(json.dumps(state) + "\n")
    row = score.score_home(tmp_path, recording)["robots"]["robot_1"]
    assert row["end_distance_m"] == pytest.approx(30.0, abs=0.2)
    assert row["belief_end_m"] == pytest.approx(30.0, abs=0.2)
    assert row["keyframe_error_m"] == pytest.approx(0.0, abs=0.05)


def test_a_robot_parked_at_home_beside_another_is_not_blocked(tmp_path):
    """fleet6-integ4-r1 (2026-11-18): 153 to 192 blocked seconds per robot in
    the Home phase were 150 to 180 s parked in the hangar slots, 2 m apart,
    after the robots had arrived."""
    (tmp_path / "home.json").write_text(
        json.dumps({"command_sim_s": 1010.0, "end_sim_s": 1120.0, "ended": "timeout"})
    )
    # robot_0 drives 50 m home in 50 s and parks 60 s, 2 m from robot_1's slot;
    # on the way it stands 8 s, 2 m behind robot_2, which then drives off.
    home = fleet_track(
        [(10, 0, 0), (20, -1.0, 0), (8, 0, 0), (30, -1.0, 0), (60, 0, 0)],
        (50.0, LANE_Y),
    )
    parked = fleet_track([(128, 0, 0)], (0.0, LANE_Y + 2))
    ahead = fleet_track([(38, 0, 0), (90, 1.0, 0)], (28.0, LANE_Y))
    tracks = {"robot_0": home, "robot_1": parked, "robot_2": ahead}
    start = {
        "robot_0": (0.0, LANE_Y, 0.2),
        "robot_1": (0.0, LANE_Y + 2, 0.2),
        "robot_2": (28.0, LANE_Y, 0.2),
    }
    recording = score.Recording(
        tracks, "recorder/trajectory.csv", "sim", "test", [], start, 1000.0, 10.0, []
    )
    states = [
        {"sim_s": 1011.0, "robot_id": "robot_0", "nav_status": "active"},
        {"sim_s": 1068.0, "robot_id": "robot_0", "nav_status": "succeeded"},
        {"sim_s": 1119.0, "robot_id": "robot_0", "nav_status": "succeeded"},
    ]
    (tmp_path / "robot_states.jsonl").write_text(
        "".join(json.dumps(state) + "\n" for state in states)
    )
    row = score.score_home(tmp_path, recording)["robots"]["robot_0"]
    assert row["reached"] and row["reported_s"] == 58.0
    assert row["blocked_s"] == pytest.approx(8.0, abs=1.5)
    assert row["blocked_by_s"] == {"robot_2": pytest.approx(8.0, abs=1.5)}
