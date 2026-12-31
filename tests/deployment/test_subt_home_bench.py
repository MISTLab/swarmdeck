"""Pure parts of the Return Home bench: the drive-in poses of a location and
the sim_trial command it runs. No simulator needed."""

import math

import pytest
import yaml

from tools import subt_home_bench as bench


def test_drive_poses_face_the_next_pose_and_the_last_keeps_its_heading():
    poses = bench.drive_poses([[0, 0], [10, 0], [10, 5], [0, 5]], 3)
    assert [p[:2] for p in poses] == [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)]
    assert [p[2] for p in poses] == pytest.approx([0.0, math.pi / 2, math.pi / 2])
    assert bench.drive_poses([[3, 4]], 1) == [(3.0, 4.0, 0.0)]
    with pytest.raises(ValueError):
        bench.drive_poses([[0, 0]], 2)
    assert bench.route_length((0, 0), poses) == pytest.approx(15.0)


def test_the_time_allowed_grows_with_the_route_within_sim_trials_limit():
    assert bench.allowed_s(0) == 120.0
    assert bench.allowed_s(100) == 420.0
    assert bench.allowed_s(1000) == 1200.0


def test_every_location_names_a_route_it_fits_and_a_scenario_that_exists():
    data = bench.bench()
    assert len(data["locations"]) >= 8
    for name, place in data["locations"].items():
        route = data["routes"][place["route"]]
        assert 1 <= place["poses"] <= len(route["poses"]), name
        scenario = bench.REPO / "configs" / f"{route['scenario']}.yaml"
        config = yaml.safe_load(scenario.read_text())
        assert config["fleet"]["robot_count"] == 1, name


def test_a_trial_drives_the_route_pose_by_pose_and_then_goes_home():
    command = bench.trial_command("stem", "home-stem", 0.1, None)
    assert command[0].endswith("tools/sim_slot.sh")
    assert command[1:4] == [bench.sys.executable, "-u", "tools/sim_trial.py"]
    assert command[command.index("--scenario") + 1] == (
        "configs/1robot_subt_home_bunker.yaml"
    )
    poses = [c for c in command if c.startswith("--drive-to=")]
    assert len(poses) == 10
    assert [float(v) for v in poses[0].split("=")[1].split(",")[:2]] == [-6.3, -0.4]
    # sim_trial's own parser reads them: a negative x is not an option
    from tools import sim_trial

    parsed = sim_trial.parser().parse_args(command[command.index("run") :])
    assert len(parsed.drive_to) == 10 and parsed.drive_to[0][:2] == (-6.3, -0.4)
    sim_trial.validate_timings(parsed)
    assert float(command[command.index("--home") + 1]) > 120.0
    assert command[-7:] == bench.spot.TRIAL_ARGS
    assert command[command.index("--archive-wait") + 1] == "0"
    replaced = bench.trial_command("stem", "x", 0.1, ["--render", "dri"])
    assert replaced[-2:] == ["--render", "dri"]


def test_the_three_robot_home_scenario_stands_in_the_fleets_first_slots():
    """configs/3robot_subt_home.yaml: the same platforms, slots and departure
    as the first three robots of the fleet scenario."""
    three = yaml.safe_load((bench.REPO / "configs/3robot_subt_home.yaml").read_text())
    fleet = yaml.safe_load((bench.REPO / "configs/6robot_subt_drone.yaml").read_text())
    assert three["world"] == fleet["world"] == "subt_finals"
    assert three["fleet"]["robot_count"] == 3
    assert three["fleet"]["odometry"] == "drift"
    assert three["fleet"]["departure"] == fleet["fleet"]["departure"]
    assert three["fleet"]["robot_types"] == {"robot_2": "scout_mini"}
    for robot, pose in three["map"]["start_poses"].items():
        assert pose == fleet["map"]["start_poses"][robot]
