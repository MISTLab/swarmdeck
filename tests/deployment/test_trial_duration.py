import csv
import pytest
from tools.trial_duration import (
    exploration_duration,
    map_command_times,
    robot_active_durations,
)


def test_native_command_wall_times_use_simulator_clock_not_wall_duration(tmp_path):
    with (tmp_path / "trajectory.csv").open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["sim_s", "wall_s", "robot", "x", "y", "z", "yaw"])
        for wall in range(1001):
            writer.writerow([wall * 0.5, wall, "robot_0", 0, 0, 0, 0])
    commands = map_command_times(
        [
            dict(wall_s=100, sim_s=-999, command=dict(type="start_explore")),
            dict(wall_s=1000, command=dict(type="stop_explore")),
        ],
        tmp_path,
    )
    interval = exploration_duration(dict(commands=commands))
    assert interval == dict(start_sim_s=50, stop_sim_s=500, duration_s=450)


def test_missing_clock_or_repeated_exploration_boundary_fails_closed(tmp_path):
    with pytest.raises(ValueError):
        map_command_times(
            [dict(wall_s=1, command=dict(type="start_explore"))], tmp_path
        )
    assert (
        exploration_duration(
            dict(
                commands=[
                    dict(sim_s=0, command="start_explore"),
                    dict(sim_s=1, command="start_explore"),
                    dict(sim_s=901, command="stop_explore"),
                ]
            )
        )
        is None
    )


def test_report_robot_duration_without_inventing_equal_departure_times():
    score = dict(
        robots={
            "robot_0": dict(sessions={"s": dict(revisit_fraction=dict(active_s=895))}),
            "robot_4": dict(sessions={"s": dict(revisit_fraction=dict(active_s=900))}),
        }
    )
    assert robot_active_durations(score) == {
        "robot_0": {"s": 895},
        "robot_4": {"s": 900},
    }


def test_server_echoes_fanout_and_results_do_not_inflate_or_duplicate_interval():
    commands = [
        dict(sim_s=0, command="start_explore"),
        dict(sim_s=902, command="stop_explore"),
        dict(kind="operator_command", sim_s=1, type="start_explore"),
        dict(kind="operator_command", sim_s=903, type="stop_explore"),
        dict(
            kind="operator_command",
            sim_s=904,
            robot_id="robot_0",
            command="stop_explore",
        ),
        dict(kind="command_result", sim_s=905, command="stop_explore"),
    ]
    assert exploration_duration(dict(commands=commands))["duration_s"] == 901
    commands.append(dict(kind="operator_command", sim_s=100, type="start_explore"))
    assert exploration_duration(dict(commands=commands)) is None
