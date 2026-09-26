"""Pure parts of the scripted drone flight check."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
import drone_flight_check as check  # noqa: E402


def test_arm_retries_stop_at_ack_and_never_undo_a_later_disarm():
    guard = check.FlightArmGuard()
    guard.begin(10.0)
    guard.feedback(False)  # not armed yet; discovery may have lost the first arm
    assert guard.command(10.1) is True
    guard.feedback(True)
    assert guard.command(10.2) is None
    guard.feedback(False)
    with pytest.raises(check.FlightCheckAborted, match="unexpectedly disarmed"):
        guard.command(10.3)
    # A subsequent state update cannot erase the abort.
    guard.feedback(True)
    with pytest.raises(check.FlightCheckAborted):
        guard.command(10.4)


def test_arm_acquisition_has_a_deadline():
    guard = check.FlightArmGuard()
    assert guard.command(0.0) is None
    guard.begin(10.0)
    with pytest.raises(check.FlightCheckAborted, match="arming timed out"):
        guard.command(20.0)


def test_arm_timeout_disarms_once_before_aborting():
    commands = []
    guard = check.FlightArmGuard(disarm_on_timeout=lambda: commands.append(False))
    guard.begin(10.0)
    assert guard.command(19.0) is True
    assert commands == []
    for now in (20.0, 21.0):
        with pytest.raises(check.FlightCheckAborted, match="arming timed out"):
            guard.command(now)
        assert commands == [False]


def test_timeout_waits_for_disarm_delivery_before_raising():
    events = []
    guard = check.FlightArmGuard(
        disarm_on_timeout=lambda: events.append("disarm"),
        wait_for_disarm=lambda: events.append("wait"),
    )
    guard.begin(0.0)
    with pytest.raises(check.FlightCheckAborted):
        guard.command(10.0)
    assert events == ["disarm", "wait"]
    with pytest.raises(check.FlightCheckAborted):
        guard.command(11.0)
    assert events == ["disarm", "wait"]


def test_planned_disarm_remains_disarmed():
    guard = check.FlightArmGuard()
    guard.begin(0.0)
    guard.feedback(True)
    guard.disarm()
    guard.feedback(False)
    assert guard.command(30.0) is False


def test_line_command_moves_at_speed_then_stops_at_the_end():
    x, y, vx, vy, done = check.line_command((2.0, 0.0), 5.0, 20.0, 1.0)
    assert (x, y, vx, vy, done) == (7.0, 0.0, 5.0, 0.0, False)
    x, y, vx, vy, done = check.line_command((2.0, 0.0), 5.0, 20.0, 9.0)
    assert (x, vx, done) == (22.0, 0.0, True)


def test_tracking_summary():
    summary = check.tracking_summary([0.1] * 95 + [1.0] * 5)
    assert summary["mean_m"] == pytest.approx(0.145)
    assert summary["p95_m"] == pytest.approx(0.1, abs=0.05)
    assert summary["max_m"] == 1.0
    assert math.isnan(check.tracking_summary([])["mean_m"])


def test_rates_are_per_simulated_second():
    assert check.rate_hz(100, 10.0) == 10.0
    assert check.rate_hz(5, 0.0) == 0.0


def test_a_drone_held_at_the_wall_is_stalled():
    """ARGoS's contact flag misses a drone resting against a wall (Jolt holds
    it at zero separation), so a stall at the wall counts as the hit: the
    setpoint is beyond the wall, and only the wall can stop the drone there."""
    approach = [(t * 0.1, 4.0 + t * 0.1) for t in range(12)]  # 1 m/s to 5.1
    resting = [(1.2 + t * 0.1, 5.24 + 0.001 * (t % 2)) for t in range(15)]
    assert check.stalled_at_wall(approach + resting)
    # Still moving, or stopped short of the wall: not a stall.
    assert not check.stalled_at_wall(approach)
    assert not check.stalled_at_wall([(t * 0.1, 3.0) for t in range(30)])
    # Held for less than the hold time.
    assert not check.stalled_at_wall(resting[:5])
    # Repeated stamps (no new simulated time) add nothing.
    assert not check.stalled_at_wall([(1.0, 5.24)] * 30)


def test_missing_ego_inputs():
    wanted = ["/robot_0/scan/points_odom", "/robot_0/scan/origin_odom", "/robot_0/odom"]
    assert check.missing_ego_inputs("robot_0", wanted + ["/robot_0/ego/x"]) == []
    assert check.missing_ego_inputs("robot_0", ["/robot_0/odom"]) == [
        "/robot_0/scan/points_odom",
        "/robot_0/scan/origin_odom",
    ]
    assert check.missing_ego_inputs("robot_0", None) == wanted


def good_report():
    return {
        "takeoff_reached": True,
        "hover": {"drift_m": 0.05, "z_std_m": 0.01},
        "speeds": {"3.0": {"ego_engaged": True}, "5.0": {"ego_engaged": True}},
        "wall": {"collided": True, "max_world_y": 5.3},
        "landed": {"disarmed": True, "height_m": 0.01},
        "rates_hz": {"odom": 10.0, "imu": 10.0, "lidar": 10.0, "camera": 5.0},
        "ego_inputs": {"missing": []},
    }


def test_a_good_flight_has_no_failures():
    assert check.check_failures(good_report()) == []


@pytest.mark.parametrize(
    "path, value, words",
    [
        (("takeoff_reached",), False, "take-off"),
        (("hover", "drift_m"), 0.5, "hover"),
        (("speeds", "5.0", "ego_engaged"), False, "5.0 m/s"),
        (("wall", "collided"), False, "collision"),
        (("wall", "max_world_y"), 6.0, "wall"),
        (("wall", "max_world_y"), 4.0, "short of the wall"),
        (("landed", "disarmed"), False, "land"),
        (("rates_hz", "lidar"), 4.0, "lidar"),
        (("ego_inputs", "missing"), ["/robot_0/odom"], "EGO"),
    ],
)
def test_each_failure_is_named(path, value, words):
    report = good_report()
    target = report
    for key in path[:-1]:
        target = target[key]
    target[path[-1]] = value
    assert any(words in failure for failure in check.check_failures(report))


def test_command_stats_for_a_steady_100_hz_stream():
    arrivals = [i * 0.01 + 0.003 for i in range(500)]
    stamps = [i * 0.01 for i in range(500)]
    stats = check.command_stats(arrivals, stamps)
    assert stats["rate_hz"] == pytest.approx(100.0, rel=0.01)
    assert stats["gap_p99_s"] == pytest.approx(0.01)
    assert stats["age_p99_s"] == pytest.approx(0.003)


def good_ego():
    return {
        "legs_reached": 2,
        "legs": 2,
        "collided": False,
        "commands": {"rate_hz": 100.0, "gap_p99_s": 0.011, "age_p99_s": 0.004},
        "replan_rate_hz": 1.0,
    }


def test_a_healthy_ego_flight_has_no_failures():
    assert check.ego_failures(good_ego()) == []


def test_ego_failures_are_named():
    ego = good_ego()
    ego["legs_reached"] = 1
    ego["collided"] = True
    ego["commands"]["rate_hz"] = 40.0
    ego["replan_rate_hz"] = 0.0
    failures = " ".join(check.ego_failures(ego))
    for words in ("reached 1 of 2", "collision", "command rate", "replan"):
        assert words in failures


def test_an_ego_flight_report_without_lines_or_wall_has_no_failures():
    report = good_report()
    report["speeds"] = {}
    del report["wall"]
    assert check.check_failures(report) == []
