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


@pytest.mark.parametrize(
    "metric, boundary, beyond, words",
    [
        (("commands", "rate_hz"), 90.0, 89.99, "command rate"),
        (("commands", "gap_p99_s"), 0.03, 0.0301, "command gap p99"),
        (("commands", "age_p99_s"), 0.02, 0.0201, "command age p99"),
        (("replan_rate_hz",), 0.5, 0.49, "replan rate"),
    ],
)
def test_each_ego_threshold_fails_alone_beyond_its_exact_boundary(
    metric, boundary, beyond, words
):
    def with_value(value):
        ego = good_ego()
        target = ego
        for key in metric[:-1]:
            target = target[key]
        target[metric[-1]] = value
        return check.ego_failures(ego)

    assert with_value(boundary) == []
    for value in (beyond, math.nan):
        failures = with_value(value)
        assert len(failures) == 1 and words in failures[0], (value, failures)


def test_command_stats_without_commands_fail_every_command_gate():
    stats = check.command_stats([], [])
    assert stats["count"] == 0 and stats["rate_hz"] == 0.0
    assert math.isnan(stats["gap_p99_s"]) and math.isnan(stats["age_p99_s"])
    ego = dict(good_ego(), commands=stats)
    failures = " ".join(check.ego_failures(ego))
    for words in ("command rate", "command gap p99", "command age p99"):
        assert words in failures


def test_command_stats_for_a_single_command():
    stats = check.command_stats([10.004], [10.0])
    assert stats["count"] == 1 and stats["rate_hz"] == 0.0
    assert math.isnan(stats["gap_p99_s"])
    assert stats["age_p99_s"] == pytest.approx(0.004)


class EgoRecorder:
    """Fake EGO-phase actions that record their order."""

    def __init__(self, outcomes, touchdown=True):
        self.outcomes = list(outcomes)
        self.touchdown = touchdown
        self.calls = []

    def fly_leg(self, goal):
        self.calls.append(("goal", goal))
        outcome = self.outcomes.pop(0)
        if isinstance(outcome, BaseException):
            raise outcome
        return outcome

    def recover(self):
        return check.recover_from_ego(
            cancel=lambda: self.calls.append("cancel"),
            adapter_hold=lambda: self.calls.append("adapter hold"),
            land_in_place=self.land,
            disarm=lambda: self.calls.append("disarm"),
        )

    def land(self):
        self.calls.append("land")
        return self.touchdown


LEGS = [(26.0, 0.0), (2.0, 0.0)]


@pytest.mark.parametrize(
    "outcomes, reached, failure",
    [
        (["timeout"], 0, "timeout on leg 1"),
        (["reached", "collision"], 1, "collision on leg 2"),
        (
            ["reached", KeyboardInterrupt()],
            1,
            "interrupted on leg 2: KeyboardInterrupt",
        ),
        (
            [RuntimeError("bridge gone")],
            0,
            "interrupted on leg 1: RuntimeError: bridge gone",
        ),
    ],
)
def test_an_ego_failure_stops_the_goals_then_cancels_holds_lands_and_disarms(
    outcomes, reached, failure
):
    ego = EgoRecorder(outcomes)
    got_reached, got_failure, touchdown = check.fly_ego_legs(
        LEGS, ego.fly_leg, ego.recover
    )
    assert (got_reached, touchdown) == (reached, True)
    assert got_failure == failure
    goals = [("goal", leg) for leg in LEGS[: len(outcomes)]]
    assert ego.calls == goals + ["cancel", "adapter hold", "land", "disarm"]


def test_a_successful_ego_flight_runs_no_failure_path():
    ego = EgoRecorder(["reached", "reached"])
    assert check.fly_ego_legs(LEGS, ego.fly_leg, ego.recover) == (2, None, None)
    assert ego.calls == [("goal", leg) for leg in LEGS]


def test_other_base_exceptions_run_the_failure_path_then_propagate():
    ego = EgoRecorder([SystemExit(3)])
    with pytest.raises(SystemExit):
        check.fly_ego_legs(LEGS, ego.fly_leg, ego.recover)
    assert ego.calls[1:] == ["cancel", "adapter hold", "land", "disarm"]


def test_a_landing_timeout_still_disarms_last_and_is_a_failure():
    ego = EgoRecorder(["timeout"], touchdown=False)
    _, failure, touchdown = check.fly_ego_legs(LEGS, ego.fly_leg, ego.recover)
    assert touchdown is False
    assert ego.calls[-2:] == ["land", "disarm"]
    report = dict(
        good_ego(),
        legs_reached=0,
        failure=failure,
        recovery={"touchdown": False, "landing_timed_out": True},
    )
    failures = " ".join(check.ego_failures(report))
    for words in ("reached 0 of 2", "EGO flight stopped: timeout on leg 1", "landing"):
        assert words in failures


def track(heights, dt=0.05):
    return [(i * dt, z) for i, z in enumerate(heights)]


def test_touchdown_needs_a_resting_drone_near_the_ground_below_its_setpoint():
    resting = track([0.02] * 21)  # 1 s steady, 0.02 m above the start height
    assert check.resting_on_ground(resting, setpoint_z=-0.48, z0=0.0)
    # Still descending at 0.3 m/s.
    assert not check.resting_on_ground(
        track([0.3 - 0.015 * i for i in range(21)]), setpoint_z=-0.5, z0=0.0
    )
    # Steady but above TOUCHDOWN_HEIGHT_MAX_M: hovering or on an obstacle.
    assert not check.resting_on_ground(track([0.8] * 21), setpoint_z=0.3, z0=0.0)
    # Steady at its setpoint: hovering, not resting.
    assert not check.resting_on_ground(resting, setpoint_z=0.0, z0=0.0)
    # Not steady for long enough.
    assert not check.resting_on_ground(track([0.02] * 10), setpoint_z=-0.48, z0=0.0)
