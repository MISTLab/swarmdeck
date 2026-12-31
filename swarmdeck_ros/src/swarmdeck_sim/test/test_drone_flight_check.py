"""Pure parts of the scripted drone flight check."""

import math
import os
import signal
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


def test_ego_command_mode_tells_whether_ego_hears_the_legacy_goals():
    """--ego publishes on goal and cancel; EGO launched for ordered commands
    subscribes only `command` and would ignore them (the check refuses)."""
    inputs = ["/robot_0/odom", "/robot_0/scan/points_odom"]
    legacy = inputs + ["/robot_0/ego/goal", "/robot_0/ego/cancel"]
    assert check.ego_command_mode("robot_0", legacy) == "legacy"
    assert check.ego_command_mode("robot_0", inputs + ["/robot_0/ego/command"]) == (
        "ordered"
    )
    assert check.ego_command_mode("robot_0", inputs + ["/robot_0/ego/goal"]) is None
    assert check.ego_command_mode("robot_0", None) is None
    # Another drone's topics say nothing about this one.
    assert check.ego_command_mode("robot_0", ["/robot_1/ego/command"]) is None


def test_the_flight_check_scenario_keeps_ego_on_the_legacy_topics():
    """configs/1drone_subt.yaml is the --ego check's scenario."""
    import yaml

    repo = Path(__file__).resolve().parents[4]
    config = yaml.safe_load((repo / "configs/1drone_subt.yaml").read_text())
    assert config["fleet"]["drone"]["ego_commands"] == "legacy"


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


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def advance(self, seconds):
        self.t += seconds


class EgoRecorder:
    """Fake EGO-phase actions that record their order. `faults` maps an
    action name to the exceptions its successive calls raise."""

    STAGES = ("cancel", "adapter hold", "land", "disarm")

    def __init__(self, outcomes=("reached", "reached"), faults=None, touchdown=True):
        self.outcomes = list(outcomes)
        self.faults = {name: list(raised) for name, raised in (faults or {}).items()}
        self.touchdown = touchdown
        self.clock = FakeClock()
        self.calls = []
        self.logged = []
        self.deadline = None
        self.disarmed_at = None
        self.pause = self.clock.advance
        self.sleep = self.clock.advance
        self.log = self.logged.append
        self.landing_takes_s = 0.5
        self.deadlines = []

    def act(self, name):
        self.calls.append(name)
        if self.faults.get(name):
            raise self.faults[name].pop(0)

    def activate(self):
        self.act("activate")

    def fly_leg(self, goal):
        self.calls.append(("goal", goal))
        outcome = self.outcomes.pop(0)
        if isinstance(outcome, BaseException):
            raise outcome
        return outcome

    def summarize(self, reached):
        self.act("summarize")
        return {"legs_reached": reached}

    def hand_over(self):
        self.act("hand over")

    def land_until(self, deadline):
        self.deadline = deadline
        self.deadlines.append(deadline)
        self.clock.advance(self.landing_takes_s)
        self.act("land")
        if self.touchdown:
            return True
        self.clock.t = max(self.clock.t, deadline)
        return False

    def disarm(self):
        self.disarmed_at = self.clock()
        self.act("disarm")

    def recover(self):
        return check.recover_from_ego(
            cancel=lambda: self.act("cancel"),
            adapter_hold=lambda: self.act("adapter hold"),
            land_until=self.land_until,
            disarm=self.disarm,
            clock=self.clock,
            pause=lambda seconds: self.pause(seconds),
            log=lambda message: self.log(message),
            sleep=lambda seconds: self.sleep(seconds),
        )

    def run(self, legs=None):
        try:
            return check.fly_ego_phase(
                legs or LEGS,
                activate=self.activate,
                fly_leg=self.fly_leg,
                summarize=self.summarize,
                hand_over=self.hand_over,
                recover=self.recover,
            )
        except KeyboardInterrupt:
            pytest.fail(f"KeyboardInterrupt escaped the EGO phase after {self.calls}")

    def stages(self):
        """The recovery stages, in order, each once."""
        seen = [call for call in self.calls if call in self.STAGES]
        return [stage for i, stage in enumerate(seen) if stage not in seen[:i]]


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
    summary, got_failure, recovery = ego.run()
    assert summary == {"legs_reached": reached}
    assert got_failure == failure
    assert recovery["touchdown"] is True and recovery["errors"] == []
    goals = [call for call in ego.calls if isinstance(call, tuple)]
    assert goals == [("goal", leg) for leg in LEGS[: len(outcomes)]]
    assert "hand over" not in ego.calls
    assert ego.stages() == list(EgoRecorder.STAGES)
    assert ego.calls.index("cancel") > ego.calls.index(goals[-1])


def test_a_successful_ego_flight_hands_over_and_runs_no_failure_path():
    ego = EgoRecorder()
    assert ego.run() == ({"legs_reached": 2}, None, None)
    assert ego.calls == (
        ["activate"] + [("goal", leg) for leg in LEGS] + ["summarize", "hand over"]
    )


@pytest.mark.parametrize(
    "faults, failure",
    [
        ({"activate": [KeyboardInterrupt()]}, "interrupted during activation"),
        ({"summarize": [KeyboardInterrupt()]}, "interrupted while summarizing"),
        (
            {"hand over": [RuntimeError("relay")]},
            "interrupted during the hand-over: RuntimeError: relay",
        ),
    ],
)
def test_the_guard_covers_activation_and_the_hand_over_gap(faults, failure):
    ego = EgoRecorder(faults=faults)
    summary, got_failure, recovery = ego.run()
    assert got_failure.startswith(failure)
    assert ego.stages() == list(EgoRecorder.STAGES)
    assert recovery["touchdown"] is True
    # The summary is rebuilt once the drone is down.
    assert ego.calls[-1] == "summarize" and summary is not None


@pytest.mark.parametrize(
    "stage, raised",
    [
        ("cancel", KeyboardInterrupt()),
        ("cancel", RuntimeError("no publisher")),
        ("adapter hold", KeyboardInterrupt()),
        ("adapter hold", RuntimeError("stale odometry")),
        ("land", KeyboardInterrupt()),
        ("land", RuntimeError("setpoint")),
    ],
)
def test_every_recovery_stage_runs_after_an_earlier_one_raises(stage, raised):
    ego = EgoRecorder(["timeout"], faults={stage: [raised]})
    _, failure, recovery = ego.run()
    assert failure == "timeout on leg 1"
    assert ego.stages() == list(EgoRecorder.STAGES)
    assert recovery["errors"] == [
        f"{stage if stage != 'land' else 'landing'}: "
        f"{check.describe_exception(raised)}"
    ]
    assert ego.logged and recovery["touchdown"] is True  # a raised landing is retried
    failures = " ".join(check.ego_failures(dict(good_ego(), recovery=recovery)))
    assert "EGO recovery error" in failures


def test_a_landing_that_keeps_raising_disarms_only_at_its_deadline():
    ego = EgoRecorder(["timeout"], faults={"land": [RuntimeError("down")] * 10_000})
    _, _, recovery = ego.run()
    assert recovery["touchdown"] is False and recovery["landing_timed_out"]
    assert ego.disarmed_at >= ego.deadline
    assert ego.calls[-2:] == ["disarm", "summarize"]


def test_a_landing_timeout_still_disarms_last_and_is_a_failure():
    ego = EgoRecorder(["timeout"], touchdown=False)
    _, failure, recovery = ego.run()
    assert recovery["touchdown"] is False
    assert ego.disarmed_at >= ego.deadline
    assert ego.stages() == list(EgoRecorder.STAGES)
    report = dict(good_ego(), legs_reached=0, failure=failure, recovery=recovery)
    failures = " ".join(check.ego_failures(report))
    for words in ("reached 0 of 2", "EGO flight stopped: timeout on leg 1", "landing"):
        assert words in failures


def raising(exc):
    def action(*_args):
        raise exc

    return action


@pytest.mark.parametrize("raised", [RuntimeError("executor"), KeyboardInterrupt()])
def test_a_throwing_retry_pause_still_lands_until_the_deadline_then_disarms(raised):
    ego = EgoRecorder(["timeout"], faults={"land": [RuntimeError("down")] * 10_000})
    ego.pause = raising(raised)
    _, _, recovery = ego.run()
    assert ego.stages() == list(EgoRecorder.STAGES)
    assert recovery["touchdown"] is False and ego.disarmed_at >= ego.deadline
    pause_error = f"retry pause: {check.describe_exception(raised)}"
    assert any(error.startswith(pause_error) for error in recovery["errors"])
    # Repeats are counted, not listed: one entry per distinct error.
    assert len(recovery["errors"]) == 2


def test_a_throwing_retry_pause_still_retries_the_landing_to_touchdown():
    ego = EgoRecorder(["timeout"], faults={"land": [RuntimeError("down")] * 3})
    ego.pause = raising(RuntimeError("executor"))
    _, _, recovery = ego.run()
    assert recovery["touchdown"] is True
    assert ego.calls.count("land") == 4
    last_landing = max(i for i, call in enumerate(ego.calls) if call == "land")
    assert ego.calls.index("disarm") > last_landing
    assert ego.disarmed_at < ego.deadline


def test_immediate_landing_and_pause_failures_are_paced_by_a_plain_sleep():
    # Neither the landing nor the pause advances time: only the fallback
    # sleep does, so the retries are paced at LANDING_STEP_S.
    ego = EgoRecorder(["timeout"], faults={"land": [RuntimeError("down")] * 100_000})
    ego.landing_takes_s = 0.0
    ego.pause = raising(RuntimeError("executor"))
    _, _, recovery = ego.run()
    attempts = ego.calls.count("land")
    expected = check.LANDING_TIMEOUT_S / check.LANDING_STEP_S
    assert expected <= attempts <= expected + 2
    assert set(ego.deadlines) == {ego.deadline}
    assert recovery["touchdown"] is False and ego.disarmed_at >= ego.deadline
    assert ego.stages() == list(EgoRecorder.STAGES)


def test_when_even_the_fallback_sleep_raises_the_retries_stop_for_the_disarm():
    ego = EgoRecorder(["timeout"], faults={"land": [RuntimeError("down")] * 100_000})
    ego.landing_takes_s = 0.0
    ego.pause = raising(RuntimeError("executor"))
    ego.sleep = raising(RuntimeError("no sleep"))
    _, _, recovery = ego.run()
    assert ego.calls.count("land") == 1
    assert ego.stages() == list(EgoRecorder.STAGES)
    assert recovery["touchdown"] is False and recovery["landing_timed_out"]
    assert "retry wait: RuntimeError: no sleep" in recovery["errors"]


@pytest.mark.parametrize("touchdown", [True, False])
def test_a_throwing_logger_never_stops_the_recovery(touchdown):
    ego = EgoRecorder(
        ["timeout"],
        faults={
            "cancel": [RuntimeError("no publisher")],
            "land": [KeyboardInterrupt()],
        },
        touchdown=touchdown,
    )
    ego.log = raising(RuntimeError("stderr closed"))
    _, _, recovery = ego.run()
    assert ego.stages() == list(EgoRecorder.STAGES)
    assert recovery["touchdown"] is touchdown
    assert recovery["errors"] == [
        "cancel: RuntimeError: no publisher",
        "landing: KeyboardInterrupt",
    ]
    if touchdown:
        assert ego.disarmed_at < ego.deadline
    else:
        assert ego.disarmed_at >= ego.deadline


def test_ctrl_c_during_the_recovery_is_deferred_until_it_ends():
    previous = signal.getsignal(signal.SIGINT)
    ego = EgoRecorder(["timeout"])
    hold = ego.act

    def act(name):
        if name == "adapter hold":
            os.kill(os.getpid(), signal.SIGINT)
        hold(name)

    ego.act = act
    _, _, recovery = ego.run()
    assert ego.stages() == list(EgoRecorder.STAGES)
    assert recovery["deferred_interrupts"] == 1 and recovery["errors"] == []
    assert signal.getsignal(signal.SIGINT) is previous
    failures = " ".join(check.ego_failures(dict(good_ego(), recovery=recovery)))
    assert "interrupted during the EGO recovery" in failures


def test_other_base_exceptions_run_the_failure_path_then_propagate():
    ego = EgoRecorder([SystemExit(3)])
    with pytest.raises(SystemExit):
        ego.run()
    assert ego.stages() == list(EgoRecorder.STAGES)


def samples(heights, dt=0.1, start=0.0, stamped=True):
    """Odometry samples, (receipt, stamp or None, z), one per `dt`."""
    return [
        (start + i * dt, (start + i * dt) if stamped else None, z)
        for i, z in enumerate(heights)
    ]


RESTING = samples([0.02] * 11)  # 10 Hz for 1 s, 0.02 m above the start height


@pytest.mark.parametrize("stamped", [True, False])
def test_touchdown_is_a_fresh_resting_history_below_the_setpoint(stamped):
    history = samples([0.02] * 11, stamped=stamped)
    assert check.touchdown_confirmed(history, 1.05, setpoint_z=-0.48, z0=0.0)


@pytest.mark.parametrize(
    "history, now, setpoint_z",
    [
        (RESTING, 1.0 + check.TOUCHDOWN_FRESH_S + 0.01, -0.48),  # stale
        (samples([0.3 - 0.03 * i for i in range(11)]), 1.0, -0.5),  # descending
        (samples([0.8] * 11), 1.0, 0.3),  # too high: hovering or on an obstacle
        (RESTING, 1.0, 0.0),  # at its setpoint: hovering
        (samples([0.02] * 10), 0.9, -0.48),  # not steady for long enough
        (samples([0.02] * 3, dt=0.5), 1.0, -0.48),  # too sparse
        # Enough samples, but a 0.45 s dropout inside the window.
        ([(t, t, 0.02) for t in (0.0, 0.05, 0.1, 0.15, 0.6, 0.8, 1.0)], 1.0, -0.48),
        (samples([0.02] * 5 + [math.nan] + [0.02] * 5), 1.0, -0.48),  # non-finite
        # One stale message repeated: a single distinct sample.
        ([(i * 0.1, 5.0, 0.02) for i in range(11)], 1.0, -0.48),
    ],
)
def test_no_touchdown_from_stale_moving_high_hovering_sparse_or_bad_odometry(
    history, now, setpoint_z
):
    assert not check.touchdown_confirmed(history, now, setpoint_z, z0=0.0)


def test_a_late_out_of_order_message_neither_confirms_nor_hides_touchdown():
    # A stale message stamped 0.0 arrives last; it is not the newest sample.
    late = RESTING + [(1.02, 0.0, 0.9)]
    assert check.touchdown_confirmed(late, 1.05, setpoint_z=-0.48, z0=0.0)


def test_a_duplicate_arrival_does_not_refresh_a_stale_history():
    # The reviewer's case: a 10 Hz resting history, its last sample received
    # at 1.0 s, then at 2.0 s a duplicate of an old stamp.
    history = [(i / 10, 10 + i / 10, 0.2) for i in range(11)]
    assert check.touchdown_confirmed(history, 1.0, setpoint_z=-0.2, z0=0.0)
    duplicate = history + [(2.0, 11.0, 0.2)]
    assert not check.touchdown_confirmed(duplicate, 2.0, setpoint_z=-0.2, z0=0.0)


def test_an_out_of_order_arrival_does_not_refresh_a_stale_history():
    history = [(i / 10, 10 + i / 10, 0.2) for i in range(11)]
    late = history + [(2.0, 10.5, 0.2)]
    assert not check.touchdown_confirmed(late, 2.0, setpoint_z=-0.2, z0=0.0)


class FakeDescent:
    """A drone that follows the landing setpoint at up to 1 m/s onto a floor
    at z = 0 and publishes odometry every step while `z > dropout_z`."""

    def __init__(self, z=1.2, dropout_z=-1.0):
        self.clock = FakeClock()
        self.z = z
        self.dropout_z = dropout_z
        self.target = z
        self.odometry = []

    def publish_height(self, target):
        self.target = target

    def spin(self, seconds):
        self.clock.advance(seconds)
        step = max(-seconds, min(seconds, self.target - self.z))
        self.z = max(0.0, self.z + step)
        if self.z > self.dropout_z:
            self.odometry.append((self.clock(), self.clock(), self.z))

    def land(self):
        deadline = self.clock() + check.LANDING_TIMEOUT_S
        landed = check.land_in_place(
            self.z,
            0.0,
            deadline,
            self.clock,
            lambda: list(self.odometry),
            self.publish_height,
            self.spin,
        )
        return landed, self.clock(), deadline


def test_landing_confirms_touchdown_from_fresh_odometry():
    landed, at, deadline = FakeDescent().land()
    assert landed and at < 10.0


def test_odometry_dropping_out_during_the_descent_is_never_a_touchdown():
    # Odometry stops at z = 0.2: the cached height is steady and the setpoint
    # well below it, yet only the timeout ends the landing.
    descent = FakeDescent(dropout_z=0.2)
    landed, at, deadline = descent.land()
    assert not landed and at >= deadline
    assert descent.odometry[-1][2] == pytest.approx(0.2, abs=0.06)
