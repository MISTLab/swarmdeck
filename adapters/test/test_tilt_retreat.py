"""The automatic tilt retreat: back a tilted ground robot out along its track.

Operator decision (2026-09-27): "Back out automatically." diag-gate: a Scout
tilted to 27° on the SubT gate rubble, its forward way blocked by its own
no-go zone and a straight reverse refused by MGG's cross-slope check, waited
600 s for the zone to expire and retripped at once. These tests cover the
ROS-free retreat (breadcrumbs, motion, stop conditions, the per-spot cap) and
its simulation bridge and exploration wiring.
"""

from __future__ import annotations

import math
from types import SimpleNamespace as NS

import pytest

from adapters.tilt_retreat import (
    CRUMB_SPACING_M,
    MAX_CURVATURE,
    RETREAT_PATH_M,
    RETREAT_SPEED_M_S,
    STALE_SAMPLE_S,
    MAX_TRACK_ERROR_M,
    TRACK_LENGTH_M,
    PoseSample,
    RetreatCommand,
    RetreatEnd,
    TiltRetreat,
    is_ground_platform,
    is_recoverable_tilt_limit,
)

LIMIT = math.radians(25.0)
TERMINAL = math.radians(30.0)


def deg(value):
    return math.radians(value)


def record(retreat, x, y, tilt, limit=LIMIT, yaw=0.0, at=0.0):
    """One odometry sample, as the bridge takes it from a TF message."""
    retreat.record(PoseSample(x, y, yaw, tilt, at), limit)


def straight_track(retreat, length=3.0, step=0.05):
    """Drive level along +x from 0 to ``length``, sampled every ``step``."""
    for i in range(int(round(length / step)) + 1):
        record(retreat, i * step, 0.0, deg(2.0))


def begin(retreat, now=0.0, x=3.05, y=0.0, yaw=0.0, tilt_deg=27.0, generation=7):
    return retreat.begin(
        now,
        PoseSample(x, y, yaw, deg(tilt_deg), now),
        generation,
        limit=LIMIT,
        terminal=TERMINAL,
    )


class Robot:
    """A unicycle that follows the retreat's commands exactly."""

    def __init__(self, x=3.05, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw
        self.travelled = 0.0

    def apply(self, command, dt, gain=1.0, turn_gain=1.0):
        self.yaw += command.angular * dt * gain * turn_gain
        step = command.linear * dt * gain
        self.x += step * math.cos(self.yaw)
        self.y += step * math.sin(self.yaw)
        self.travelled += abs(step)


def run(
    retreat,
    robot,
    tilt_of,
    *,
    dt=0.2,
    start=0.0,
    seconds=30.0,
    gain=1.0,
    turn_gain=1.0,
    poses=None,
    **kw,
):
    """Tick until the retreat ends; return (commands, end).

    ``turn_gain`` below 1 models steering that slips (the body turns less
    than commanded); ``poses``, a list, collects every pose driven through.
    """
    commands = []
    now = start
    while now <= start + seconds:
        now += dt
        sample = PoseSample(robot.x, robot.y, robot.yaw, deg(tilt_of(robot)), now)
        step = retreat.tick(now, sample, **kw)
        if isinstance(step, RetreatEnd):
            return commands, step
        assert isinstance(step, RetreatCommand)
        commands.append(step)
        for _ in range(10):  # the body moves continuously between ticks
            robot.apply(step, dt / 10, gain, turn_gain)
            if poses is not None:
                poses.append((robot.x, robot.y))
    raise AssertionError("the retreat never ended")


# ------------------------------------------------------------- breadcrumbs


def test_crumbs_are_at_least_a_tenth_of_a_metre_apart():
    retreat = TiltRetreat()
    for i in range(101):
        record(retreat, i * 0.01, 0.0, deg(3.0), LIMIT)
    crumbs = retreat.track()
    # 1 m in 1 cm samples: a crumb per 0.1 m, less floating-point shortfall.
    assert 10 <= len(crumbs) <= 11
    assert all(
        math.dist(a, b) >= CRUMB_SPACING_M - 1e-9 for a, b in zip(crumbs, crumbs[1:])
    )


def test_crumbs_keep_only_the_last_five_metres():
    retreat = TiltRetreat()
    straight_track(retreat, length=12.0)
    crumbs = retreat.track()
    length = sum(math.dist(a, b) for a, b in zip(crumbs, crumbs[1:]))
    assert TRACK_LENGTH_M - CRUMB_SPACING_M <= length <= TRACK_LENGTH_M + 1e-9
    assert crumbs[-1] == pytest.approx((12.0, 0.0))


def test_no_crumb_is_recorded_at_or_above_the_tilt_limit():
    retreat = TiltRetreat()
    straight_track(retreat, length=1.0)
    before = retreat.track()
    for i in range(1, 6):
        record(retreat, 1.0 + 0.1 * i, 0.0, deg(25.0 + i), LIMIT)
    record(retreat, 1.6, 0.0, math.nan, LIMIT)
    assert retreat.track() == before


def test_a_teleport_restarts_the_track():
    retreat = TiltRetreat()
    straight_track(retreat, length=2.0)
    record(retreat, 10.0, 5.0, deg(1.0), LIMIT)
    assert retreat.track() == [(10.0, 5.0)]


def test_a_tilted_stretch_breaks_the_track_where_it_leaves_a_gap():
    """Level crumbs are never joined across ground driven while over the limit."""
    retreat = TiltRetreat()
    straight_track(retreat, length=2.0)
    for i in range(1, 10):
        record(retreat, 2.0 + 0.1 * i, 0.0, deg(27.0), LIMIT)
    record(retreat, 3.0, 0.0, deg(5.0), LIMIT)
    assert retreat.track() == [(3.0, 0.0)]


def test_reset_clears_the_track():
    retreat = TiltRetreat()
    straight_track(retreat, length=2.0)
    retreat.reset_track()
    assert retreat.track() == []


def test_nothing_is_recorded_while_retreating():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    before = retreat.track()
    record(retreat, 2.9, 0.0, deg(20.0), LIMIT)
    assert retreat.track() == before


def test_a_teleport_while_tilted_restarts_the_track():
    """Continuity is judged on every sample, not only on level ones."""
    retreat = TiltRetreat()
    straight_track(retreat)
    record(retreat, 8.0, 4.0, deg(27.0))
    assert retreat.track() == []
    refusal = begin(retreat, x=8.02, y=4.0)
    assert refusal is not None and "no recorded track" in refusal


def test_a_long_stretch_over_the_limit_is_not_bridged():
    """1 m driven tilted after the last crumb: that ground was never recorded."""
    retreat = TiltRetreat()
    straight_track(retreat, length=2.0)
    for i in range(1, 21):
        record(retreat, 2.0 + 0.05 * i, 0.0, deg(27.0))
    refusal = begin(retreat, x=3.0)
    assert refusal is not None and "from its last crumb" in refusal


def test_a_pose_jump_during_a_retreat_aborts_it():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    record(retreat, 3.0, 0.0, deg(26.0), at=0.1)
    assert retreat.check(0.1, PoseSample(3.0, 0.0, 0.0, deg(26.0), 0.1)) is None
    record(retreat, 5.0, 1.0, deg(26.0), at=0.2)
    end = retreat.check(0.2, PoseSample(5.0, 1.0, 0.0, deg(26.0), 0.2))
    assert end.outcome == "aborted" and "jumped" in end.reason
    assert retreat.track() == []


# ------------------------------------------------------------------ motion


def test_a_level_track_behind_a_trip_is_retraced_slowly_in_reverse():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    assert retreat.status(7) == "active"
    robot = Robot()
    # The rubble: tilt falls as the robot backs off the toe.
    commands, end = run(retreat, robot, lambda r: 27.0 - 40.0 * max(0.0, 3.05 - r.x))
    assert end.outcome == "succeeded"
    assert end.retraced_m >= 0.3
    assert end.start_tilt_deg == pytest.approx(27.0)
    assert end.end_tilt_deg <= 15.0
    assert retreat.status(7) == "succeeded"
    assert commands and all(-RETREAT_SPEED_M_S <= c.linear < 0 for c in commands)
    assert robot.x < 3.05 - 0.3


def test_steering_follows_a_curved_track_backwards_within_the_curvature_cap():
    retreat = TiltRetreat()
    # An arc of radius 2 m, driven forward counter-clockwise.
    for i in range(61):
        angle = -math.pi / 2 + i * 0.01
        x, y = 2.0 * math.cos(angle), 2.0 + 2.0 * math.sin(angle)
        record(retreat, x, y, 0.0, yaw=angle + math.pi / 2)
    end_angle = -math.pi / 2 + 0.6
    robot = Robot(
        2.0 * math.cos(end_angle),
        2.0 + 2.0 * math.sin(end_angle),
        end_angle + math.pi / 2,
    )
    assert begin(retreat, x=robot.x, y=robot.y, yaw=robot.yaw) is None
    commands, end = run(retreat, robot, lambda r: 24.0)
    assert end.outcome == "succeeded", end.reason
    assert all(
        abs(c.angular) <= RETREAT_SPEED_M_S * MAX_CURVATURE + 1e-9 for c in commands
    )
    # Backing along a counter-clockwise arc turns the body clockwise.
    assert sum(c.angular for c in commands) < 0
    # The robot stayed on the arc.
    assert abs(math.hypot(robot.x, robot.y - 2.0) - 2.0) < 0.1


def test_the_retreat_is_bounded_to_two_metres_of_track():
    retreat = TiltRetreat()
    straight_track(retreat, length=4.0)
    assert begin(retreat, x=4.05) is None
    robot = Robot(x=4.05)
    # Still 20°: never "well under the limit", so only the path end stops it.
    # Older crumbs remain, so this is the bound, not the start of the track.
    _commands, end = run(retreat, robot, lambda r: 20.0)
    assert end.outcome == "bounded"
    assert "2.0 m bound" in end.reason
    assert end.retraced_m == pytest.approx(RETREAT_PATH_M, abs=0.06)
    assert robot.x == pytest.approx(4.05 - RETREAT_PATH_M, abs=0.08)
    assert retreat.status(7) == "bounded"


def test_the_bound_reached_still_past_the_limit_aborts():
    retreat = TiltRetreat()
    straight_track(retreat, length=4.0)
    assert begin(retreat, x=4.05, tilt_deg=26.0) is None
    _commands, end = run(retreat, Robot(x=4.05), lambda r: 25.0)
    assert end.outcome == "aborted"
    assert "2.0 m bound still past the limit" in end.reason


def test_reaching_the_start_of_a_short_track_below_the_limit_succeeds():
    retreat = TiltRetreat()
    straight_track(retreat, length=0.2)
    assert begin(retreat, x=0.25) is None
    _commands, end = run(retreat, Robot(x=0.25), lambda r: 22.0)
    assert end.outcome == "succeeded"
    assert end.retraced_m < 0.3


def test_reaching_the_start_of_the_track_still_past_the_limit_aborts():
    retreat = TiltRetreat()
    straight_track(retreat, length=0.2)
    assert begin(retreat, x=0.25, tilt_deg=27.0) is None
    _commands, end = run(retreat, Robot(x=0.25), lambda r: 26.0)
    assert end.outcome == "aborted"
    assert "track" in end.reason


def test_a_retraced_track_is_consumed():
    """The crumbs backed over are ahead of the robot now, never behind it."""
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    robot = Robot()
    run(retreat, robot, lambda r: 27.0 - 40.0 * max(0.0, 3.05 - r.x))
    assert all(x <= robot.x + CRUMB_SPACING_M for x, _y in retreat.track())
    # Driving on continues the same track from where the robot stands.
    record(retreat, robot.x + 0.1, 0.0, deg(3.0), LIMIT)
    assert retreat.track()[0] == (0.0, 0.0)


def test_a_track_driven_in_reverse_is_not_backed_along():
    """Reversing along -x laid the crumbs; backing on would drive further in."""
    retreat = TiltRetreat()
    for i in range(41):
        record(retreat, 3.0 - 0.05 * i, 0.0, deg(2.0), yaw=0.0)
    refusal = begin(retreat, x=0.95, yaw=0.0)
    assert refusal is not None and "driven in reverse" in refusal
    assert retreat.status(7) is None


def test_backing_over_its_own_forward_track_keeps_the_ground_behind_it():
    """Forward 0-2 m, reversed back over it to 1.5 m, forward again to 3 m.

    The reverse retraced ground driven forward moments before, so the track
    is trimmed back to 1.5 m rather than ended there (ground-escape D1,
    drone-r3 robot_0): all of 0-3 m is forward-driven ground, and the
    retreat runs to its 2 m bound.
    """
    retreat = TiltRetreat()
    for i in range(41):
        record(retreat, 0.05 * i, 0.0, deg(2.0), yaw=0.0)
    for i in range(1, 11):
        record(retreat, 2.0 - 0.05 * i, 0.0, deg(2.0), yaw=0.0)
    for i in range(1, 31):
        record(retreat, 1.5 + 0.05 * i, 0.0, deg(2.0), yaw=0.0)
    assert begin(retreat) is None
    robot = Robot()
    _commands, end = run(retreat, robot, lambda r: 20.0)
    assert end.outcome == "bounded" and "2.0 m bound" in end.reason
    assert robot.x == pytest.approx(3.05 - RETREAT_PATH_M, abs=0.08)


def test_rocking_on_a_ledge_keeps_the_track_it_drove_forward():
    """drone-r3 robot_0: rocking 0.15 m back and forth for 20 s laid
    alternating forward and reversed crumbs, and the retreat found 0.18 m of
    track (S:424). Backing over its own forward track trims it instead."""
    retreat = TiltRetreat()
    for i in range(31):
        record(retreat, 0.05 * i, 0.0, deg(9.0), yaw=0.0)  # forward 0-1.5 m
    for _ in range(6):
        for x in (1.45, 1.4, 1.35):
            record(retreat, x, 0.01, deg(12.0), yaw=0.05)
        for x in (1.4, 1.45, 1.5):
            record(retreat, x, -0.01, deg(9.0), yaw=-0.05)
    assert all(x <= 1.5 + 1e-9 for x, _y in retreat.track())
    assert begin(retreat, x=1.5, tilt_deg=10.0) is None
    assert retreat.path_length() == pytest.approx(1.5, abs=0.02)


def test_reversing_off_its_own_track_still_ends_the_track_there():
    """Reversed 0.3 m beside its forward track: that is ground it never drove
    forward, so the retreat stops where the reverse began, as before."""
    retreat = TiltRetreat()
    for i in range(41):
        record(retreat, 0.05 * i, 0.0, deg(2.0), yaw=0.0)
    for i in range(1, 11):
        record(retreat, 2.0 - 0.05 * i, 0.3, deg(2.0), yaw=0.0)
    for i in range(1, 31):
        record(retreat, 1.5 + 0.05 * i, 0.3, deg(2.0), yaw=0.0)
    assert begin(retreat, y=0.3) is None
    robot = Robot(y=0.3)
    _commands, end = run(retreat, robot, lambda r: 20.0)
    assert end.outcome == "succeeded" and "end of" in end.reason
    assert robot.x == pytest.approx(1.5, abs=0.08)


@pytest.mark.parametrize("turned_deg", [90.0, 180.0])
def test_a_heading_change_since_the_last_crumb_is_refused(turned_deg):
    """Turned in place after driving forward: the track is not behind it."""
    retreat = TiltRetreat()
    straight_track(retreat)
    refusal = begin(retreat, x=3.02, yaw=deg(turned_deg))
    assert refusal is not None and "turned" in refusal


def test_a_track_that_ends_up_ahead_of_the_robot_aborts():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    robot = Robot()
    step = retreat.tick(0.2, PoseSample(robot.x, 0.0, 0.0, deg(26.0), 0.2))
    assert isinstance(step, RetreatCommand) and step.linear < 0
    # Spun half a turn on the rubble: reversing now drives away from the track.
    end = retreat.tick(0.4, PoseSample(robot.x, 0.0, math.pi, deg(26.0), 0.4))
    assert end.outcome == "aborted" and "no longer behind" in end.reason


# ------------------------------------------------------------------ aborts


def test_a_momentary_tilt_spike_holds_then_resumes():
    """drone-r3 robot_0 rocked between 8° and 15.6°; a spike above its start
    tilt stops the motion, and the retreat resumes once it passes."""
    retreat = TiltRetreat()
    straight_track(retreat)  # driven at 2°
    assert begin(retreat, tilt_deg=10.0) is None
    first = retreat.tick(0.2, PoseSample(3.05, 0.0, 0.0, deg(10.0), 0.2))
    assert first.linear < 0
    spike = retreat.tick(0.4, PoseSample(3.03, 0.0, 0.0, deg(13.0), 0.4))
    assert (spike.linear, spike.angular) == (0.0, 0.0)
    assert retreat.status(7) == "active"
    still = retreat.tick(0.6, PoseSample(3.03, 0.0, 0.0, deg(13.0), 0.6))
    assert (still.linear, still.angular) == (0.0, 0.0)
    resumed = retreat.tick(0.8, PoseSample(3.03, 0.0, 0.0, deg(10.5), 0.8))
    assert isinstance(resumed, RetreatCommand) and resumed.linear < 0


def test_a_tilt_held_above_the_rise_threshold_aborts_after_the_hold():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat, tilt_deg=10.0) is None
    assert retreat.tick(0.2, PoseSample(3.05, 0.0, 0.0, deg(10.0), 0.2)).linear < 0
    steps = [
        retreat.tick(t, PoseSample(3.03, 0.0, 0.0, deg(13.0), t))
        for t in (0.4, 0.6, 0.8, 1.0, 1.2)
    ]
    ends = [s for s in steps if isinstance(s, RetreatEnd)]
    assert ends and ends[0].outcome == "aborted"
    assert "tilt rose to 13° from 10°" in ends[0].reason
    held = steps[: steps.index(ends[0])]
    assert held and all((s.linear, s.angular) == (0.0, 0.0) for s in held)
    assert steps.index(ends[0]) == 3  # held 0.6 s, from 0.4 to 1.0


def test_the_tilt_its_own_track_was_driven_at_is_not_worsening():
    """Operator: "trust its own track". It drove these crumbs forward at 14°;
    backing over them at 14° from a 10° start is not a worsening tilt."""
    retreat = TiltRetreat()
    for i in range(61):
        record(retreat, 0.05 * i, 0.0, deg(14.0 if i < 50 else 9.0))
    assert begin(retreat, tilt_deg=10.0) is None
    # 13° for the first 0.2 m (1.3 s): past start + 2°, within the track's 14°.
    _commands, end = run(retreat, Robot(), lambda r: 13.0 if r.x > 2.85 else 10.0)
    assert end.outcome == "succeeded", end.reason
    assert end.retraced_m >= 0.3


def test_a_tilt_two_degrees_past_its_own_track_still_aborts():
    retreat = TiltRetreat()
    for i in range(61):
        record(retreat, 0.05 * i, 0.0, deg(14.0 if i < 50 else 9.0))
    assert begin(retreat, tilt_deg=10.0) is None
    _commands, end = run(retreat, Robot(), lambda r: 16.4 if r.x < 2.9 else 10.0)
    assert end.outcome == "aborted" and "tilt rose to 16°" in end.reason


def test_trimming_the_track_drops_the_tilt_of_the_ground_it_discarded():
    """Review finding 2: driven forward at 2° to 3.0 m, then on to 3.2 m at
    24° (below the 25° limit), then reversed back over its own track to
    1.6 m at 2°. The trim discards the 24° stretch, so a retreat begun there
    at 10° holds at once on a 20° sample and aborts if it stays: the retained
    track was driven at 2°, not 24°."""
    retreat = TiltRetreat()
    straight_track(retreat)  # 0-3.0 m at 2°
    record(retreat, 3.2, 0.0, deg(24.0))
    for i in range(1, 17):
        record(retreat, 3.2 - 0.1 * i, 0.0, deg(2.0))  # back to 1.6 m
    assert all(x <= 1.6 + CRUMB_SPACING_M + 1e-9 for x, _y in retreat.track())
    assert begin(retreat, x=1.6, tilt_deg=10.0) is None
    steps = [
        retreat.tick(t, PoseSample(1.6, 0.0, 0.0, deg(20.0), t))
        for t in (0.2, 0.4, 0.6, 0.8, 1.0)
    ]
    assert isinstance(steps[0], RetreatCommand)
    assert (steps[0].linear, steps[0].angular) == (0.0, 0.0)
    ends = [s for s in steps if isinstance(s, RetreatEnd)]
    assert ends and ends[0].outcome == "aborted"
    assert "tilt rose to 20° from 10°" in ends[0].reason
    held = steps[: steps.index(ends[0])]
    assert all((s.linear, s.angular) == (0.0, 0.0) for s in held)


def test_a_retreat_consuming_its_track_drops_the_tilt_of_the_ground_it_passed():
    """The same invariant where a finished retreat trims the crumbs it backed
    over: the 24° its connector was driven at goes with them."""
    retreat = TiltRetreat()
    straight_track(retreat)  # 0-3.0 m at 2°
    record(retreat, 3.05, 0.0, deg(24.0))  # the connector past the last crumb
    assert begin(retreat, tilt_deg=10.0) is None
    robot = Robot()
    _commands, end = run(retreat, robot, lambda r: 10.0)
    assert end.outcome == "succeeded" and robot.x < 2.8
    assert all(x <= robot.x + CRUMB_SPACING_M for x, _y in retreat.track())
    assert begin(retreat, now=10.0, x=robot.x, yaw=robot.yaw, tilt_deg=10.0) is None
    hold = retreat.tick(10.2, PoseSample(robot.x, robot.y, robot.yaw, deg(20.0), 10.2))
    assert isinstance(hold, RetreatCommand)
    assert (hold.linear, hold.angular) == (0.0, 0.0)


def test_a_tilt_rising_two_degrees_above_the_start_aborts():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat, tilt_deg=27.0) is None
    commands, end = run(retreat, Robot(), lambda r: 27.0 + 20.0 * max(0.0, 3.05 - r.x))
    assert end.outcome == "aborted"
    assert "tilt rose" in end.reason
    assert end.end_tilt_deg > 29.0
    assert retreat.status(7) == "aborted"


def test_the_terminal_tilt_ends_the_retreat_as_a_terminal_failure():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat, tilt_deg=29.0) is None
    _commands, end = run(retreat, Robot(), lambda r: 30.5)
    assert end.outcome == "terminal"
    assert "30° terminal limit" in end.reason
    assert retreat.status(7) == "terminal"


def test_no_progress_along_the_track_for_three_seconds_aborts():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    # Commanded, but the tracks spin: the body does not move.
    _commands, end = run(retreat, Robot(), lambda r: 27.0, gain=0.0)
    assert end.outcome == "aborted"
    assert "no progress" in end.reason


def test_a_peer_near_the_next_crumb_aborts():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    _commands, end = run(retreat, Robot(), lambda r: 27.0, peers=[(2.4, 0.5)])
    assert end.outcome == "aborted"
    assert "peer" in end.reason


def test_a_distant_peer_does_not_stop_the_retreat():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    _commands, end = run(
        retreat,
        Robot(),
        lambda r: 27.0 - 40.0 * max(0.0, 3.05 - r.x),
        peers=[(2.4, 1.5)],
    )
    assert end.outcome == "succeeded"


def test_twenty_seconds_without_success_aborts():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    # Creeping at a third of the command: progress, but only 1 m in 20 s,
    # and the tilt never falls to 15°.
    _commands, end = run(retreat, Robot(), lambda r: 20.0, gain=1.0 / 3.0)
    assert end.outcome == "aborted"
    assert "20 s" in end.reason


def test_contact_aborts_when_the_bridge_reports_it():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    _commands, end = run(retreat, Robot(), lambda r: 27.0, contact=True)
    assert end.outcome == "aborted"
    assert "contact" in end.reason


def test_an_external_stop_ends_the_retreat():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    end = retreat.stop("an operator command")
    assert end.outcome == "aborted" and "operator" in end.reason
    assert retreat.stop("again") is None
    assert retreat.tick(1.0, PoseSample(3.0, 0.0, 0.0, deg(20.0), 1.0)) is None


def test_a_stale_sample_aborts():
    """Pose and attitude older than STALE_SAMPLE_S never steer the retreat."""
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    fresh = PoseSample(3.0, 0.0, 0.0, deg(26.0), 10.0)
    assert isinstance(retreat.tick(10.0 + STALE_SAMPLE_S - 0.01, fresh), RetreatCommand)
    end = retreat.tick(10.0 + STALE_SAMPLE_S + 0.01, fresh)
    assert end.outcome == "aborted" and "stale" in end.reason


def test_the_safety_check_alone_catches_a_stale_sample():
    """The bridge's 20 Hz watchdog calls check() between motion ticks."""
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    fresh = PoseSample(3.0, 0.0, 0.0, deg(26.0), 10.0)
    assert retreat.check(10.2, fresh) is None
    assert retreat.status(7) == "active"
    end = retreat.check(10.0 + STALE_SAMPLE_S + 0.01, fresh)
    assert end.outcome == "aborted" and "stale" in end.reason
    assert retreat.check(20.0, fresh) is None, "ends once"


def test_a_stale_sample_starts_no_retreat():
    retreat = TiltRetreat()
    straight_track(retreat)
    refusal = retreat.begin(
        10.0,
        PoseSample(3.05, 0.0, 0.0, deg(27.0), 10.0 - STALE_SAMPLE_S - 0.01),
        7,
        limit=LIMIT,
        terminal=TERMINAL,
    )
    assert refusal is not None and "stale" in refusal


# ----------------------------------- no-go zones on its own track (C1 ruling)


def begin_with_zones(retreat, zones, reach, tilt_deg=27.0, yaw=0.0):
    return retreat.begin(
        0.0,
        PoseSample(3.05, 0.0, yaw, deg(tilt_deg), 0.0),
        7,
        limit=LIMIT,
        terminal=TERMINAL,
        zones=zones,
        zone_reach=reach,
    )


def test_the_retreat_stops_at_the_boundary_of_another_no_go_zone():
    """Another robot's zone at (1.5, 1.2), reach 1.5: its edge crosses x=2.4."""
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin_with_zones(retreat, [(1.5, 1.2)], 1.5) is None
    robot = Robot()
    _commands, end = run(retreat, robot, lambda r: 20.0, zones=[(1.5, 1.2)])
    assert end.outcome == "bounded"
    assert "no-go zone" in end.reason
    assert robot.x == pytest.approx(2.4, abs=0.06)
    assert math.hypot(robot.x - 1.5, robot.y - 1.2) >= 1.5 - 0.01


def test_the_zone_boundary_reached_still_past_the_limit_aborts():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin_with_zones(retreat, [(1.5, 1.2)], 1.5) is None
    _commands, end = run(retreat, Robot(), lambda r: 26.0, zones=[(1.5, 1.2)])
    assert end.outcome == "aborted"
    assert "no-go zone still past the limit" in end.reason


def test_a_zone_published_during_the_retreat_stops_it_at_its_boundary():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin_with_zones(retreat, [], 1.5) is None
    robot = Robot()
    first = retreat.tick(0.2, PoseSample(robot.x, 0.0, 0.0, deg(20.0), 0.2))
    robot.apply(first, 0.2)
    _commands, end = run(retreat, robot, lambda r: 20.0, start=0.2, zones=[(1.5, 1.2)])
    assert end.outcome == "bounded" and "no-go zone" in end.reason
    assert robot.x == pytest.approx(2.4, abs=0.06)


def test_a_track_entering_a_zone_at_once_starts_no_retreat():
    """It stands inside a zone whose centre lies on its track behind it."""
    retreat = TiltRetreat()
    straight_track(retreat)
    refusal = begin_with_zones(retreat, [(2.5, 0.0)], 2.2)
    assert refusal is not None and "no-go zone" in refusal
    assert retreat.status(7) is None


def test_leaving_a_zone_it_stands_in_is_allowed():
    """As MGG's start-zone exemption: moving monotonically away is allowed."""
    retreat = TiltRetreat()
    straight_track(retreat)
    zones = [(3.5, 0.0)]  # ahead of the robot; backing out leaves it
    assert begin_with_zones(retreat, zones, 2.2) is None
    _commands, end = run(
        retreat, Robot(), lambda r: 27.0 - 40.0 * max(0.0, 3.05 - r.x), zones=zones
    )
    assert end.outcome == "succeeded"


def test_unknown_no_go_zones_stop_the_retreat():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    end = retreat.tick(0.2, PoseSample(3.0, 0.0, 0.0, deg(26.0), 0.2), zones=None)
    assert end.outcome == "aborted" and "no-go zones unavailable" in end.reason


# ------------------------------------------- the motion itself (r1 I2)

REVIEW_ZONE = (2.8, -2.22)  # reach 2.2: every crumb on y = 0 stays outside


def test_the_review_heading_of_40_degrees_is_refused_at_admission():
    retreat = TiltRetreat()
    straight_track(retreat)
    refusal = begin_with_zones(retreat, [REVIEW_ZONE], 2.2, yaw=deg(40.0))
    assert refusal is not None and "turned 40°" in refusal
    assert retreat.status(7) is None


@pytest.mark.parametrize("heading_deg, admitted", [(29.0, True), (31.0, False)])
def test_admission_allows_at_most_30_degrees_from_the_track(heading_deg, admitted):
    retreat = TiltRetreat()
    straight_track(retreat)
    refusal = begin_with_zones(retreat, [], 2.2, yaw=deg(heading_deg))
    assert (refusal is None) is admitted


def test_drifting_motion_stops_before_it_enters_a_zone_beside_the_track():
    """Admissible 20° heading, steering slipping: the body drifts toward the
    zone although every crumb is outside it; the command is checked first."""
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin_with_zones(retreat, [REVIEW_ZONE], 2.2, yaw=deg(20.0)) is None
    robot, poses = Robot(yaw=deg(20.0)), []
    commands, end = run(
        retreat,
        robot,
        lambda r: 26.0,
        turn_gain=0.0,
        poses=poses,
        zones=[REVIEW_ZONE],
    )
    assert commands, "it backed out some way first"
    assert end.outcome == "aborted"
    assert "boundary of another no-go zone still past the limit" in end.reason
    assert min(math.dist(p, REVIEW_ZONE) for p in poses) > 2.2


def test_drifting_off_the_track_aborts_at_the_following_error_bound():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat, yaw=deg(20.0)) is None
    robot, poses = Robot(yaw=deg(20.0)), []
    _commands, end = run(retreat, robot, lambda r: 20.0, turn_gain=0.0, poses=poses)
    assert end.outcome == "aborted"
    assert "left its recorded track" in end.reason
    # Checked every tick: at most one tick of drift past the bound.
    assert max(abs(y) for _x, y in poses) <= MAX_TRACK_ERROR_M + 0.015


def test_following_the_track_stays_well_within_the_error_bound():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat, yaw=deg(20.0)) is None
    robot, poses = Robot(yaw=deg(20.0)), []
    _commands, end = run(
        retreat, robot, lambda r: 27.0 - 40.0 * max(0.0, 3.05 - r.x), poses=poses
    )
    assert end.outcome == "succeeded"
    assert max(abs(y) for _x, y in poses) < MAX_TRACK_ERROR_M


# ------------------------------------------------------------- when it runs


def test_no_track_no_retreat():
    retreat = TiltRetreat()
    assert "no recorded track" in begin(retreat)
    assert retreat.status(7) is None


def test_at_most_two_retreats_per_trip_location():
    retreat = TiltRetreat()
    for attempt in range(2):
        straight_track(retreat)
        assert begin(retreat, x=3.05 + 0.3 * attempt) is None
        retreat.stop("test")
    straight_track(retreat)
    refusal = begin(retreat, x=3.05 + 1.2)
    assert refusal is not None and "2 retreats" in refusal
    # Somewhere else (more than 1.5 m away) starts afresh.
    retreat.reset_track()
    for i in range(61):
        record(retreat, 10.0 + 0.05 * i, 0.0, 0.0, LIMIT)
    assert begin(retreat, x=13.05) is None


def test_the_cap_counts_actual_starts_across_an_anchor_boundary():
    """Review r0 I4: starts at 0, 1.4, 1.6, 1.7 m on one axis.

    The last has two earlier starts within 1.5 m (1.4 and 1.6), so it is
    refused, although the first start is 1.7 m away.
    """
    retreat = TiltRetreat()
    for x in (0.0, 1.4, 1.6):
        retreat.reset_track()
        for i in range(21):
            record(retreat, x - 1.0 + 0.05 * i, 0.0, deg(2.0))
        assert begin(retreat, x=x + 0.02) is None, x
        retreat.stop("test")
    retreat.reset_track()
    for i in range(21):
        record(retreat, 0.7 + 0.05 * i, 0.0, deg(2.0))
    refusal = begin(retreat, x=1.72)
    assert refusal is not None and "2 retreats" in refusal


def test_only_the_recoverable_limit_form_starts_a_retreat():
    from adapters.tilt_guard import AttitudeSample, TiltGuard

    def reason(tilt_deg):
        sample = AttitudeSample(0.0, 0.0, deg(tilt_deg), 0.0)
        return TiltGuard().observe(0.0, sample, object())

    assert is_recoverable_tilt_limit(reason(27.0))
    assert not is_recoverable_tilt_limit(reason(31.0))
    assert not is_recoverable_tilt_limit(
        "tilt rising 11° in 1.0 s without progress (0.00 m; roll 11°, pitch 0°)"
    )
    assert not is_recoverable_tilt_limit("Failed to make progress")
    assert not is_recoverable_tilt_limit(None)


def test_drones_are_not_ground_platforms():
    assert is_ground_platform(NS(robot_type="agilex_scout_mini"))
    assert not is_ground_platform(NS(robot_type="iridia_drone", flight=object()))


# ------------------------------------------------------ simulation bridge


class _Twist:
    def __init__(self):
        self.linear = NS(x=0.0, y=0.0, z=0.0)
        self.angular = NS(x=0.0, y=0.0, z=0.0)


@pytest.fixture
def clock(sim_module, monkeypatch):
    clock = [1000.0]
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(sim_module, "Twist", _Twist)
    return clock


def _tf(bridge, x, y=0.0, yaw=0.0, pitch_deg=0.0):
    """One odom -> base_link TF message with this pose and pitch."""
    from test_tilt_guard import quaternion

    bridge._on_tf(
        NS(
            transforms=[
                NS(
                    header=NS(frame_id=f"{bridge.id}/odom"),
                    child_frame_id=f"{bridge.id}/base_link",
                    transform=NS(
                        translation=NS(x=x, y=y, z=0.2),
                        rotation=quaternion(0.0, pitch_deg, math.degrees(yaw)),
                    ),
                )
            ]
        )
    )


def _approach_and_trip(bridge, clock, tilt_deg=27.0):
    """Drive level along +x to 2.5 m, then tip past the limit at 2.55 m."""
    from test_route_progress import _sim_tick

    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    _tf(bridge, 2.55, pitch_deg=-tilt_deg)
    _sim_tick(bridge)
    assert bridge.nav_status == "failed"


def _twists(bridge):
    return [
        call.args[0]
        for call in bridge.pub_cmd.publish.call_args_list
        if isinstance(call.args[0], _Twist)
    ]


def _zone_source(zones, centres=()):
    """A terrain no-go set, as TerrainExclusions exposes it, in odom."""
    zones.pads = NS(projection=())
    zones.frame = "r0/odom"
    zones.last_projection = tuple(centres)
    zones.no_go_reach_m = 2.2
    zones.trip_zone_ahead_m = 0.3
    return zones


class _RecoveryOwner:
    """A planner that owns the goal's recovery and has budget left."""

    client = None

    def __init__(self, remaining=True):
        self.remaining = remaining
        self.terrain_exclusions = _zone_source(NS(record_trip=lambda **_pose: True))

    def recovery_remaining(self, _generation):
        return self.remaining


def _sim_route_with_retreat(sim_module, owner=True):
    from test_tilt_guard import _sim_route

    bridge, generation, handle = _sim_route(sim_module)
    bridge._tilt_retreat = TiltRetreat()
    if owner:
        bridge.objective_planner = _RecoveryOwner()
    return bridge, generation, handle


def _logged(bridge):
    logger = bridge.node.get_logger()
    return [
        str(call.args[0])
        for method in (logger.warn, logger.warning, logger.info)
        for call in method.call_args_list
    ]


def test_sim_tilt_failure_backs_out_through_cmd_vel_then_stops(sim_module, clock):
    """The real tilt-failure callback, observed on the velocity topic."""
    bridge, generation, handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    handle.cancel_goal_async.assert_called_once()
    assert bridge.mode == "recover"
    assert bridge.tilt_retreat_status(generation) == "active"
    assert not any("skipping wedge escape" in line for line in _logged(bridge))

    commands = []
    x0 = bridge._odom_to_base["x"]
    base = dict(bridge._odom_to_base)
    x, y, yaw = base["x"], base["y"], base["yaw"]
    for _ in range(200):
        clock[0] += 0.2
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        sent = _twists(bridge)
        commands.extend(sent)
        if bridge.tilt_retreat_status(generation) != "active":
            break
        (command,) = sent
        yaw += command.angular.z * 0.2
        x += command.linear.x * 0.2 * math.cos(yaw)
        y += command.linear.x * 0.2 * math.sin(yaw)
        _tf(bridge, x, y, yaw, pitch_deg=-(27.0 - 40.0 * max(0.0, x0 - x)))
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    moving, stop = commands[:-1], commands[-1]
    assert moving and all(-0.15 <= c.linear.x < 0.0 for c in moving)
    assert (stop.linear.x, stop.angular.z) == (0.0, 0.0)
    assert x < x0 - 0.3
    assert bridge.mode == "idle"
    assert bridge.nav_status == "failed" and bridge._goal_generation == generation
    lines = [line for line in _logged(bridge) if "tilt retreat" in line]
    assert any("backing out" in line and "27°" in line for line in lines)
    assert any("succeeded" in line and "retraced" in line for line in lines)


def test_sim_tf_dropout_mid_retreat_stops_at_the_stale_bound(sim_module, clock):
    """No TF: no reverse on a sample past STALE_SAMPLE_S, then a zero Twist."""
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    x, events, last_tf = 2.55, [], None
    for tick in range(60):  # the 20 Hz ROS watchdog; the state tick at 5 Hz
        clock[0] += 0.05
        bridge.pub_cmd.publish.reset_mock()
        bridge.note_link_activity()
        bridge._watchdogs()
        if tick % 4 == 3:
            bridge.session_state_tick()
        events += [(clock[0], c) for c in _twists(bridge)]
        reverse = [c for c in _twists(bridge) if c.linear.x < 0]
        if tick < 12:  # TF stops after 0.6 s of backing out
            x += reverse[-1].linear.x * 0.2 if reverse else 0.0
            _tf(bridge, x, pitch_deg=-26.0)
            last_tf = clock[0]
    assert any(c.linear.x < 0 for _t, c in events), "it was backing out"
    assert not [t for t, c in events if c.linear.x < 0 and t - last_tf > STALE_SAMPLE_S]
    zeros = [
        t for t, c in events if t > last_tf and (c.linear.x, c.angular.z) == (0, 0)
    ]
    # The first 20 Hz watchdog check once the sample is STALE_SAMPLE_S old.
    assert zeros and zeros[0] - last_tf <= STALE_SAMPLE_S + 0.05 + 1e-9
    assert bridge.tilt_retreat_status(generation) == "aborted"
    assert "tilt retreat aborted: odometry sample stale" in (bridge._nav_failure_reason)


def test_sim_reverse_approach_keeps_the_existing_behaviour(sim_module, clock):
    """Nav2 reversed onto the rubble: no retreat, no motion, logged."""
    from test_route_progress import _sim_tick

    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 3.0 - 0.05 * i)  # heading +x, travelling -x
        _sim_tick(bridge)
    clock[0] += 0.05
    bridge.pub_cmd.publish.reset_mock()
    _tf(bridge, 0.95, pitch_deg=-27.0)
    _sim_tick(bridge)
    assert bridge.nav_status == "failed"
    assert bridge.tilt_retreat_status(generation) is None
    assert bridge.mode == "idle"
    lines = _logged(bridge)
    assert any("no tilt retreat: " in l and "driven in reverse" in l for l in lines)
    assert any("skipping wedge escape: tilt failure" in l for l in lines)
    clock[0] += 0.2
    bridge.pub_cmd.publish.reset_mock()
    bridge.session_state_tick()
    assert not [c for c in _twists(bridge) if c.linear.x != 0.0]


def test_sim_pose_jump_mid_retreat_stops_with_a_zero_twist(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    clock[0] += 0.2
    bridge.session_state_tick()
    assert _twists(bridge)[-1].linear.x < 0
    # A localisation reset moves the pose 2 m in one TF message.
    clock[0] += 0.05
    bridge.pub_cmd.publish.reset_mock()
    _tf(bridge, 0.5, 1.5, pitch_deg=-26.0)
    bridge.note_link_activity()
    bridge._watchdogs()
    (stop,) = _twists(bridge)
    assert (stop.linear.x, stop.angular.z) == (0.0, 0.0)
    assert bridge.tilt_retreat_status(generation) == "aborted"
    assert "tilt retreat aborted: odometry jumped" in bridge._nav_failure_reason


def test_sim_retreat_abort_stops_and_alerts_through_the_failure_reason(
    sim_module, clock
):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    reason = bridge._nav_failure_reason
    # The body never moves: the tracks spin on the rubble. TF keeps coming.
    for _ in range(40):
        clock[0] += 0.2
        _tf(bridge, 2.55, pitch_deg=-27.0)
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
    assert bridge.tilt_retreat_status(generation) == "aborted"
    (stop,) = _twists(bridge)
    assert (stop.linear.x, stop.angular.z) == (0.0, 0.0)
    assert bridge.mode == "idle" and bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith(reason)
    assert "tilt retreat aborted: no progress" in bridge._nav_failure_reason
    # Still the recoverable form, so exploration keeps its existing recovery.
    from adapters.exploration import is_physical_no_progress_failure

    assert is_physical_no_progress_failure(bridge._nav_failure_reason)
    assert any("tilt retreat aborted" in line for line in _logged(bridge))


def test_sim_retreat_reaching_the_terminal_tilt_becomes_the_terminal_failure(
    sim_module, clock
):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock, tilt_deg=29.0)
    clock[0] += 0.2
    _tf(bridge, 2.54, pitch_deg=-31.0)
    bridge.session_state_tick()
    assert bridge.tilt_retreat_status(generation) == "terminal"
    assert bridge._nav_failure_reason.startswith(
        "tilt 31° exceeds the 30° terminal limit"
    )
    from adapters.exploration import is_physical_no_progress_failure

    assert not is_physical_no_progress_failure(bridge._nav_failure_reason)
    (stop,) = _twists(bridge)[-1:]
    assert (stop.linear.x, stop.angular.z) == (0.0, 0.0)


def test_sim_terminal_tilt_trip_never_retreats(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock, tilt_deg=31.0)
    assert bridge._nav_failure_reason.startswith(
        "tilt 31° exceeds the 30° terminal limit"
    )
    assert bridge.tilt_retreat_status(generation) is None
    assert bridge.mode == "idle"
    bridge.pub_cmd.publish.reset_mock()
    bridge.session_state_tick()
    assert _twists(bridge) == []
    assert any("skipping wedge escape: tilt failure" in l for l in _logged(bridge))


def test_sim_operator_command_ends_the_retreat(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    bridge.session_state_tick()
    bridge.cancel()
    assert bridge.tilt_retreat_status(generation) == "aborted"
    assert bridge.mode == "idle" and bridge.nav_status == "cancelled"
    bridge.pub_cmd.publish.reset_mock()
    clock[0] += 0.2
    bridge.session_state_tick()
    assert _twists(bridge) == []


def test_sim_third_trip_at_the_same_spot_keeps_the_existing_behaviour(
    sim_module, clock
):
    from test_route_progress import _plan, _submit

    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    for trip in range(3):
        if trip:
            generation, _handle = _submit(bridge, _plan(frame="r0/odom"))
        _approach_and_trip(bridge, clock)
        status = bridge.tilt_retreat_status(generation)
        if trip < 2:
            assert status == "active"
            bridge._tilt_retreat.stop("test")
        else:
            assert status is None
            assert bridge.mode == "idle"
    assert any("skipping wedge escape: tilt failure" in l for l in _logged(bridge))


@pytest.mark.parametrize(
    "reason, expected_reason",
    [
        (f"error_code={code}", f"error_code={code}; tilted recovery; replanning")
        for code in (104, 105, 106)
    ]
    + [("tilt rising 13° without progress", "tilt rising 13° without progress")],
)
def test_a_drone_never_retreats_this_way(
    sim_module, monkeypatch, reason, expected_reason
):
    """An aerial spec gets no ground retreat for tilted failures or rising tilt.

    Exercise the inherited ground failure handler defensively; DroneBridge's
    actual EGO routes finish through _finish_route, not this Nav2 handler.
    """
    from unittest.mock import MagicMock

    real_spec = sim_module.robot_spec

    class Aerial:
        """The drone branch's shape: a platform spec that carries ``flight``."""

        flight = object()

        def __init__(self, spec):
            self.spec = spec

        def __getattr__(self, name):
            return getattr(self.spec, name)

    def aerial(name):
        return Aerial(real_spec(name))

    monkeypatch.setattr(sim_module, "robot_spec", aerial)
    (drone,) = sim_module.build_bridges(
        MagicMock(), "http://backend", "robot_", ["scout_mini"], {}, {}
    )
    assert drone._tilt_retreat is None
    assert drone.tilt_retreat_status(drone._goal_generation) is None
    _tf(drone, 2.5, pitch_deg=-11.0)
    drone.exploration = MagicMock(active=True)
    drone._finish_goal("failed", drone._goal_generation, reason=reason)
    assert drone.nav_status == "failed"
    assert drone._nav_failure_reason == expected_reason
    assert drone._tilt_retreat is None
    assert drone.tilt_retreat_status(drone._goal_generation) is None
    assert drone._escape_from is None
    assert not any(command.linear.x < 0.0 for command in _twists(drone))
    monkeypatch.setattr(sim_module, "robot_spec", real_spec)
    (ground,) = sim_module.build_bridges(
        MagicMock(), "http://backend", "robot_", ["scout_mini"], {}, {}
    )
    assert isinstance(ground._tilt_retreat, TiltRetreat)


# ------------------------------------------------ what exploration does next


def test_exploration_trip_retreats_then_requests_one_counted_fresh_plan(
    sim_module, clock
):
    from test_route_progress import _sim_tick
    from test_tilt_guard import _exploring

    bridge, explorer, _execute, _handle = _exploring(sim_module)
    bridge._tilt_retreat = TiltRetreat()
    _zone_source(explorer.terrain_exclusions)
    generation = bridge._goal_generation
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    _tf(bridge, 2.55, pitch_deg=-27.0)
    _sim_tick(bridge)
    assert bridge.tilt_retreat_status(generation) == "active"

    explorer.tick()
    explorer.terrain_exclusions.record_trip.assert_called_once()
    assert explorer.active and explorer.status == "waiting"
    # Well past the backoff and the 15 s window: no plan while backing out.
    x, x0 = 2.55, 2.55
    tripped_at = clock[0]
    for _ in range(150):
        clock[0] += 0.2
        bridge.session_state_tick()
        explorer.tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
        explorer.replan_client.call_async.assert_not_called()
        assert explorer.controller_replan_attempts == 0
        command = bridge.pub_cmd.publish.call_args.args[0]
        x += command.linear.x * 0.2 * 0.12  # the rubble slows it to a crawl
        _tf(bridge, x, pitch_deg=-(27.0 - 40.0 * max(0.0, x0 - x)))
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert clock[0] - tripped_at > 15.0, "outlasted one replacement window"
    assert explorer.active

    clock[0] += 0.3
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 1
    explorer.terrain_exclusions.record_trip.assert_called_once()


def test_exploration_stops_blocked_when_the_retreat_reaches_the_terminal_tilt(
    sim_module, clock
):
    from test_route_progress import _sim_tick
    from test_tilt_guard import _exploring

    bridge, explorer, _execute, _handle = _exploring(sim_module)
    bridge._tilt_retreat = TiltRetreat()
    _zone_source(explorer.terrain_exclusions)
    generation = bridge._goal_generation
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    _tf(bridge, 2.55, pitch_deg=-29.0)
    _sim_tick(bridge)
    explorer.tick()
    clock[0] += 0.2
    _tf(bridge, 2.54, pitch_deg=-31.0)
    bridge.session_state_tick()
    assert bridge.tilt_retreat_status(generation) == "terminal"
    clock[0] += 0.3
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    explorer.replan_client.call_async.assert_not_called()


def test_exploration_without_a_retreat_replans_as_before(sim_module, clock):
    """A bridge with no retreat (hardware today, drones) keeps the old flow."""
    from test_route_progress import _sim_tick
    from test_tilt_guard import _exploring

    bridge, explorer, _execute, _handle = _exploring(sim_module)
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    _tf(bridge, 2.55, pitch_deg=-27.0)
    _sim_tick(bridge)
    explorer.tick()
    clock[0] += 0.3
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 1


# ------------------------------------------------- what a navigate goal does


LIMIT_REASON = "tilt 27° past the 25° limit (roll -27°, pitch 5°); replanning"


def _objective_trip(monkeypatch, statuses, reason=LIMIT_REASON):
    """A navigate goal whose route tripped the tilt limit mid-retreat."""
    from test_objective_planning import response_for, rig

    calls = []

    def respond(request):
        calls.append(request)
        return response_for(request)

    bridge, planner, _client = rig(monkeypatch, respond)
    planner.controller_replan_deadline_s = 0.3
    assert planner.navigate({"x": 1, "y": 1})
    generation = bridge._goal_generation
    bridge.tilt_retreat_status = lambda owner: (
        statuses[0] if owner == generation else None
    )
    # Recovery starts on the trip; the reason may change while it waits.
    bridge._nav_failure_reason = LIMIT_REASON
    bridge.nav_status = "failed"
    planner.tick()
    bridge._nav_failure_reason = reason
    return bridge, planner, calls


def test_navigate_goal_replans_only_after_the_retreat_ends(monkeypatch):
    import time as real_time

    statuses = ["active"]
    bridge, planner, calls = _objective_trip(monkeypatch, statuses)
    # Longer than the whole 0.3 s replacement window: it waits, and keeps it.
    real_time.sleep(0.5)
    assert len(calls) == 1 and bridge.follow_path.call_count == 1
    statuses[0] = "succeeded"
    planner._recovery_thread.join(timeout=2.0)
    assert len(calls) == 2 and bridge.follow_path.call_count == 2


def test_navigate_goal_fails_when_the_retreat_reaches_the_terminal_tilt(
    monkeypatch,
):
    statuses = ["active"]
    bridge, planner, calls = _objective_trip(
        monkeypatch,
        statuses,
        "tilt 31° exceeds the 30° terminal limit during the tilt retreat",
    )
    statuses[0] = "terminal"
    planner._recovery_thread.join(timeout=2.0)
    assert len(calls) == 1 and bridge.follow_path.call_count == 1
    state = planner.decorate_state({"nav_status": "failed"})
    assert state["nav_failure_reason"].startswith("tilt 31° exceeds")


# --------------------------------------------------------------- peer poses


def test_peer_positions_arrive_in_the_robots_own_frame():
    from adapters.peer_coordination import PeerCoordinator, deployment_transform

    coordinator = PeerCoordinator.__new__(PeerCoordinator)
    coordinator.clock = lambda: 100.0
    # This robot started at deployment (10, 0), facing deployment +y.
    coordinator.deployment_from_map = deployment_transform(
        {"x": 10.0, "y": 0.0, "yaw": math.pi / 2}
    )
    coordinator.peer_positions = {
        "robot_1": (10.0, 2.0, 99.0),
        "robot_2": (0.0, 0.0, 96.0),  # silent for 4 s
    }
    ((x, y),) = coordinator.peer_positions_in_map()
    assert (x, y) == pytest.approx((2.0, 0.0))
    coordinator.deployment_from_map = None
    assert coordinator.peer_positions_in_map() == []


def test_sim_retreat_stops_for_a_peer_beside_its_track(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    bridge.exploration = NS(
        coordinator=NS(peer_positions_in_map=lambda: [(2.3, 0.5)]),
        controller_finished=lambda: None,
    )
    clock[0] += 0.2
    bridge.pub_cmd.publish.reset_mock()
    bridge.session_state_tick()
    assert bridge.tilt_retreat_status(generation) == "aborted"
    (stop,) = _twists(bridge)
    assert (stop.linear.x, stop.angular.z) == (0.0, 0.0)
    assert "tilt retreat aborted: a peer robot" in bridge._nav_failure_reason


def test_exploration_terminal_trip_is_unchanged_with_a_retreat(sim_module, clock):
    from test_route_progress import _sim_tick
    from test_tilt_guard import _exploring

    bridge, explorer, _execute, _handle = _exploring(sim_module)
    bridge._tilt_retreat = TiltRetreat()
    _zone_source(explorer.terrain_exclusions)
    generation = bridge._goal_generation
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    _tf(bridge, 2.55, pitch_deg=-31.0)
    _sim_tick(bridge)
    assert bridge.tilt_retreat_status(generation) is None
    explorer.tick()
    explorer.terrain_exclusions.record_trip.assert_called_once()
    assert not explorer.active and explorer.status == "blocked"
    explorer.replan_client.call_async.assert_not_called()


# ------------------------------------- recovery ownership and budget (r0 I5)


def _trip_exploring(sim_module, clock, explorer_setup=None):
    from test_route_progress import _sim_tick
    from test_tilt_guard import _exploring

    bridge, explorer, _execute, _handle = _exploring(sim_module)
    bridge._tilt_retreat = TiltRetreat()
    _zone_source(explorer.terrain_exclusions)
    if explorer_setup is not None:
        explorer_setup(bridge, explorer)
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    bridge.pub_cmd.publish.reset_mock()
    _tf(bridge, 2.55, pitch_deg=-27.0)
    _sim_tick(bridge)
    return bridge, explorer


def test_sim_goal_without_a_recovering_planner_does_not_retreat(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module, owner=False)
    _approach_and_trip(bridge, clock)
    assert bridge.tilt_retreat_status(generation) is None
    assert any("no planner recovery owns" in l for l in _logged(bridge))
    assert any("skipping wedge escape: tilt failure" in l for l in _logged(bridge))


def test_exploration_with_its_budget_spent_does_not_retreat(sim_module, clock):
    def spent(bridge, explorer):
        explorer.controller_replan_generation = explorer.generation
        explorer.controller_goal_generation = bridge._goal_generation
        explorer.controller_replan_attempts = explorer.controller_replan_max_attempts

    bridge, explorer = _trip_exploring(sim_module, clock, spent)
    generation = bridge._goal_generation
    assert bridge.nav_status == "failed"
    assert bridge.tilt_retreat_status(generation) is None
    assert any("recovery budget is spent" in l for l in _logged(bridge))
    explorer.tick()
    assert not explorer.active and explorer.status == "blocked"
    clock[0] += 0.2
    bridge.session_state_tick()
    assert not [c for c in _twists(bridge) if c.linear.x != 0.0]


def test_exploration_blocked_stops_its_active_retreat_first(sim_module, clock):
    import json

    bridge, explorer = _trip_exploring(sim_module, clock)
    generation = bridge._goal_generation
    explorer.tick()
    clock[0] += 0.2
    bridge.session_state_tick()
    assert bridge.tilt_retreat_status(generation) == "active"
    assert _twists(bridge)[-1].linear.x < 0

    published = []
    bridge.pub_cmd.publish.side_effect = lambda twist: published.append(
        (twist, explorer.status, explorer.active)
    )
    explorer.on_status(
        NS(data=json.dumps({"stamp_ns": 2_000_000_000, "state": "blocked"}))
    )
    assert not explorer.active and explorer.status == "blocked"
    assert bridge.tilt_retreat_status(generation) == "aborted"
    zero, status, active = published[0]
    assert (zero.linear.x, zero.angular.z) == (0.0, 0.0)
    assert active and status != "blocked", "stopped before blocked was reported"
    bridge.pub_cmd.publish.side_effect = None
    bridge.pub_cmd.publish.reset_mock()
    clock[0] += 0.2
    bridge.session_state_tick()
    assert _twists(bridge) == []


def _navigating(sim_module, monkeypatch, clock):
    """A simulated robot following a real MGG navigate objective's route."""
    import sys
    from types import ModuleType
    from unittest.mock import patch

    from adapters.objective_planning import MggObjectivePlanning
    from test_objective_planning import (
        Service,
        authority,
        completed,
        pose,
        response_for,
    )
    from test_route_progress import _ImmediateFuture, _accepted_handle, _sim_bridge

    package, services = ModuleType("mgg_msgs"), ModuleType("mgg_msgs.srv")
    services.PlanObjective = Service
    monkeypatch.setitem(sys.modules, "mgg_msgs", package)
    monkeypatch.setitem(sys.modules, "mgg_msgs.srv", services)
    # Inspectable messages for the terrain no-go publisher.
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=lambda **kw: NS(**kw)))
    monkeypatch.setitem(
        sys.modules,
        "geometry_msgs.msg",
        NS(
            Pose=lambda: NS(position=NS(x=0.0, y=0.0, z=0.0), orientation=NS(w=1.0)),
            PoseArray=lambda: NS(header=NS(frame_id=""), poses=[]),
            Twist=_Twist,
        ),
    )
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(QoSProfile=lambda **kw: NS(**kw), DurabilityPolicy=NS(TRANSIENT_LOCAL=7)),
    )
    bridge = _sim_bridge(
        sim_module,
        route_progress_timeout_s=0,
        exploration={"trip_zone_ahead_m": 0.3},
        planning={
            "backend": "mgg",
            "objective_timeout_s": 1.0,
            "controller_replan_backoff_s": 0.0,
        },
    )
    bridge.navigation_frame = "r0/odom"
    bridge._tilt_retreat = TiltRetreat()
    bridge.published = []
    bridge.node._swarmdeck_shared_subscriptions = {}
    bridge.node.create_publisher = lambda _type, topic, _qos: NS(
        publish=lambda message: bridge.published.append((topic, message))
    )
    frame_authority = {
        **authority(),
        "navigation_frame": "r0/odom",
        "participants": ["r0", "r1"],
    }
    bridge._mapping_authority = NS(current=lambda: frame_authority)
    bridge.node.get_clock().now().to_msg.return_value = NS(sec=12, nanosec=34)
    client = bridge.node.create_client.return_value
    client.wait_for_service.return_value = True
    route = [pose(0.5 + 0.25 * i, 0.0) for i in range(19)]
    client.call_async.side_effect = lambda request: completed(
        response_for(request, path=route)
    )
    from adapters.objective_planning import configure_objective_planning

    configure_objective_planning(bridge)
    planner = bridge.objective_planner
    assert isinstance(planner, MggObjectivePlanning)
    _tf(bridge, 0.5)
    bridge.path_client.send_goal_async.return_value = _ImmediateFuture(
        _accepted_handle()
    )
    with patch("adapters.exploration.follow_path_goal", return_value=NS()):
        assert planner.navigate({"x": 5.0, "y": 0.0, "z": 0.0})
    assert bridge.nav_status == "active"
    return bridge, planner


def _trip_navigating(bridge, clock):
    from test_route_progress import _sim_tick

    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    bridge.pub_cmd.publish.reset_mock()
    _tf(bridge, 2.55, pitch_deg=-27.0)
    _sim_tick(bridge)
    assert bridge.nav_status == "failed"


def test_navigate_goal_with_its_budget_spent_does_not_retreat(
    sim_module, monkeypatch, clock
):
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    planner._controller_attempts = planner.controller_replan_max_attempts
    _trip_navigating(bridge, clock)
    generation = bridge._goal_generation
    assert bridge.tilt_retreat_status(generation) is None
    assert any("recovery budget is spent" in l for l in _logged(bridge))
    planner.tick()
    assert bridge.nav_status == "failed"
    assert planner._recovery_thread is None


def test_navigate_goal_failure_stops_its_active_retreat_first(
    sim_module, monkeypatch, clock
):
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    _trip_navigating(bridge, clock)
    generation = bridge._goal_generation
    clock[0] += 0.2
    bridge.session_state_tick()
    assert bridge.tilt_retreat_status(generation) == "active"

    published = []
    bridge.pub_cmd.publish.side_effect = lambda twist: published.append(
        (twist, planner._nav_failure_reason)
    )
    planner._fail_if_current("controller recovery timed out", generation)
    assert bridge.tilt_retreat_status(generation) == "aborted"
    zero, reason = published[0]
    assert (zero.linear.x, zero.angular.z) == (0.0, 0.0)
    assert reason is None, "stopped before the failure was reported"
    assert planner._nav_failure_reason == "controller recovery timed out"


# ------------------------------------------------ the terrain trip (r0 I6)


def test_navigate_goal_trip_publishes_its_zone_at_the_captured_trip_pose(
    sim_module, monkeypatch, clock
):
    """No Explore session: the objective's trip is still a no-go zone."""
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    zones = planner.terrain_exclusions
    calls = []
    record = zones.record_trip
    zones.record_trip = lambda **kw: calls.append(kw) or record(**kw)
    _trip_navigating(bridge, clock)
    generation = bridge._goal_generation
    assert bridge.tilt_retreat_status(generation) == "active"
    x = 2.55
    for _ in range(5):
        clock[0] += 0.2
        bridge.session_state_tick()
        x += _twists(bridge)[-1].linear.x * 0.2
        _tf(bridge, x, pitch_deg=-26.0)
    assert x < 2.45, "the retreat moved the robot"
    assert len(calls) == 1
    _topic, message = [m for m in bridge.published if m[0] == "/r0/mgg/no_go_zones"][-1]
    assert message.header.frame_id == "r0/odom"
    # The trip pose (2.55, 0, 0.2, heading +x), 0.3 m ahead to the rock.
    (zone,) = message.poses
    assert (zone.position.x, zone.position.y, zone.position.z) == pytest.approx(
        (2.85, 0.0, 0.2)
    )


def test_exploration_trip_is_recorded_once_from_the_captured_pose(sim_module, clock):
    bridge, explorer = _trip_exploring(sim_module, clock)
    record = explorer.terrain_exclusions.record_trip
    record.assert_called_once()
    captured = record.call_args.kwargs["pose"]
    assert (captured["x"], captured["y"], captured["yaw"]) == pytest.approx(
        (2.55, 0.0, 0.0)
    )
    explorer.tick()
    clock[0] += 0.2
    bridge.session_state_tick()
    explorer.tick()
    record.assert_called_once()


# -------------------------------------------- the 2 m bound (interpretation 2)


def test_exploration_replans_after_a_bounded_retreat(sim_module, clock):
    """Bound reached below the limit: logged as bounded, then one fresh plan."""
    from test_route_progress import _sim_tick
    from test_tilt_guard import _exploring

    bridge, explorer, _execute, _handle = _exploring(sim_module)
    bridge._tilt_retreat = TiltRetreat()
    _zone_source(explorer.terrain_exclusions)
    for i in range(81):  # 4 m of level track
        clock[0] += 0.05
        _tf(bridge, -1.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    _tf(bridge, 2.55, pitch_deg=-27.0)
    _sim_tick(bridge)
    generation = bridge._goal_generation
    explorer.tick()
    x = 2.55
    for _ in range(100):
        clock[0] += 0.2
        bridge.session_state_tick()
        explorer.tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
        x += bridge.pub_cmd.publish.call_args.args[0].linear.x * 0.2
        _tf(bridge, x, pitch_deg=-20.0)  # off the toe, but not level yet
    assert bridge.tilt_retreat_status(generation) == "bounded"
    assert any(
        "tilt retreat bounded: reached its 2.0 m bound" in l for l in _logged(bridge)
    )
    assert "tilt retreat" not in bridge._nav_failure_reason
    clock[0] += 0.3
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 1


# ------------------------------------------------------------------ minors


def test_admitting_a_retreat_clears_an_outstanding_wedge_escape(sim_module, clock):
    """One motion owner: the wedge escape never shares cmd_vel with a retreat."""
    from test_route_progress import _sim_tick

    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    # An escape left armed on this goal generation.
    bridge._escape_from = (2.5, 0.0)
    bridge._escape_started_at = bridge._escape_progress_at = clock[0]
    clock[0] += 0.05
    _tf(bridge, 2.55, pitch_deg=-27.0)
    bridge.note_link_activity()
    bridge._watchdogs()  # the tilt guard trips; no state tick has run yet
    assert bridge.tilt_retreat_status(generation) == "active"
    assert bridge._escape_from is None
    assert bridge.mode == "recover"
    bridge.pub_cmd.publish.reset_mock()
    bridge.escape_tick()
    assert _twists(bridge) == []


def test_a_recovery_route_retires_the_wedge_escape(sim_module, clock):
    """drone-r3 robot_2 (S:853-860): a level 105 armed the wedge escape, and
    its -0.15 m/s kept going while the replacement FollowPath route drove
    forward. The two fought for 8.7 s around the start pose, and the escape
    then reported "no progress ... against real geometry". One motion owner:
    the replacement route retires the escape, as it does a tilt retreat."""
    from test_tilt_guard import _exploring, _sim_attitude

    bridge, explorer, execute, new_handle = _exploring(sim_module)
    bridge._clear_escape = sim_module.RobotBridge._clear_escape.__get__(bridge)
    _sim_attitude(bridge)
    bridge._finish_goal(
        "failed",
        bridge._goal_generation,
        reason="Failed to make progress; error_code=105",
    )
    assert bridge._escape_from is not None
    explorer.tick()
    explorer.replan_client.call_async.return_value.set_result(
        NS(success=True, message="")
    )
    bridge.pub_cmd.publish.reset_mock()
    execute(3, new_handle())
    assert bridge._escape_from is None
    assert bridge.mode == "nav"
    bridge.pub_cmd.publish.reset_mock()
    bridge.escape_tick()
    assert _twists(bridge) == []


def test_terminal_status_is_never_seen_before_the_terminal_reason(sim_module, clock):
    """A planner reading 'terminal' must also read the terminal failure."""
    import threading

    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock, tilt_deg=29.0)
    seen, readers = [], []

    def read_from_another_thread(_twist):
        reader = threading.Thread(
            target=lambda: seen.append(
                (bridge.tilt_retreat_status(generation), bridge._nav_failure_reason)
            )
        )
        reader.start()
        reader.join(0.2)
        readers.append(reader)

    bridge.pub_cmd.publish.side_effect = read_from_another_thread
    clock[0] += 0.2
    _tf(bridge, 2.54, pitch_deg=-31.0)
    bridge.session_state_tick()
    for reader in readers:
        reader.join(2.0)
    assert seen
    for status, reason in seen:
        if status == "terminal":
            assert "terminal limit during the tilt retreat" in reason
    assert bridge.tilt_retreat_status(generation) == "terminal"


def test_operator_supersession_is_logged_without_an_alert(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    bridge.session_state_tick()
    bridge.drive(0.2, 0.0)
    assert bridge.tilt_retreat_status(generation) == "aborted"
    assert any(
        "tilt retreat stopped: superseded by a new command" in line
        for line in _logged(bridge)
    )
    # Not a fault: nothing for the navigation alert to explain.
    assert bridge._nav_failure_reason is None


# -------------------------------------- other robots' zones (C1, bridge level)


def _zone_from(zones, robot, *centres):
    """Another robot's trip zones, as they arrive on the fleet topic."""
    import json
    import time as real_time

    zones.receive(
        NS(
            data=json.dumps(
                {
                    "mission_id": "mission-1",
                    "robot_id": robot,
                    "zones": [
                        {
                            "frame": "component-a",
                            "center": list(centre),
                            "expires": real_time.time() + 300.0,
                        }
                        for centre in centres
                    ],
                }
            )
        )
    )
    for centre in centres:
        assert any(c[:2] == pytest.approx(centre[:2]) for c in zones.last_projection)


def _exempted(bridge, zones):
    """The published zone centres the bridge's retreat does not enforce."""
    enforced = bridge._tilt_retreat_zones()
    return [
        c[:2]
        for c in zones.last_projection
        if not any(math.dist(c[:2], e) < 1e-6 for e in enforced)
    ]


def _back_out_navigating(bridge, clock, tilt_of):
    generation = bridge._goal_generation
    x = 2.55
    for _ in range(60):
        clock[0] += 0.2
        bridge.session_state_tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
        x += _twists(bridge)[-1].linear.x * 0.2
        _tf(bridge, x, pitch_deg=-tilt_of(x))
    return x


def test_navigate_retreat_stops_at_another_robots_zone_boundary(
    sim_module, monkeypatch, clock
):
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    # r1's zone beside the approach: reach 2.2 m from (0.9, 1.6) meets the
    # track at x = 0.9 + sqrt(2.2² - 1.6²) = 2.41.
    _zone_from(planner.terrain_exclusions, "r1", (0.9, 1.6, 0.2))
    _trip_navigating(bridge, clock)
    generation = bridge._goal_generation
    assert bridge.tilt_retreat_status(generation) == "active"
    x = _back_out_navigating(bridge, clock, lambda x: 20.0)
    assert bridge.tilt_retreat_status(generation) == "bounded"
    assert x == pytest.approx(2.41, abs=0.06)
    assert math.hypot(x - 0.9, 1.6) >= 2.2 - 0.01
    assert any("boundary of another no-go zone" in l for l in _logged(bridge))
    # Only this trip's new zone, 0.3 m ahead of the trip pose, is exempt.
    assert _exempted(bridge, planner.terrain_exclusions) == [pytest.approx((2.85, 0.0))]


def test_navigate_retreat_is_not_stopped_by_its_own_trip_zone(
    sim_module, monkeypatch, clock
):
    """This trip's zone does not stop the robot backing out along its track.

    A zone at (2.3, 0) from an earlier trip at this spot absorbs this trip
    (within DUPLICATE_ZONE_M of its centre, 2.85 m), so it is this trip's
    zone: it does not stop the robot, although the track runs through its
    centre and any other zone there would.
    """
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    _zone_from(planner.terrain_exclusions, "r0", (2.3, 0.0, 0.2))
    _trip_navigating(bridge, clock)
    generation = bridge._goal_generation
    assert bridge.tilt_retreat_status(generation) == "active"
    x = _back_out_navigating(bridge, clock, lambda x: 27.0 - 40.0 * max(0.0, 2.55 - x))
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert x < 2.25


def test_navigate_retreat_is_stopped_by_another_zone_on_its_track(
    sim_module, monkeypatch, clock
):
    """The same zone 1.1 m from this trip's centre is another zone: no retreat."""
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    _zone_from(planner.terrain_exclusions, "r1", (1.75, 0.0, 0.2))
    _trip_navigating(bridge, clock)
    assert bridge.tilt_retreat_status(bridge._goal_generation) is None
    assert any("no-go zone" in l and "no tilt retreat" in l for l in _logged(bridge))


def test_sim_retreat_without_a_no_go_zone_source_does_not_start(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    bridge.objective_planner.terrain_exclusions = None
    _approach_and_trip(bridge, clock)
    assert bridge.tilt_retreat_status(generation) is None
    assert any("no-go zones unavailable" in l for l in _logged(bridge))


# ------------------------------------------- one own zone, explicitly (r1 I1)


def test_two_nearby_zones_exempt_only_the_one_that_absorbed_the_trip(
    sim_module, monkeypatch, clock
):
    """Review r1: zones at x = 2.3 and 3.39, trip at 2.55 (centre 2.85).

    Both lie within DUPLICATE_ZONE_M of this trip's centre; the nearer, 3.39,
    absorbed it and is its own. The one at 2.3 stays enforced: the robot
    stands inside it and backing out would close on its centre, so no
    retreat starts.
    """
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    zones = planner.terrain_exclusions
    _zone_from(zones, "r1", (2.3, 0.0, 0.2), (3.39, 0.0, 0.2))
    _trip_navigating(bridge, clock)
    assert len(zones.last_projection) == 2, "the trip added no zone"
    assert _exempted(bridge, zones) == [pytest.approx((3.39, 0.0))]
    assert bridge.tilt_retreat_status(bridge._goal_generation) is None
    assert any(
        "no tilt retreat" in l and "enters another no-go zone" in l
        for l in _logged(bridge)
    )


def test_the_absorbing_zone_is_exempt_and_the_other_still_enforced(
    sim_module, monkeypatch, clock
):
    """Mirror: 2.31 absorbed the trip; the robot backs out through it, and
    leaves the enforced 3.4 zone outward, as MGG's start-zone rule allows."""
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    zones = planner.terrain_exclusions
    _zone_from(zones, "r1", (2.31, 0.0, 0.2), (3.4, 0.0, 0.2))
    _trip_navigating(bridge, clock)
    generation = bridge._goal_generation
    assert _exempted(bridge, zones) == [pytest.approx((2.31, 0.0))]
    assert bridge.tilt_retreat_status(generation) == "active"
    x = _back_out_navigating(bridge, clock, lambda x: 27.0 - 40.0 * max(0.0, 2.55 - x))
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert x < 2.25


def test_sim_drift_toward_a_zone_stops_before_entering_it(sim_module, clock):
    """Bridge, unicycle-integrated: steering slips at a 20° heading; the zone
    beside the track is never entered, and the last command is a zero."""
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    zone = (2.3, -2.22)  # the review's zone, relative to a trip at 2.55
    bridge.objective_planner.terrain_exclusions.last_projection = ((*zone, 0.2),)
    from test_route_progress import _sim_tick

    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    x, y, yaw = 2.55, 0.0, deg(20.0)
    _tf(bridge, x, y, yaw, pitch_deg=-27.0)
    _sim_tick(bridge)
    assert bridge.tilt_retreat_status(generation) == "active"
    sent, poses = [], []
    for _ in range(40):
        clock[0] += 0.2
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        sent += _twists(bridge)
        if bridge.tilt_retreat_status(generation) != "active":
            break
        command = _twists(bridge)[-1]
        for _ in range(10):  # the steering slips: no turn
            x += command.linear.x * 0.02 * math.cos(yaw)
            y += command.linear.x * 0.02 * math.sin(yaw)
            poses.append((x, y))
        _tf(bridge, x, y, yaw, pitch_deg=-26.0)
    assert bridge.tilt_retreat_status(generation) == "aborted"
    assert any(c.linear.x < 0 for c in sent), "it backed out some way first"
    assert (sent[-1].linear.x, sent[-1].angular.z) == (0.0, 0.0)
    assert poses and min(math.dist(p, zone) for p in poses) > 2.2
    assert "no-go zone" in bridge._nav_failure_reason


# ------------------------- sample publication and continuity (r1 minor)


def test_a_tick_never_steers_on_a_sample_before_its_continuity_check(sim_module, clock):
    """Barrier interleaving: a TF with a 2 m jump is arriving on the ROS
    thread; the 5 Hz tick runs on the state thread at the worst moment, after
    the TF callback has the new sample but before it went through the
    continuity check. The tick must still see only the previous sample, and
    the next one must stop the retreat."""
    import threading

    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    retreat = bridge._tilt_retreat
    steered_on, real_tick, real_record = [], retreat.tick, retreat.record

    def spying_tick(now, sample, **kw):
        steered_on.append(sample)
        return real_tick(now, sample, **kw)

    retreat.tick = spying_tick
    arrived, ticked = threading.Event(), threading.Event()

    def state_thread():
        arrived.wait(5)
        bridge.session_state_tick()
        ticked.set()

    def record_after_the_tick(sample, limit):
        if math.hypot(sample.x - 2.55, sample.y) > 1.0:  # the jumped sample
            arrived.set()
            assert ticked.wait(5)
        return real_record(sample, limit)

    retreat.record = record_after_the_tick
    worker = threading.Thread(target=state_thread)
    worker.start()
    clock[0] += 0.2
    _tf(bridge, 0.5, 1.5, pitch_deg=-26.0)  # a localisation reset
    worker.join(5)
    assert steered_on, "the tick ran in the window"
    assert all(math.hypot(s.x - 0.5, s.y - 1.5) > 1.0 for s in steered_on)
    bridge.pub_cmd.publish.reset_mock()
    clock[0] += 0.05
    bridge.note_link_activity()
    bridge._watchdogs()
    assert bridge.tilt_retreat_status(generation) == "aborted"
    (stop,) = _twists(bridge)
    assert (stop.linear.x, stop.angular.z) == (0.0, 0.0)


# ---------------------------- no projection yet is unavailable (r1 minor)


def test_no_zone_projection_yet_means_unavailable_and_starts_no_retreat(
    sim_module, clock
):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    bridge.objective_planner.terrain_exclusions.last_projection = None
    _approach_and_trip(bridge, clock)
    assert bridge._tilt_retreat_zones() is None
    assert bridge.tilt_retreat_status(generation) is None
    assert any("no-go zones unavailable" in l for l in _logged(bridge))


def test_an_empty_zone_projection_is_known_empty(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    bridge.objective_planner.terrain_exclusions.last_projection = ()
    _approach_and_trip(bridge, clock)
    assert bridge._tilt_retreat_zones() == []
    assert bridge.tilt_retreat_status(generation) == "active"


def test_a_projection_lost_mid_retreat_stops_it(sim_module, clock):
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    assert bridge.tilt_retreat_status(generation) == "active"
    bridge.objective_planner.terrain_exclusions.last_projection = None
    clock[0] += 0.2
    bridge.pub_cmd.publish.reset_mock()
    bridge.session_state_tick()
    assert bridge.tilt_retreat_status(generation) == "aborted"
    (stop,) = _twists(bridge)
    assert (stop.linear.x, stop.angular.z) == (0.0, 0.0)
    assert "no-go zones unavailable" in bridge._nav_failure_reason


def test_the_reviews_exact_two_zone_sequence_exempts_exactly_one(
    sim_module, monkeypatch, clock
):
    """Zones at x = 2.3 and 3.4, trip at 2.55: both 0.55 m from its centre.

    Exactly one, the nearest (ties broken deterministically), is exempt; the
    other is enforced on the track and on the motion alike.
    """
    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    zones = planner.terrain_exclusions
    _zone_from(zones, "r1", (2.3, 0.0, 0.2), (3.4, 0.0, 0.2))
    _trip_navigating(bridge, clock)
    exempt = _exempted(bridge, zones)
    assert len(exempt) == 1
    assert len(bridge._tilt_retreat_zones()) == 1
    generation = bridge._goal_generation
    if exempt[0][0] == pytest.approx(3.4):
        # 2.3 enforced: it stands inside it and would close on its centre.
        assert bridge.tilt_retreat_status(generation) is None
    else:
        # 3.4 enforced: backing out only leaves it.
        x = _back_out_navigating(
            bridge, clock, lambda x: 27.0 - 40.0 * max(0.0, 2.55 - x)
        )
        assert bridge.tilt_retreat_status(generation) == "succeeded"
        assert x < 2.25


# ---------------------- no motion renewed from an unchanged sample (r2 I1)

DROPOUT_ZONE = (2.8, -2.21)  # review r2: the first 0.3 s window clears it


def test_an_unchanged_sample_holds_instead_of_renewing_motion():
    """Review r2's sequence: 20° heading, zone at (2.8, -2.21), TF stops
    after the first command. Re-validating 0.3 s from the old pose would let
    the body, still moving, enter the zone before the stale stop."""
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin_with_zones(retreat, [DROPOUT_ZONE], 2.2, yaw=deg(20.0)) is None
    robot, poses = Robot(yaw=deg(20.0)), [(3.05, 0.0)]
    last = PoseSample(robot.x, robot.y, robot.yaw, deg(27.0), 0.2)
    first = retreat.tick(0.2, last, zones=[DROPOUT_ZONE])
    assert isinstance(first, RetreatCommand) and first.linear < 0
    command, now, steps = first, 0.2, [first]
    while True:
        for _ in range(10):  # the body keeps executing the last command
            robot.apply(command, 0.02)
            poses.append((robot.x, robot.y))
        now += 0.2
        step = retreat.tick(now, last, zones=[DROPOUT_ZONE])  # no new TF
        steps.append(step)
        if isinstance(step, RetreatEnd):
            break
        command = step
    hold = steps[1]
    assert isinstance(hold, RetreatCommand)
    assert (hold.linear, hold.angular) == (0.0, 0.0), "held on the next tick"
    end = steps[-1]
    assert end.outcome == "aborted" and "stale" in end.reason
    assert min(math.dist(p, DROPOUT_ZONE) for p in poses) > 2.2


def test_a_fresh_sample_renews_motion_after_a_hold():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    sample = PoseSample(3.05, 0.0, 0.0, deg(26.0), 0.2)
    assert retreat.tick(0.2, sample).linear < 0
    hold = retreat.tick(0.4, sample)
    assert (hold.linear, hold.angular) == (0.0, 0.0)
    fresher = PoseSample(3.02, 0.0, 0.0, deg(26.0), 0.45)
    assert retreat.tick(0.6, fresher).linear < 0


def test_sim_tf_dropout_beside_a_zone_holds_then_stops_stale(sim_module, clock):
    """Bridge, unicycle-integrated: the review's sequence relative to a trip at
    2.55. After TF stops, the next state tick publishes a zero Twist; the
    body never enters the zone; the retreat ends aborted on staleness."""
    from test_route_progress import _sim_tick

    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    zone = (DROPOUT_ZONE[0] - 0.5, DROPOUT_ZONE[1])
    bridge.objective_planner.terrain_exclusions.last_projection = ((*zone, 0.2),)
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    x, y, yaw = 2.55, 0.0, deg(20.0)
    clock[0] += 0.05
    _tf(bridge, x, y, yaw, pitch_deg=-27.0)
    _sim_tick(bridge)
    assert bridge.tilt_retreat_status(generation) == "active"
    bridge.pub_cmd.publish.reset_mock()
    bridge.session_state_tick()  # the first command; TF stops now
    (command,) = _twists(bridge)
    assert command.linear.x < 0
    poses, state_ticks = [(x, y)], []
    for tick in range(1, 40):  # 20 Hz watchdog; the 5 Hz state tick
        for _ in range(5):
            yaw += command.angular.z * 0.01
            x += command.linear.x * 0.01 * math.cos(yaw)
            y += command.linear.x * 0.01 * math.sin(yaw)
            poses.append((x, y))
        clock[0] += 0.05
        bridge.pub_cmd.publish.reset_mock()
        bridge.note_link_activity()
        bridge._watchdogs()
        if tick % 4 == 0:
            bridge.session_state_tick()
        sent = _twists(bridge)
        if tick % 4 == 0 and not state_ticks:
            state_ticks.append(sent)
        if sent:
            command = sent[-1]
        if bridge.tilt_retreat_status(generation) != "active":
            break
    ((hold,),) = state_ticks
    assert (hold.linear.x, hold.angular.z) == (0.0, 0.0), "held on the next tick"
    assert bridge.tilt_retreat_status(generation) == "aborted"
    assert "stale" in bridge._nav_failure_reason
    assert (command.linear.x, command.angular.z) == (0.0, 0.0)
    assert min(math.dist(p, zone) for p in poses) > 2.2


def test_sim_fresh_tf_at_20_hz_moves_every_state_tick(sim_module, clock):
    """No hold while TF is fresh: every 5 Hz tick drives."""
    bridge, generation, _handle = _sim_route_with_retreat(sim_module)
    _approach_and_trip(bridge, clock)
    x, command, sent_all = 2.55, None, []
    for tick in range(1, 100):
        clock[0] += 0.05
        if command is not None:
            x += command.linear.x * 0.05
        _tf(bridge, x, pitch_deg=-(27.0 - 40.0 * max(0.0, 2.55 - x)))
        bridge.pub_cmd.publish.reset_mock()
        bridge.note_link_activity()
        bridge._watchdogs()
        if tick % 4 == 0:
            bridge.session_state_tick()
            active = bridge.tilt_retreat_status(generation) == "active"
            sent = _twists(bridge)
            if not active:
                break
            (command,) = sent
            sent_all.append(command)
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert sent_all and all(c.linear.x < 0 for c in sent_all), "never held"


# ------------------------------ tilted controller failures (diag-run13 §2)
#
# Run 13 off-2: a Scout climbing out of the hangar at about 11° got Nav2's
# 104 (controller patience exceeded). Tilted past 8°, that is a "tilted
# recovery": a trip zone at its own pose, after which MGG found no admissible
# end and the robot waited 527 s. Operator directive: a tilted ground robot
# backs out along its own track, so these failures get the tilt retreat too.


def _controller_failure(sim_module, bridge, result):
    """Nav2 aborts the active FollowPath goal with ``result``."""
    from test_route_progress import _ImmediateFuture

    bridge.pub_cmd.publish.reset_mock()
    outcome = NS(status=sim_module.GoalStatus.STATUS_ABORTED, result=result)
    bridge._goal_result(
        _ImmediateFuture(outcome), bridge._goal_generation, bridge._goal_handle
    )
    assert bridge.nav_status == "failed"


def _climb(bridge, clock, pitch_deg=11.0):
    """Drive 1.5 m level along +x to 2.0 m, then onto a slope to 2.5 m."""
    from test_route_progress import _sim_tick

    for i in range(31):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    for i in range(1, 11):
        clock[0] += 0.05
        _tf(bridge, 2.0 + 0.05 * i, pitch_deg=-pitch_deg * i / 10.0)
        _sim_tick(bridge)


def _exploring_with_retreat(sim_module):
    from test_tilt_guard import _exploring

    bridge, explorer, _execute, _handle = _exploring(sim_module)
    bridge._tilt_retreat = TiltRetreat()
    _zone_source(explorer.terrain_exclusions)
    return bridge, explorer


@pytest.mark.parametrize("code", [104, 105, 106])
def test_tilted_controller_failure_records_its_zone_backs_out_then_replans(
    sim_module, clock, code
):
    """The off-2 sequence: slope, 104 while tilted, zone, retreat, one replan."""
    bridge, explorer = _exploring_with_retreat(sim_module)
    generation = bridge._goal_generation
    _climb(bridge, clock)
    _controller_failure(sim_module, bridge, NS(error_code=code))
    assert bridge._nav_failure_reason == (
        f"error_code={code}; tilted recovery; replanning"
    )
    explorer.terrain_exclusions.record_trip.assert_called_once()
    assert bridge.tilt_retreat_status(generation) == "active"
    assert bridge.mode == "recover" and bridge._escape_from is None
    lines = _logged(bridge)
    assert any(
        f"tilted recovery (roll 0°, pitch -11°): error_code={code}" in l for l in lines
    )
    assert any(
        "tilt retreat: backing out along its track from tilt 11°" in l for l in lines
    )
    assert not any("skipping wedge escape" in l for l in lines)

    explorer.tick()
    assert explorer.active and explorer.status == "waiting"
    x, x0 = 2.5, 2.5
    for _ in range(100):
        clock[0] += 0.2
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        explorer.tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
        explorer.replan_client.call_async.assert_not_called()
        (command,) = _twists(bridge)
        assert -0.15 <= command.linear.x < 0.0
        x += command.linear.x * 0.2
        _tf(bridge, x, pitch_deg=-11.0 * min(1.0, max(0.0, x - 2.0) / 0.5))
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert x < x0 - 0.3
    assert bridge.mode == "idle"
    # The zone stays for every other purpose: recorded once, never removed.
    explorer.terrain_exclusions.record_trip.assert_called_once()

    clock[0] += 0.3
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 1
    assert explorer.active and explorer.status == "waiting"


def test_tilted_controller_failure_replans_after_a_bounded_retreat(sim_module, clock):
    """Bound reached still tilted but below the limit: replan as after success."""
    from test_route_progress import _sim_tick

    bridge, explorer = _exploring_with_retreat(sim_module)
    generation = bridge._goal_generation
    for i in range(81):  # 4 m, all of it on an 18° slope below the 25° limit
        clock[0] += 0.05
        _tf(bridge, -1.5 + 0.05 * i, pitch_deg=-18.0)
        _sim_tick(bridge)
    _controller_failure(sim_module, bridge, NS(error_code=104))
    assert bridge.tilt_retreat_status(generation) == "active"
    explorer.tick()
    x = 2.5
    for _ in range(100):
        clock[0] += 0.2
        bridge.session_state_tick()
        explorer.tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
        x += bridge.pub_cmd.publish.call_args.args[0].linear.x * 0.2
        _tf(bridge, x, pitch_deg=-18.0)
    assert bridge.tilt_retreat_status(generation) == "bounded"
    clock[0] += 0.3
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 1


def test_a_refused_tilted_retreat_never_moves_and_planner_watchdog_blocks(
    sim_module, clock
):
    """No breadcrumbs: no motion; MGG's endless "no path" ends in blocked."""
    import json
    from concurrent.futures import Future

    from test_route_progress import _sim_tick

    bridge, explorer = _exploring_with_retreat(sim_module)
    generation = bridge._goal_generation
    clock[0] += 0.05
    _tf(bridge, 2.5, pitch_deg=-11.0)  # dropped here: one crumb, no track
    _sim_tick(bridge)
    _controller_failure(sim_module, bridge, NS(error_code=104))
    assert bridge.tilt_retreat_status(generation) is None
    assert bridge.mode == "idle" and bridge._escape_from is None
    lines = _logged(bridge)
    assert any("no tilt retreat: no recorded track" in l for l in lines)
    assert any("skipping wedge escape: roll or pitch exceeds 8°" in l for l in lines)
    explorer.terrain_exclusions.record_trip.assert_called_once()

    request = Future()
    explorer.replan_client.call_async.return_value = request
    explorer.tick()
    clock[0] += 0.3
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    request.set_result(NS(success=True, message=""))
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 3_000_000_000,
                    "state": "waiting",
                    "reason": "planner returned no path; retrying automatically "
                    "in 8.0 s",
                }
            )
        )
    )
    windows = explorer.no_go_retry_max_windows
    assert windows == 8
    for window in range(windows + 1):
        clock[0] += explorer.controller_replan_deadline_s + 0.1
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        explorer.tick()
        assert not [c for c in _twists(bridge) if c.linear.x or c.angular.z]
        if not explorer.active:
            break
        assert explorer.status == "waiting"
    assert not explorer.active and explorer.status == "blocked"
    # The 60-second planner watchdog now tries the existing safe-track escape
    # and explicitly replans once. No track still means no motion, and the
    # unanswered replacement is bounded by the normal recovery deadline.
    assert "replacement path" in explorer.reason
    assert "Planner blocked" in bridge._nav_failure_reason
    assert explorer.replan_client.call_async.call_count == 2


def test_a_level_controller_failure_is_unchanged_by_the_retreat(sim_module, clock):
    """Level 104: the existing recoverable replan, no zone, no retreat."""
    from test_route_progress import _sim_tick

    bridge, explorer = _exploring_with_retreat(sim_module)
    generation = bridge._goal_generation
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    _controller_failure(sim_module, bridge, NS(error_code=104))
    assert bridge._nav_failure_reason == "error_code=104"
    assert bridge.tilt_retreat_status(generation) is None
    assert bridge._escape_from is None and bridge.mode == "idle"
    assert not any("tilt" in l for l in _logged(bridge))
    explorer.tick()
    clock[0] += 0.2
    bridge.pub_cmd.publish.reset_mock()
    bridge.session_state_tick()
    assert not [c for c in _twists(bridge) if c.linear.x or c.angular.z]
    assert explorer.active and explorer.status == "waiting"
    assert explorer.controller_replan_attempts == 1
    explorer.replan_client.call_async.assert_called_once()
    explorer.terrain_exclusions.record_trip.assert_not_called()


@pytest.mark.parametrize(
    "result", [NS(error_code=103), NS(error_code=102), NS(error_msg="TF error")]
)
def test_other_tilted_failures_keep_the_existing_tilted_recovery(
    sim_module, clock, result
):
    """Only 104, 105 and 106 back out; any other tilted failure stays put."""
    bridge, _explorer = _exploring_with_retreat(sim_module)
    generation = bridge._goal_generation
    _climb(bridge, clock)
    _controller_failure(sim_module, bridge, result)
    assert bridge._nav_failure_reason.endswith("tilted recovery; replanning")
    assert bridge.tilt_retreat_status(generation) is None
    assert any(
        "skipping wedge escape: roll or pitch exceeds 8°" in l for l in _logged(bridge)
    )


@pytest.mark.parametrize(
    "reason, stalled",
    [
        ("Controller patience exceeded; error_code=104", True),
        ("error_code=104", True),
        ("Failed to make progress; error_code=105", True),
        ("No valid control; error_code=106", True),
        ("No valid trajectories out of 440", True),
        ("Invalid path; error_code=103", False),
        ("error_code=1040", False),
        ("tilt 27° past the 25° limit (roll 27°, pitch 0°); replanning", False),
        ("no progress along the route for 30 s", False),
        (None, False),
    ],
)
def test_stalled_controller_failures_are_104_105_and_106(reason, stalled):
    from adapters.tilt_retreat import is_stalled_controller_failure

    assert is_stalled_controller_failure(reason) is stalled


# ------------- a tilted controller failure backs out of its own zone (r1b)
#
# Review decision (sd-run13 risk 1): at 11° the tilt-limit success rule
# (15° after 0.3 m) left the robot inside its own zone's planning reach, where
# MGG finds no admissible end. A retreat started by a tilted controller
# failure also needs the robot beyond that reach (the zone radius plus MGG's
# planning footprint, ``zone_reach``) from its own zone's centre, or the 2 m
# bound (bounded). The tilt-limit rule is unchanged.

REACH = 2.2


def begin_clear_of(retreat, own, x=3.05, tilt_deg=11.0, reach=REACH):
    return retreat.begin(
        0.0,
        PoseSample(x, 0.0, 0.0, deg(tilt_deg), 0.0),
        7,
        limit=LIMIT,
        terminal=TERMINAL,
        zones=[],
        zone_reach=reach,
        clear_of=own,
    )


def test_success_waits_until_the_robot_is_beyond_its_own_zones_reach():
    retreat = TiltRetreat()
    straight_track(retreat)
    own = (3.35, 0.0)  # the trip zone, 0.3 m ahead of the robot
    assert begin_clear_of(retreat, own) is None
    robot = Robot()
    _commands, end = run(retreat, robot, lambda r: 11.0)
    assert end.outcome == "succeeded"
    # 3.35 - 2.2 = 1.15: 1.9 m of track, not 0.3 m.
    assert end.retraced_m == pytest.approx(1.9, abs=0.1)
    assert math.dist((robot.x, robot.y), own) > REACH
    assert "clear of its own no-go zone" in end.reason


def test_the_two_metre_bound_before_the_zone_reach_is_bounded():
    retreat = TiltRetreat()
    straight_track(retreat, length=3.0)
    own = (3.35, 0.0)
    assert begin_clear_of(retreat, own, reach=3.0) is None  # needs 2.3 m
    robot = Robot()
    _commands, end = run(retreat, robot, lambda r: 11.0)
    assert end.outcome == "bounded"
    assert end.retraced_m == pytest.approx(RETREAT_PATH_M, abs=0.06)
    assert math.dist((robot.x, robot.y), own) < 3.0


def test_a_robot_already_beyond_its_zones_reach_keeps_the_minimum_retrace():
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin_clear_of(retreat, (9.0, 0.0)) is None
    _commands, end = run(retreat, Robot(), lambda r: 11.0)
    assert end.outcome == "succeeded"
    assert end.retraced_m == pytest.approx(0.3, abs=0.05)


def test_a_tilt_limit_retreat_keeps_its_success_after_0_3_m():
    """No ``clear_of``: the tilt-limit rule, even with its own zone ahead."""
    retreat = TiltRetreat()
    straight_track(retreat)
    assert begin(retreat) is None
    robot = Robot()
    _commands, end = run(retreat, robot, lambda r: 27.0 - 40.0 * max(0.0, 3.05 - r.x))
    assert end.outcome == "succeeded"
    assert end.retraced_m == pytest.approx(0.3, abs=0.05)
    assert "clear of" not in end.reason


def _recorded_zone(zones, robot_zones):
    """A TerrainExclusions whose record_trip adds the zone 0.3 m ahead."""

    def record_trip(pose=None):
        centre = (pose["x"] + 0.3, pose["y"], pose["z"])
        zones.last_trip_zone = centre
        zones.last_projection = tuple(robot_zones) + (centre,)
        return True

    zones.record_trip.side_effect = record_trip


def test_tilted_104_backs_out_beyond_its_own_zones_reach_not_0_3_m(sim_module, clock):
    """The off-2 Scout at 11°: back out 1.9 m to clear the 2.2 m reach."""
    bridge, explorer = _exploring_with_retreat(sim_module)
    _recorded_zone(explorer.terrain_exclusions, ())
    generation = bridge._goal_generation
    _climb(bridge, clock)
    _controller_failure(sim_module, bridge, NS(error_code=104))
    assert bridge.tilt_retreat_status(generation) == "active"
    own = explorer.terrain_exclusions.last_trip_zone[:2]
    assert own == pytest.approx((2.8, 0.0))
    explorer.tick()
    x = 2.5
    for _ in range(150):
        clock[0] += 0.2
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        explorer.tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
        explorer.replan_client.call_async.assert_not_called()
        (command,) = _twists(bridge)
        x += command.linear.x * 0.2
        _tf(bridge, x, pitch_deg=-11.0 * min(1.0, max(0.0, x - 2.0) / 0.5))
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert math.dist((x, 0.0), own) > 2.2, "beyond its own zone's reach"
    assert x < 2.5 - 1.8
    assert any("clear of its own no-go zone" in l for l in _logged(bridge))
    clock[0] += 0.3
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert explorer.controller_replan_attempts == 1


@pytest.mark.parametrize("reach, outcome", [(2.2, "succeeded"), (3.0, "bounded")])
def test_off1_tilt_rising_backs_out_of_own_zone_then_replans(
    sim_module, clock, reach, outcome
):
    """off-1 robot_1: stalled climb, 13-degree rise to -15 pitch, then settles."""
    from test_route_progress import _sim_tick

    bridge, explorer = _exploring_with_retreat(sim_module)
    _recorded_zone(explorer.terrain_exclusions, ())
    explorer.terrain_exclusions.no_go_reach_m = reach
    generation = bridge._goal_generation
    _climb(bridge, clock, pitch_deg=2.0)
    clock[0] += 0.05
    _tf(bridge, 2.5, pitch_deg=-15.0)
    _sim_tick(bridge)
    assert bridge._nav_failure_reason.startswith("tilt rising 13°")
    assert bridge.tilt_retreat_status(generation) == "active"
    explorer.terrain_exclusions.record_trip.assert_called_once()
    own = explorer.terrain_exclusions.last_trip_zone[:2]
    explorer.tick()
    x = 2.5
    for _ in range(150):
        clock[0] += 0.2
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        explorer.tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
        explorer.replan_client.call_async.assert_not_called()
        (command,) = _twists(bridge)
        assert -0.15 <= command.linear.x < 0.0
        x += command.linear.x * 0.2
        _tf(bridge, x, pitch_deg=-11.0)
    assert bridge.tilt_retreat_status(generation) == outcome
    if outcome == "succeeded":
        assert math.dist((x, 0.0), own) > reach
    else:
        assert 2.5 - x == pytest.approx(2.0, abs=0.06)
        assert math.dist((x, 0.0), own) < reach
    assert x < 2.5 - 1.8, "settling tilt alone must not stop at 0.3 m"
    (stop,) = _twists(bridge)
    assert (stop.linear.x, stop.angular.z) == (0.0, 0.0)
    clock[0] += 0.3
    explorer.tick()
    assert explorer.active
    assert explorer.controller_replan_attempts == 1
    explorer.replan_client.call_async.assert_called_once()


def test_tilt_rising_still_refuses_a_track_driven_in_reverse(sim_module, clock):
    from test_route_progress import _sim_tick

    bridge, explorer = _exploring_with_retreat(sim_module)
    _recorded_zone(explorer.terrain_exclusions, ())
    generation = bridge._goal_generation
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 3.0 - 0.05 * i, pitch_deg=-2.0)
        _sim_tick(bridge)
    clock[0] += 0.05
    _tf(bridge, 1.0, pitch_deg=-15.0)
    _sim_tick(bridge)
    assert bridge._nav_failure_reason.startswith("tilt rising 13°")
    assert bridge.tilt_retreat_status(generation) is None
    assert any(
        "no tilt retreat: its recent track was driven in reverse" in line
        for line in _logged(bridge)
    )
    bridge.pub_cmd.publish.reset_mock()
    bridge.session_state_tick()
    assert not any(c.linear.x or c.angular.z for c in _twists(bridge))


def test_a_tilt_limit_trip_still_succeeds_after_0_3_m_with_its_zone_known(
    sim_module, clock
):
    bridge, explorer = _exploring_with_retreat(sim_module)
    _recorded_zone(explorer.terrain_exclusions, ())
    generation = bridge._goal_generation
    from test_route_progress import _sim_tick

    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    clock[0] += 0.05
    _tf(bridge, 2.55, pitch_deg=-27.0)
    _sim_tick(bridge)
    assert bridge.tilt_retreat_status(generation) == "active"
    x, x0 = 2.55, 2.55
    for _ in range(100):
        clock[0] += 0.2
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        if bridge.tilt_retreat_status(generation) != "active":
            break
        x += _twists(bridge)[-1].linear.x * 0.2
        _tf(bridge, x, pitch_deg=-(27.0 - 40.0 * max(0.0, x0 - x)))
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert x0 - x == pytest.approx(0.3, abs=0.06)


def test_navigate_goal_waits_for_a_tilted_104_retreat_then_replans(
    sim_module, monkeypatch, clock
):
    """No Explore session: the objective planner owns the tilted 104."""
    from unittest.mock import patch

    bridge, planner = _navigating(sim_module, monkeypatch, clock)
    client = bridge.node.create_client.return_value
    calls = client.call_async.call_count
    sent = bridge.path_client.send_goal_async.call_count
    generation = bridge._goal_generation
    _climb(bridge, clock)
    _controller_failure(sim_module, bridge, NS(error_code=104))
    assert bridge._nav_failure_reason == ("error_code=104; tilted recovery; replanning")
    assert bridge.tilt_retreat_status(generation) == "active"
    own = planner.terrain_exclusions.last_trip_zone[:2]
    with patch("adapters.exploration.follow_path_goal", return_value=NS()):
        planner.tick()
        worker = planner._recovery_thread
        assert worker is not None and worker.is_alive()
        x = 2.5
        for _ in range(150):
            clock[0] += 0.2
            bridge.pub_cmd.publish.reset_mock()
            bridge.session_state_tick()
            if bridge.tilt_retreat_status(generation) != "active":
                break
            assert client.call_async.call_count == calls, "no plan while backing out"
            x += _twists(bridge)[-1].linear.x * 0.2
            _tf(bridge, x, pitch_deg=-11.0 * min(1.0, max(0.0, x - 2.0) / 0.5))
        assert bridge.tilt_retreat_status(generation) == "succeeded"
        assert math.dist((x, 0.0), own) > 2.2
        worker.join(timeout=5.0)
    assert not worker.is_alive()
    assert client.call_async.call_count == calls + 1
    assert planner._controller_attempts == 1
    # The replacement route is submitted under the recovery's own goal.
    assert bridge.path_client.send_goal_async.call_count == sent + 1
    assert bridge.nav_status == "active"
    assert planner._active_route[0] == bridge._goal_generation


# ---------------- clearance is the robot's actual distance (review r0 P1)
#
# Review r0 P1: success compared progress projected onto the track with the
# clearance distance along it, so a robot sliding 0.2 m sideways (within the
# 0.25 m tracking bound) reported "clear" 2.19 m from an absorbing zone at
# (3.35, 0.5). Success now also needs the robot's own XY distance from its
# zone's centre to reach the zone reach.


def _slide(retreat, reach=REACH, own=(3.35, 0.5), slide_m=0.2):
    """Back out while the body slides toward +y by up to ``slide_m``.

    The tracks turn nothing (``turn_gain`` 0), so the steering never corrects
    the slide, and the body stays ``slide_m`` off its straight track, inside
    the 0.25 m tracking bound. Returns (end, robot).
    """
    straight_track(retreat)
    # The trip at (3.05, 0) was absorbed by an existing zone 0.58 m away,
    # within DUPLICATE_ZONE_M: that zone is its own zone.
    assert begin_clear_of(retreat, own, reach=reach) is None
    robot, now, dt = Robot(), 0.0, 0.2
    while now < 30.0:
        now += dt
        sample = PoseSample(robot.x, robot.y, robot.yaw, deg(11.0), now)
        step = retreat.tick(now, sample)
        if isinstance(step, RetreatEnd):
            return step, robot
        for _ in range(10):
            robot.apply(step, dt / 10, turn_gain=0.0)
            slide = 0.2 * abs(step.linear) * dt / 10
            robot.y = min(slide_m, robot.y + slide)
    raise AssertionError("the retreat never ended")


def test_sliding_off_the_track_is_never_reported_clear_inside_the_reach():
    retreat = TiltRetreat()
    end, robot = _slide(retreat)
    assert robot.y == pytest.approx(0.2), "0.2 m off the track, still tracking"
    assert end.outcome == "succeeded"
    assert "clear of its own no-go zone" in end.reason
    assert math.dist((robot.x, robot.y), (3.35, 0.5)) >= REACH
    # Further along than the 1.86 m the straight track alone needs.
    assert end.retraced_m > 1.87


def test_a_slide_that_keeps_it_inside_until_the_bound_is_bounded():
    # Along the track y = 0 it clears 2.33 m after 1.98 m; 0.2 m to the side,
    # not before 2.01 m, past the 2 m bound.
    retreat = TiltRetreat()
    end, robot = _slide(retreat, reach=2.33)
    assert end.outcome == "bounded"
    assert "clear of" not in end.reason
    assert math.dist((robot.x, robot.y), (3.35, 0.5)) < 2.33


def test_pad_reach_is_per_disc_and_inside_can_retreat_outward():
    from adapters.tilt_retreat import _zone_violation

    pad = [(0.0, 0.0, 2.4)]
    assert _zone_violation([(1.1, 0), (2.0, 0), (2.5, 0)], pad, 1.0) is None
    assert _zone_violation([(3.0, 0), (2.3, 0)], pad, 1.0) == 1
    assert _zone_violation([(1.1, 0), (1.0, 0)], pad, 1.0) == 1
    # Old two-coordinate terrain entries retain their global reach.
    assert _zone_violation([(3.0, 0), (2.3, 0)], [(0.0, 0.0)], 1.0) is None


# ------------------- outward-only escape from its own zone (ground-escape ii)


def _no_path_inside_a_zone(explorer, stamp_ns=3_000_000_000):
    """MGG's PCI answers the replacement request with "no path; retrying"."""
    import json

    explorer.replan_client.call_async.return_value.set_result(
        NS(success=True, message="")
    )
    explorer.terrain_exclusions.robot_inside_zone.return_value = True
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": stamp_ns,
                    "state": "waiting",
                    "reason": "planner returned no path; retrying automatically "
                    "in 8.0 s",
                }
            )
        )
    )


def _drive_retreat(bridge, explorer, clock, generation, x, pitch_of):
    """Follow the bridge's retreat commands along +x until it ends."""
    xs = [x]
    for _ in range(200):
        clock[0] += 0.2
        bridge.pub_cmd.publish.reset_mock()
        bridge.session_state_tick()
        explorer.tick()
        if bridge.tilt_retreat_status(generation) != "active":
            return x, xs
        (command,) = _twists(bridge)
        x += command.linear.x * 0.2
        xs.append(x)
        _tf(bridge, x, pitch_deg=pitch_of(x))
    raise AssertionError("the retreat never ended")


def test_robot_0_backs_out_of_its_own_zone_when_mgg_finds_no_path(sim_module, clock):
    """drone-r3 robot_0 (S:427-575): its tilt retreat ended at once, MGG found
    "no straight departure" from inside its own zone (M:200 on), and it waited
    eight 15 s windows, blocked. Now, when a window ends with MGG still finding
    no path, the robot backs out of its own zone along its own track,
    outward only, before the next window."""
    bridge, explorer = _exploring_with_retreat(sim_module)
    _recorded_zone(explorer.terrain_exclusions, ())
    generation = bridge._goal_generation
    _climb(bridge, clock)
    _controller_failure(sim_module, bridge, NS(error_code=105))
    assert bridge.tilt_retreat_status(generation) == "active"
    own = explorer.terrain_exclusions.last_trip_zone[:2]
    explorer.tick()
    # The tilt stays 5° past its track's for longer than the hold: aborted.
    for _ in range(5):
        clock[0] += 0.2
        _tf(bridge, 2.5, pitch_deg=-16.0)
        bridge.session_state_tick()
    assert bridge.tilt_retreat_status(generation) == "aborted"
    clock[0] += 0.2
    _tf(bridge, 2.5, pitch_deg=-11.0)
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    _no_path_inside_a_zone(explorer)

    clock[0] += explorer.controller_replan_deadline_s + 0.1
    _tf(bridge, 2.5, pitch_deg=-11.0)
    explorer.tick()
    assert bridge.tilt_retreat_status(generation) == "active"
    assert explorer.active and explorer.no_go_retry_windows == 0
    assert any(
        "zone escape: backing out of its own no-go zone" in l for l in _logged(bridge)
    )
    x, xs = _drive_retreat(
        bridge,
        explorer,
        clock,
        generation,
        2.5,
        lambda x: -11.0 * min(1.0, max(0.0, x - 2.0) / 0.5),
    )
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert any("clear of its own no-go zone" in l for l in _logged(bridge))
    assert math.dist((x, 0.0), own) > 2.2
    distances = [math.dist((v, 0.0), own) for v in xs]
    assert all(b >= a - 1e-9 for a, b in zip(distances, distances[1:])), "outward"
    assert explorer.active and explorer.status == "waiting"
    explorer.replan_client.call_async.assert_called_once()  # PCI retries itself


def test_the_zone_escape_never_closes_on_its_own_zone(sim_module, clock):
    """Its track leads back toward its own zone's centre: no escape, no
    motion; the bounded wait for MGG goes on as before."""
    from test_route_progress import _sim_tick

    bridge, explorer = _exploring_with_retreat(sim_module)
    generation = bridge._goal_generation
    for i in range(41):  # driven along -x from 2.5 to 0.5 ...
        clock[0] += 0.05
        _tf(bridge, 2.5 - 0.05 * i, yaw=math.pi)
        _sim_tick(bridge)
    # ... with its own (wedge-like) zone behind it, at 2.0: reversing closes on it.
    explorer.terrain_exclusions.last_trip_zone = (2.0, 0.0, 0.2)
    _zone_source(explorer.terrain_exclusions, [(2.0, 0.0, 0.2)])
    bridge._finish_goal("failed", generation, reason="error_code=104")
    explorer.tick()
    _no_path_inside_a_zone(explorer)
    clock[0] += explorer.controller_replan_deadline_s + 0.1
    _tf(bridge, 0.5, yaw=math.pi)
    bridge.pub_cmd.publish.reset_mock()
    explorer.tick()
    assert bridge.tilt_retreat_status(generation) is None
    assert any("no zone escape" in l for l in _logged(bridge))
    assert explorer.no_go_retry_windows == 1
    bridge.session_state_tick()
    assert not [c for c in _twists(bridge) if c.linear.x or c.angular.z]


def test_a_level_robot_backs_out_of_its_own_wedge_exclusion(sim_module, clock):
    """ground-escape D3 + ii: a wedge exclusion is its own zone too. MGG
    finds no path out of it: it backs out along its track, outward only."""
    from adapters.scouting_exclusions import ScoutingExclusions
    from test_route_progress import _sim_tick

    bridge, explorer = _exploring_with_retreat(sim_module)
    generation = bridge._goal_generation
    for i in range(41):
        clock[0] += 0.05
        _tf(bridge, 0.5 + 0.05 * i)
        _sim_tick(bridge)
    import threading

    exclusions = ScoutingExclusions.__new__(ScoutingExclusions)
    exclusions.lock = threading.RLock()
    exclusions.frame = "r0/odom"
    exclusions.clock = lambda: clock[0]
    exclusions.sites = (((3.0, 0.0, 0.2, 1.0), clock[0] + 300.0),)
    explorer.scouting_exclusions = bridge._scouting_exclusions = exclusions
    explorer.frame = "r0/odom"  # the planning frame, as in simulation
    bridge._finish_goal("failed", generation, reason="error_code=104")
    explorer.tick()
    import json

    explorer.replan_client.call_async.return_value.set_result(
        NS(success=True, message="")
    )
    explorer.terrain_exclusions.robot_inside_zone.return_value = False
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 3_000_000_000,
                    "state": "waiting",
                    "reason": "planner returned no path; retrying automatically "
                    "in 8.0 s",
                }
            )
        )
    )
    clock[0] += explorer.controller_replan_deadline_s + 0.1
    _tf(bridge, 2.5)
    explorer.tick()
    assert bridge.tilt_retreat_status(generation) == "active"
    x, xs = _drive_retreat(bridge, explorer, clock, generation, 2.5, lambda x: 0.0)
    assert bridge.tilt_retreat_status(generation) == "succeeded"
    assert math.dist((x, 0.0), (3.0, 0.0)) >= 1.0
    assert x > 1.5, "stops once clear of the 1.0 m disc, not at the 2 m bound"
