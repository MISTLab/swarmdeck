"""Bounded retracing, not a guessed straight-line escape from an obstacle."""

import math
import pytest
from adapters.drone_retreat import (
    BRAKE_MAX_S,
    RETREAT_CORRIDOR_M,
    RETREAT_LOOKAHEAD_M,
    BreadcrumbRetreat,
)


def on_corridor(r, point, tolerance=1e-6):
    """`point` lies on the retreat's recorded corridor."""
    corridor = [r.start, *r.targets]
    for a, b in zip(corridor, corridor[1:]):
        ab = [y - x for x, y in zip(a, b)]
        n = sum(v * v for v in ab)
        t = 0.0 if n == 0 else sum((p - x) * v for p, x, v in zip(point, a, ab)) / n
        t = min(1.0, max(0.0, t))
        if math.dist(point, [x + v * t for x, v in zip(a, ab)]) <= tolerance:
            return True
    return False


def from_corridor(r, point):
    """`point`'s distance from the retreat's recorded corridor."""
    corridor = [r.start, *r.targets]
    best = math.inf
    for a, b in zip(corridor, corridor[1:]):
        ab = [y - x for x, y in zip(a, b)]
        n = sum(v * v for v in ab)
        t = 0.0 if n == 0 else sum((p - x) * v for p, x, v in zip(point, a, ab)) / n
        t = min(1.0, max(0.0, t))
        best = min(best, math.dist(point, [x + v * t for x, v in zip(a, ab)]))
    return best


def fly(r, pos, now, *, until, speed_of=None, dt=0.01, tick_s=0.1, track=None):
    """The sim's position loop (1 /s, velocity loop 3 /s) following each
    setpoint, the retreat ticked every tick_s: (pos, now, setpoints).
    `track`, a list, receives every simulated position."""
    velocity = [0.0, 0.0, 0.0]
    setpoints, target, next_tick = [], None, now
    while now < until:
        if track is not None:
            track.append(pos)
        if now >= next_tick - 1e-9:
            speed = math.hypot(*velocity) if speed_of is None else speed_of(now)
            target = r.tick(now, pos, 7, now, False, speed=speed)
            next_tick += tick_s
            if target is None:
                break
            setpoints.append((pos, target))
        wanted = [t - p for t, p in zip(target, pos)]
        velocity = [v + 3.0 * (w - v) * dt for v, w in zip(velocity, wanted)]
        pos = tuple(p + v * dt for p, v in zip(pos, velocity))
        now += dt
    return pos, now, setpoints


def prepared():
    r = BreadcrumbRetreat()
    for i in range(21):
        r.record(i * 0.1, (i * 0.05, 0, 1.2), safe=True)
    return r


def test_retreat_retraces_at_most_a_metre_along_the_recorded_corridor():
    r = prepared()
    assert r.begin(2.0, (1, 0, 1.2), 7)
    pos, now, setpoints = fly(r, (1, 0, 1.2), 2.0, until=12.0)
    assert r.done and r.reason is None
    assert pos[0] == pytest.approx(0.0, abs=0.1)  # 1 m back, no farther
    for flown_from, target in setpoints:
        assert on_corridor(r, target)
        assert math.dist(flown_from, target) <= RETREAT_LOOKAHEAD_M + 0.02


def bent():
    """The review's corridor: flown down from (0, 0.5) to the corner at
    (0, 0), then out along +x to (0.25, 0), where the retreat begins."""
    r = BreadcrumbRetreat()
    points = [(0.0, 0.5 - 0.05 * i, 1.2) for i in range(11)]
    points += [(0.05 * i, 0.0, 1.2) for i in range(1, 6)]
    for i, point in enumerate(points):
        r.record(i * 0.1, point, safe=True)
    assert r.begin(1.6, (0.25, 0.0, 1.2), 7)
    return r


def test_the_lookahead_never_cuts_a_bend_through_unflown_space():
    """Review r0 #1: the carrot 0.5 m along the corridor was (0, 0.25), and
    the straight flight to it from (0.25, 0) cut the corner through space
    the drone never flew. Each commanded motion, from where the drone is to
    its setpoint, now stays on the corridor, and so does the flight."""
    r = bent()
    track = []
    _pos, _now, setpoints = fly(r, (0.25, 0.0, 1.2), 1.6, until=12.0, track=track)
    assert r.done and r.reason is None
    for flown_from, target in setpoints:
        for k in range(21):
            q = [a + (b - a) * k / 20 for a, b in zip(flown_from, target)]
            assert from_corridor(r, q) <= RETREAT_CORRIDOR_M + 1e-9
    assert max(from_corridor(r, q) for q in track) <= 0.06
    # It still reaches the far end of the corridor.
    assert track[-1][1] == pytest.approx(0.5, abs=0.1)


def test_one_metre_takes_about_three_seconds():
    """diag-drone4 §2: a 0.2 m carrot towards the next crumb crawled at
    0.1 m/s, and 1 m missed the 8 s deadline in the tunnel."""
    r = prepared()
    assert r.begin(2.0, (1, 0, 1.2), 7)
    assert r.length_m == pytest.approx(1.0)
    _pos, now, _ = fly(r, (1, 0, 1.2), 2.0, until=12.0)
    assert r.done and r.reason is None
    assert now - 2.0 <= 4.0


def test_the_deadline_scales_with_the_corridor():
    long, short = prepared(), BreadcrumbRetreat()
    for i in range(9):
        short.record(i * 0.1, (0.6 + i * 0.05, 0, 1.2), safe=True)
    assert long.begin(2.0, (1, 0, 1.2), 7) and short.begin(0.9, (1, 0, 1.2), 7)
    assert short.length_m == pytest.approx(0.4)
    assert short.deadline_s < long.deadline_s
    assert long.deadline_s == pytest.approx(6.0)


def approach_at_speed(r, speed=2.0):
    """Crumbs of a drone flying +x at `speed` up to x = 0."""
    for i in range(101):
        r.record(i * 0.01, (-2.0 + i * 0.02, 0.0, 1.2), safe=True)
    return 1.0


def test_a_retreat_at_speed_brakes_then_retraces_the_overshoot():
    """diag-drone4 §2: at 1.2-2.4 m/s the drone overshot its hold by
    0.3-0.5 m and the retreat stopped at once, "left the recorded corridor".
    It now holds until the drone has stopped, recording the overshoot, and
    retraces from where it stopped."""
    r = BreadcrumbRetreat()
    now = approach_at_speed(r)
    r.brake(now, (0.0, 0.0, 1.2), 7)
    overshoot = [
        (now + 0.02 * k, (0.04 * k - 0.001 * k * k, 0.0, 1.2)) for k in range(1, 21)
    ]
    for t, pos in overshoot:
        r.record(t, pos, safe=True)  # still recording while braking
        assert r.tick(t, pos, 7, t, False, speed=1.0) == (0.0, 0.0, 1.2)
    t, stopped = overshoot[-1][0] + 0.02, overshoot[-1][1]
    assert stopped[0] == pytest.approx(0.4)
    target = r.tick(t, stopped, 7, t, False, speed=0.1)
    assert target is not None and r.active and not r.braking
    assert target[0] < stopped[0] and on_corridor(r, target)
    # The corridor runs back through the overshoot, 1 m from where it stopped.
    assert any(0.0 < p[0] < 0.4 for p in r.targets)
    assert r.targets[-1][0] == pytest.approx(-0.6, abs=0.03)
    pos, _now, _ = fly(r, stopped, t, until=t + 10.0)
    assert r.done and r.reason is None
    assert pos[0] == pytest.approx(-0.6, abs=0.1)


def test_braking_is_bounded():
    r = BreadcrumbRetreat()
    now = approach_at_speed(r)
    r.brake(now, (0.0, 0.0, 1.2), 7)
    assert r.tick(
        now + BRAKE_MAX_S - 0.05, (0.0, 0.0, 1.2), 7, now + 1.9, False, speed=0.5
    ) == ((0.0, 0.0, 1.2))
    later = now + BRAKE_MAX_S + 0.05
    target = r.tick(later, (0.0, 0.0, 1.2), 7, later, False, speed=0.5)
    assert target is not None and not r.braking
    # Speed unknown: braking until the bound too.
    r = BreadcrumbRetreat()
    now = approach_at_speed(r)
    r.brake(now, (0.0, 0.0, 1.2), 7)
    assert r.tick(now + 0.5, (0.0, 0.0, 1.2), 7, now + 0.5, False) == (0.0, 0.0, 1.2)


def test_braking_still_stops_for_staleness_owner_and_contact():
    for args in [
        dict(generation=8, odom_at=1.1, contact=False),
        dict(generation=7, odom_at=0.0, contact=False),
    ]:
        r = BreadcrumbRetreat()
        now = approach_at_speed(r)
        r.brake(now, (0.0, 0.0, 1.2), 7)
        assert (
            r.tick(
                1.1,
                (0.0, 0.0, 1.2),
                args["generation"],
                args["odom_at"],
                False,
                speed=1.0,
            )
            is None
        )
        assert r.done and r.reason
    r = BreadcrumbRetreat()
    now = approach_at_speed(r)
    r.brake(now, (0.0, 0.0, 1.2), 7)
    assert r.tick(1.1, (0.1, 0, 1.2), 7, 1.1, True, speed=1.0) is not None
    assert r.tick(2.2, (0.1, 0, 1.2), 7, 2.2, True, speed=0.0) is None
    assert r.reason == "persistent contact"


def test_nothing_is_recorded_while_retracing():
    r = prepared()
    assert r.begin(2.0, (1, 0, 1.2), 7)
    before = list(r.history)
    r.record(2.1, (0.5, 0.0, 1.2), safe=True)
    assert list(r.history) == before


def test_a_vertical_escape_climbs_straight_up_and_completes():
    r = BreadcrumbRetreat()
    r.begin_vertical(5.0, (1.0, 2.0, 1.1), 1.6, 7)
    assert r.active and r.kind == "vertical"
    pos, _now, setpoints = fly(r, (1.0, 2.0, 1.1), 5.0, until=15.0)
    assert r.done and r.reason is None
    assert pos[2] == pytest.approx(1.6, abs=0.1)
    assert all(t[:2] == (1.0, 2.0) for _p, t in setpoints)


@pytest.mark.parametrize("case", ["stale", "owner", "stalled", "deadline"])
def test_retreat_aborts_instead_of_blindly_pushing(case):
    r = prepared()
    assert r.begin(2.0, (1, 0, 1.2), 7)
    now = {"stalled": 4.1, "deadline": 10.1}.get(case, 2.5)
    target = r.tick(
        now,
        (1, 0, 1.2),
        8 if case == "owner" else 7,
        1.0 if case == "stale" else now,
        False,
    )
    assert target is None and r.done and r.reason


def test_denied_without_a_recent_continuous_safe_corridor():
    for records in [
        [],
        [(0, (0, 0, 1), True)],
        [(1.9, (0, 0, 1), False)],
        [(1.9, (3, 0, 1), True)],
    ]:
        r = BreadcrumbRetreat()
        for now, pos, safe in records:
            r.record(now, pos, safe=safe)
        assert not r.begin(2.0, (1, 0, 1.2), 7)
        assert r.done and r.reason


def test_a_drone_near_the_corridor_is_commanded_along_it_within_the_fixed_bound():
    r = BreadcrumbRetreat()
    for i in range(5):
        r.record(i * 0.1, (i * 0.2, 0, 1.2), safe=True)
    assert r.begin(0.8, (1.0, 0, 1.2), 1)
    pos = (0.85, 0.05, 1.2)
    target = r.tick(1.2, pos, 1, 1.2, False)
    assert target is not None and on_corridor(r, target)
    for k in range(21):
        q = [a + (b - a) * k / 20 for a, b in zip(pos, target)]
        assert from_corridor(r, q) <= RETREAT_CORRIDOR_M + 1e-9


def test_a_drone_off_its_flown_path_by_more_than_the_bound_is_not_retraced():
    """Review r1 #1 (the controller's ruling): the tolerance is fixed at
    RETREAT_CORRIDOR_M (at most 0.06 m), never widened to the drone's own
    offset; 0.10 m off the flown path, the retreat stops and the bridge
    falls back (a checked climb, or a replan from the hover)."""
    assert RETREAT_CORRIDOR_M <= 0.06
    r = BreadcrumbRetreat()
    for i in range(5):
        r.record(i * 0.1, (i * 0.2, 0, 1.2), safe=True)
    assert r.begin(0.8, (1.0, 0, 1.2), 1)
    assert r.tick(1.2, (0.85, 0.1, 1.2), 1, 1.2, False) is None
    assert r.done and r.reason == "left the recorded corridor"


def test_a_drone_off_the_corridor_stops_the_retreat():
    r = prepared()
    assert r.begin(2.0, (1, 0, 1.2), 7)
    assert r.tick(2.3, (0.8, 0.35, 1.2), 7, 2.3, False) is None
    assert r.reason == "left the recorded corridor"


def test_unsafe_odometry_is_a_barrier_not_a_shortcut_between_safe_crumbs():
    r = BreadcrumbRetreat()
    for i in range(19, 28):
        r.record(i * 0.1, (i * 0.1, 0, 1.2), safe=i not in (21, 22))
    assert r.begin(2.8, (2.8, 0, 1.2), 1)
    assert min(p[0] for p in r.targets) >= 2.3 - 1e-9
    assert min(p[0] for p in r.targets) == pytest.approx(2.3)


def test_only_persistent_contact_aborts_and_a_transient_tick_resets_the_clock():
    r = prepared()
    assert r.begin(2.0, (1, 0, 1.2), 7)
    assert r.tick(3.2, (0.9, 0, 1.2), 7, 3.2, True) is not None
    assert r.tick(3.4, (0.85, 0, 1.2), 7, 3.4, False) is not None
    assert r.tick(4.0, (0.8, 0, 1.2), 7, 4.0, True) is not None
    assert r.tick(4.9, (0.7, 0, 1.2), 7, 4.9, True) is not None
    assert r.tick(5.01, (0.65, 0, 1.2), 7, 5.01, True) is None
    assert r.done and r.reason == "persistent contact"


def test_hover_refreshes_the_last_safe_crumb_without_erasing_its_anchor():
    r = BreadcrumbRetreat()
    r.record(0.0, (1.0, 0, 1.2), safe=True)
    r.record(6.0, (1.01, 0, 1.2), safe=True)
    assert list(r.history) == [(6.0, (1.0, 0, 1.2))]
    # A short subsequent move can retreat to that freshly observed hover.
    assert r.begin(6.1, (1.4, 0, 1.2), 1)
    assert r.targets[-1] == pytest.approx((1.0, 0, 1.2))
