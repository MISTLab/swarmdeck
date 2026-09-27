"""Bounded retracing, not a guessed straight-line escape from an obstacle."""

import math
import pytest
from adapters.drone_retreat import BreadcrumbRetreat


def prepared():
    r = BreadcrumbRetreat()
    for i in range(21):
        r.record(i * 0.1, (i * 0.05, 0, 1.2), safe=True)
    return r


def test_retreat_retraces_at_most_a_metre_in_small_steps():
    r = prepared()
    assert r.begin(2.0, (1, 0, 1.2), 7)
    pos = (1, 0, 1.2)
    assert r.tick(2.1, pos, 7, 2.1, False) == pos  # initial hover
    distance = 0.0
    for i in range(100):
        now = 2.4 + i * 0.1
        target = r.tick(now, pos, 7, now, False)
        if target is None:
            break
        assert math.dist(pos, target) <= 0.200001
        distance += math.dist(pos, target)
        pos = target
    assert r.done
    assert r.reason is None
    assert 0.5 <= distance <= 1.000001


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


def test_each_command_is_within_point_two_metres_of_actual_odometry():
    r = BreadcrumbRetreat()
    for i in range(5):
        r.record(i * 0.1, (i * 0.2, 0, 1.2), safe=True)
    pos = (1.0, 0, 1.2)
    assert r.begin(0.8, pos, 1)
    target = r.tick(1.2, (0.85, 0, 1.2), 1, 1.2, False)
    assert math.dist((0.85, 0, 1.2), target) <= 0.2 + 1e-9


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
