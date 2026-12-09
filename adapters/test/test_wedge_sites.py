"""Geometry-wedged sites of a ground robot, fed back to its own MGG.

drone-r3 robot_2 (S:829-872): three "Failed to make progress" within 5 cm at
(24.6, -21.5), and MGG sent 19-, 20- and 40-pose paths through the same
place each time (M:1450, 1506, 1581) until the movement budget ran out.
Supervisor ruling (ground-escape D3): a second physical no-progress failure
within 1.0 m and 300 s excludes the site from this robot's exploration only
(``scouting_exclusions``), a 1.0 m reach disc 0.5 m ahead, for 300 s, at
most 3 per robot; never shared with other robots, never a terrain zone.
"""

from __future__ import annotations

import math
import time
from concurrent.futures import Future
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from adapters.wedge_sites import (
    WEDGE_EXCLUSION_AHEAD_M,
    WEDGE_EXCLUSION_MAX,
    WEDGE_EXCLUSION_REACH_M,
    WEDGE_EXCLUSION_TTL_S,
    WEDGE_SITE_RADIUS_M,
    WEDGE_SITE_WINDOW_S,
    WedgeSites,
)


def test_the_parameters_are_the_supervisors():
    assert WEDGE_SITE_RADIUS_M == 1.0
    assert WEDGE_SITE_WINDOW_S == 300.0
    assert WEDGE_EXCLUSION_REACH_M == 1.0
    assert WEDGE_EXCLUSION_AHEAD_M == 0.5
    assert WEDGE_EXCLUSION_TTL_S == 300.0
    assert WEDGE_EXCLUSION_MAX == 3


def test_a_second_failure_at_one_site_is_a_wedge():
    sites = WedgeSites()
    assert not sites.failed(0.0, 24.63, -21.52)
    assert sites.failed(21.0, 24.61, -21.48)
    # That site is spent: the next failure there starts a new count.
    assert not sites.failed(43.0, 24.60, -21.48)


def test_failures_far_apart_or_long_ago_are_not_one_wedge():
    sites = WedgeSites()
    assert not sites.failed(0.0, 0.0, 0.0)
    assert not sites.failed(1.0, 1.01, 0.0)
    assert not sites.failed(400.0, 1.01, 0.0)  # 399 s after the last one there


def test_the_memory_is_bounded():
    sites = WedgeSites()
    for i in range(100):
        assert not sites.failed(float(i), 10.0 * i, 0.0)
    assert len(sites.recent) <= 16


# ------------------------------------------------------ exploration wiring


def _rig(monkeypatch, now, robot_type="bunker"):
    from adapters.test.test_exploration import _start_with_path, rig

    bridge, explorer = rig()
    bridge.id = "robot_2"
    bridge.robot_type = robot_type
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    _start_with_path(explorer)
    explorer.replan_client.call_async.side_effect = lambda _request: Future()
    explorer.scouting_exclusions = Mock()
    explorer.scouting_exclusions.record_failed_site.return_value = True
    pose = {"x": 41.1, "y": -22.5, "z": 0.12, "yaw": -math.pi / 2}
    bridge._route_progress_pose = lambda _frame: dict(pose)
    return bridge, explorer, pose


def _fail(bridge, explorer, now, stamp, reason):
    from adapters.test.test_exploration import path

    bridge._nav_failure_reason = reason
    bridge.nav_status = "failed"
    explorer.tick()
    if explorer.active and math.isfinite(explorer.controller_replan_due):
        now[0] = max(now[0], explorer.controller_replan_due)
        explorer.tick()
    if explorer.active and explorer.pending is not None:
        explorer.pending.set_result(NS(success=True, message=""))
        explorer.on_path(path(stamp=stamp))
        assert explorer.status == "exploring"


STALL = "Failed to make progress; error_code=105"


def test_robot_2s_second_failure_excludes_the_wedge_from_its_exploration(
    monkeypatch,
):
    now = [50.0]
    bridge, explorer, pose = _rig(monkeypatch, now)
    record = explorer.scouting_exclusions.record_failed_site
    _fail(bridge, explorer, now, 3, STALL)
    record.assert_not_called()
    now[0] += 21.0
    pose["x"] -= 0.02
    _fail(bridge, explorer, now, 4, STALL)
    record.assert_called_once()
    (point, reach, frame, ttl), kwargs = record.call_args
    assert point == pytest.approx((41.08, -23.0, 0.12))
    assert reach == WEDGE_EXCLUSION_REACH_M
    assert frame == explorer.frame
    assert ttl == WEDGE_EXCLUSION_TTL_S
    assert kwargs == {"limit": WEDGE_EXCLUSION_MAX}
    assert explorer.active


def test_the_route_progress_watchdogs_no_progress_counts_too(monkeypatch):
    now = [50.0]
    bridge, explorer, _pose = _rig(monkeypatch, now)
    reason = "no progress along the route for 20 s"
    _fail(bridge, explorer, now, 3, reason)
    _fail(bridge, explorer, now, 4, reason)
    explorer.scouting_exclusions.record_failed_site.assert_called_once()


@pytest.mark.parametrize(
    "reason",
    [
        "Failed to make progress; error_code=105; tilted recovery; replanning",
        "yielding to peer robot_1 (1.30 m ahead; stop distance 1.36 m)",
        "error_code=104",
    ],
)
def test_tilts_peers_and_controller_rejections_are_no_wedge(monkeypatch, reason):
    now = [50.0]
    bridge, explorer, _pose = _rig(monkeypatch, now)
    _fail(bridge, explorer, now, 3, reason)
    _fail(bridge, explorer, now, 4, reason)
    explorer.scouting_exclusions.record_failed_site.assert_not_called()


def test_failures_two_metres_apart_are_no_wedge(monkeypatch):
    now = [50.0]
    bridge, explorer, pose = _rig(monkeypatch, now)
    _fail(bridge, explorer, now, 3, STALL)
    pose["y"] -= 2.0
    _fail(bridge, explorer, now, 4, STALL)
    explorer.scouting_exclusions.record_failed_site.assert_not_called()


@pytest.mark.parametrize("robot_type", ["drone", "iridia_drone"])
def test_a_drone_records_no_ground_wedge(monkeypatch, robot_type):
    now = [50.0]
    bridge, explorer, _pose = _rig(monkeypatch, now, robot_type=robot_type)
    _fail(bridge, explorer, now, 3, STALL)
    _fail(bridge, explorer, now, 4, STALL)
    explorer.scouting_exclusions.record_failed_site.assert_not_called()
