"""Pure parts of the SubT peer bench: body gap, stands, ghost voxels, failure
classification, and the drive that sends every robot its goal. No simulator."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from autonomy.peer_mask import PEER_BODY_PROFILES
from tools import subt_peer_bench as bench


def test_body_gap_is_the_distance_between_chassis_and_zero_on_contact():
    a = bench.rectangle(0, 0, 0, 1.0, 0.8)
    assert bench.body_gap(a, bench.rectangle(2, 0, 0, 1.0, 0.8)) == pytest.approx(1.0)
    # nose to side: a robot turned a quarter is 0.4 + 0.5 from its centre
    turned = bench.rectangle(1.5, 0, math.pi / 2, 1.0, 0.8)
    assert bench.body_gap(a, turned) == pytest.approx(0.6)
    assert bench.body_gap(a, bench.rectangle(0.9, 0, 0, 1.0, 0.8)) == 0.0


def track(points, rate_hz=10.0):
    """``(t, x, y, z, yaw)`` rows through ``(t, x, y, yaw)`` knots."""
    knots = np.array(points, dtype=float)
    t = np.arange(knots[0, 0], knots[-1, 0] + 1e-9, 1 / rate_hz)
    return np.column_stack(
        [
            t,
            np.interp(t, knots[:, 0], knots[:, 1]),
            np.interp(t, knots[:, 0], knots[:, 2]),
            np.zeros(len(t)),
            np.interp(t, knots[:, 0], knots[:, 3]),
        ]
    )


def test_separation_reports_the_least_centre_distance_and_body_gap():
    # head-on along x, both stop 1.5 m apart at t = 5
    a = track([(0, 0, 0, 0), (5, 5, 0, 0), (10, 5, 0, 0)])
    b = track([(0, 11.5, 0, math.pi), (5, 6.5, 0, math.pi), (10, 6.5, 0, math.pi)])
    found = bench.separation(
        {"robot_0": a, "robot_1": b},
        {"robot_0": (1.0, 0.8), "robot_1": (1.0, 0.8)},
        0,
        10,
    )
    assert found["centre_m"] == pytest.approx(1.5, abs=0.01)
    assert found["body_gap_m"] == pytest.approx(0.5, abs=0.01)
    assert not found["contact"]
    touching = track(
        [(0, 11.5, 0, math.pi), (5, 5.9, 0, math.pi), (10, 5.9, 0, math.pi)]
    )
    found = bench.separation(
        {"robot_0": a, "robot_1": touching},
        {"robot_0": (1.0, 0.8), "robot_1": (1.0, 0.8)},
        0,
        10,
    )
    assert found["contact"] and found["body_gap_m"] == 0.0


def test_a_stand_is_five_seconds_in_one_place():
    moved = track(
        [(0, 0, 0, 0), (6, 0, 0, 0), (10, 4, 0, 0), (13, 4, 0, 0), (20, 9, 0, 0)]
    )
    found = bench.stands(moved)
    assert len(found) == 1, "the 3 s stop is no stand"
    begin, end, x, y, _ = found[0]
    assert begin == 0 and end == pytest.approx(6.3, abs=0.2) and (x, y) == (0, 0)


def test_ghost_voxels_are_the_occupied_ones_in_the_body_above_the_floor():
    body = PEER_BODY_PROFILES["bunker"]
    points = np.array(
        [
            (0.0, 0.0, 0.3),  # in the body
            (0.4, 0.3, 0.5),  # in the body
            (0.0, 0.0, -0.15),  # the floor under it
            (1.5, 0.0, 0.3),  # ahead of it
            (0.0, 0.0, 1.5),  # the roof
        ]
    )
    assert bench.voxels_in_body(points, 0.0, 0.0, 0.2, 0.0, body) == 2
    assert bench.voxels_in_body(points[:0], 0.0, 0.0, 0.2, 0.0, body) == 0


def test_a_stop_for_a_peer_is_no_failure_but_a_route_ended_by_them_is():
    stop = (
        "yielding to peer robot_1 (predicted gap 0.90 m < 1.12 m within horizon 2.30 s)"
    )
    ended = f"controller recovery blocked after 7 peer stops without progress: {stop}"
    records = [
        {
            "robot_id": "robot_0",
            "sim_s": 1.0,
            "nav_status": "failed",
            "nav_failure_reason": stop,
        },
        {
            "robot_id": "robot_0",
            "sim_s": 2.0,
            "nav_status": "active",
            "nav_failure_reason": stop,
        },
        {
            "robot_id": "robot_0",
            "sim_s": 3.0,
            "nav_status": "failed",
            "nav_failure_reason": ended,
        },
        {
            "robot_id": "robot_0",
            "sim_s": 4.0,
            "nav_status": "failed",
            "nav_failure_reason": ended,
        },
        {
            "robot_id": "robot_0",
            "sim_s": 99.0,
            "nav_status": "failed",
            "nav_failure_reason": ended,
        },
    ]
    assert bench.failures(records, 0.0, 10.0) == {
        "robot_0": [{"sim_s": 3.0, "reason": ended}]
    }


class FakeTrial(bench.PeerTrial):
    """The drive against a scripted fleet: each robot's navigation status by
    simulated second, and where it is."""

    def __init__(self, goals, statuses, positions, timeout=60.0):
        self.bench = {"goals": goals, "drive_timeout_s": timeout}
        self.args = SimpleNamespace(drive_timeout=180.0)
        self.robots, self.label = sorted(positions), "fake"
        self.statuses, self.positions = statuses, positions
        self.now, self.posted = 100.0, []

    def clock(self):
        return {
            "sim_s": self.now,
            "robots": {r: (self.now, r, *xy) for r, xy in self.positions.items()},
        }

    def fleet(self):
        return [
            {
                "robot_id": r,
                "nav_status": script(self.now - 100.0),
                "nav_failure_reason": "why",
            }
            for r, script in self.statuses.items()
        ]

    def post(self, path, body=None):
        self.posted.append((self.now, path))

    def tick(self, _seconds):
        self.now += 1.0


IDENTITY = {"robot_0": (0.0, 0.0, 0.0, 0.0), "robot_1": (0.0, 0.0, 0.0, 0.0)}


def test_the_drive_sends_every_goal_and_ends_when_all_have_arrived():
    trial = FakeTrial(
        {
            "robot_0": {"x": 5.0, "y": 0.0},
            "robot_1": {"x": 0.0, "y": 0.0, "delay_s": 3.0},
        },
        {
            "robot_0": lambda t: "active" if t < 6 else "succeeded",
            "robot_1": lambda t: (
                "idle" if t < 3 else "active" if t < 9 else "succeeded"
            ),
        },
        {"robot_0": (5.0, 0.0), "robot_1": (0.2, 0.0)},
    )
    drive = trial.drive_in(IDENTITY, sleep=trial.tick)
    assert [(t, p) for t, p in trial.posted] == [
        (100.0, "/api/robot/robot_0/goal"),
        (103.0, "/api/robot/robot_1/goal"),
    ]
    assert drive["robots"]["robot_0"]["ended_sim_s"] == 106.0
    assert drive["robots"]["robot_1"]["ended_sim_s"] == 109.0
    assert all(d["arrived"] and d["goals_sent"] == 1 for d in drive["robots"].values())


def test_a_hold_for_a_peer_is_waited_out_and_an_ended_route_is_sent_again():
    trial = FakeTrial(
        {"robot_0": {"x": 5.0, "y": 0.0}},
        # failed 4 s (a hold), on again, then failed for good from 20 s
        {
            "robot_0": lambda t: (
                "failed"
                if 5 <= t < 9 or 20 <= t < 30
                else "active" if t < 40 else "succeeded"
            )
        },
        {"robot_0": (5.0, 3.0), "robot_1": (0.0, 0.0)},
    )
    drive = trial.drive_in(IDENTITY, sleep=trial.tick)
    sends = [t for t, p in trial.posted if p.endswith("/goal")]
    assert sends == [
        100.0,
        128.0,
    ], "sent again once failed for RESEND_S, not at the hold"
    assert drive["robots"]["robot_0"]["failures"] == [{"sim_s": 128.0, "reason": "why"}]
    assert not drive["robots"]["robot_0"]["arrived"], "succeeded 3 m from the goal"


def test_the_drive_stops_whoever_has_not_arrived_at_the_timeout():
    trial = FakeTrial(
        {"robot_0": {"x": 5.0, "y": 0.0}},
        {"robot_0": lambda t: "active"},
        {"robot_0": (1.0, 0.0), "robot_1": (0.0, 0.0)},
        timeout=10.0,
    )
    drive = trial.drive_in(IDENTITY, sleep=trial.tick)
    assert trial.posted[-1] == (110.0, "/api/robot/robot_0/stop")
    assert drive["robots"]["robot_0"]["nav_status"] == "timeout"
    assert not drive["robots"]["robot_0"]["arrived"]
