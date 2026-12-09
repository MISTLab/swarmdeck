"""EGO's rate and latency probe, without ROS."""

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

PATH = Path(__file__).parents[2] / "deploy/drone/ego_dds_probe.py"
spec = importlib.util.spec_from_file_location("ego_dds_probe", PATH)
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


def test_corridor_is_two_walls_around_the_drone():
    points = probe.corridor_points(5.0, half_length=2.0, half_width=3.0, height=2.0)
    assert points.dtype == np.float32 and points.shape[1] == 3
    assert set(np.round(np.abs(points[:, 1]), 3)) == {3.0}
    assert points[:, 0].min() >= 3.0 - 1e-6 and points[:, 0].max() <= 7.0 + 1e-6
    assert points[:, 2].min() >= 0.0 and points[:, 2].max() <= 2.0 + 1e-6


def test_packed_cloud_is_12_bytes_per_point():
    points = probe.corridor_points(0.0, half_length=1.0)
    assert len(probe.pack_xyz(points)) == 12 * len(points)


def test_steady_100_hz_commands_are_healthy():
    stats = probe.ArrivalStats()
    for i in range(1000):
        stats.add(10.0 + i * 0.01 + 0.002, 10.0 + i * 0.01)
    summary = stats.summary(10.0)
    assert summary["rate_hz"] == pytest.approx(100.0)
    assert summary["gap_p99_s"] == pytest.approx(0.01)
    assert summary["age_p99_s"] == pytest.approx(0.002)
    assert probe.dds_verdict(summary, bspline_rate_hz=1.0) == []


def test_bursty_late_commands_are_lag():
    stats = probe.ArrivalStats()
    t = 0.0
    for i in range(400):
        t += 0.1 if i % 10 == 0 else 0.015
        stats.add(t, t - 0.05)
    failures = probe.dds_verdict(stats.summary(t), bspline_rate_hz=0.1)
    assert any("rate" in f for f in failures)
    assert any("gap" in f for f in failures)
    assert any("age" in f for f in failures)
    assert any("replan" in f for f in failures)


def test_an_empty_run_is_a_failure_not_a_crash():
    summary = probe.ArrivalStats().summary(10.0)
    assert summary["count"] == 0 and math.isnan(summary["gap_p99_s"])
    assert probe.dds_verdict(summary, bspline_rate_hz=0.0)
