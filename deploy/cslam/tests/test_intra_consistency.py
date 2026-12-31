"""Run-13 intra slide and long-path drift regressions in the installed frontend."""

from geometry_msgs.msg import Transform
from nav_msgs.msg import Odometry
from cslam.lidar_handler_node import registration_odom_consistent


def consistent(error, path, covariance=0.0, **kwargs):
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    odom.pose.covariance[0] = covariance
    transform = Transform()
    transform.rotation.w = 1.0
    transform.translation.x = error
    return registration_odom_consistent(odom, odom, transform, path, **kwargs)


SIMULATION = dict(
    translation_floor_m=0.2,
    translation_sigma_per_m=0.001,
    max_translation_error_m=3.0,
)


def test_run13_simulation_floor_slope_and_cap_refuse_slides_keep_good():
    params = SIMULATION
    # Worst good odometry residual, smallest bad residual, and the 3.7m spike.
    assert consistent(0.236573, 109.4261, **params)
    assert not consistent(1.108824, 57.1741, **params)
    assert not consistent(3.699914, 40.5399, **params)
    assert not consistent(1.169172, 141.8479, **params)
    assert not consistent(3.1, 1000.0, **params)
    # Covariance must not defeat the finite simulation cap either.
    assert not consistent(3.1, 1.0, covariance=100.0, **params)


def test_simulation_gate_admits_the_stated_drift_and_refuses_slides_and_aliases():
    """simulation.odometry_drift_percent 0.2, replayed on the installed
    sensor over the bench drives (2026-11-19): the 99th percentile of a
    correct closure's disagreement with odometry, by the path between its
    keyframes. A flat 1 m refused 13 % of them at 400-600 m and 54 % at
    800-1000 m: the closures a robot far from home needs."""
    params = SIMULATION
    for error, path in [(0.28, 150.0), (0.98, 250.0), (1.56, 350.0), (1.87, 500.0),
                        (2.42, 700.0), (2.90, 900.0)]:  # fmt: skip
        assert consistent(error, path, **params), (error, path)
    # Slides along a tunnel (g15-cap1/cap3, fleet6-integ4-r1) and the
    # smallest tile aliases, at the paths they were seen at.
    for error, path in [(1.08, 16.0), (1.18, 54.0), (1.21, 110.0), (1.33, 175.0),
                        (2.55, 247.0), (4.96, 5.0), (5.23, 121.0)]:  # fmt: skip
        assert not consistent(error, path, **params), (error, path)


def test_hardware_has_no_new_translation_cap():
    assert consistent(3.7, 40.54)
    assert consistent(20.0, 1000.0)
