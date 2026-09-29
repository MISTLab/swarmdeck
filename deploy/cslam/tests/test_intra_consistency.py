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


def test_run13_simulation_floor_slope_and_cap_refuse_slides_keep_good():
    params = dict(
        translation_floor_m=0.2,
        translation_sigma_per_m=0.002,
        max_translation_error_m=1.0,
    )
    # Worst good odometry residual, smallest bad residual, and the 3.7m spike.
    assert consistent(0.236573, 109.4261, **params)
    assert not consistent(1.108824, 57.1741, **params)
    assert not consistent(3.699914, 40.5399, **params)
    assert not consistent(1.169172, 141.8479, **params)
    assert not consistent(1.1, 1000.0, **params)
    # Covariance must not defeat the finite simulation cap either.
    assert not consistent(1.1, 1.0, covariance=100.0, **params)


def test_hardware_has_no_new_translation_cap():
    assert consistent(3.7, 40.54)
    assert consistent(20.0, 1000.0)
