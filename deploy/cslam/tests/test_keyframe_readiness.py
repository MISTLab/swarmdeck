"""Exercise the installed lidar's first-frame readiness path, per topic."""

from collections import deque
from types import SimpleNamespace as NS

import pytest
from cslam.lidar_handler_node import LidarHandler


@pytest.mark.parametrize(
    "odom,cloud,consumed", [(2, 2, False), (3, 1, False), (3, 2, True)]
)
def test_first_keyframe_waits_for_three_odometry_and_two_cloud_readers(
    odom, cloud, consumed
):
    handler = NS(
        nb_local_keyframes=0,
        params={
            "frontend.keyframe_odom_min_subscribers": 3,
            "frontend.keyframe_pointcloud_min_subscribers": 2,
            "evaluation.enable_gps_recording": False,
        },
        keyframe_odom_publisher=NS(get_subscription_count=lambda: odom),
        keyframe_pointcloud_publisher=NS(get_subscription_count=lambda: cloud),
        received_data=deque([(None, None)]),
        generate_new_keyframe=lambda _: False,
    )
    LidarHandler.process_new_sensor_data(handler)
    assert (not handler.received_data) == consumed
