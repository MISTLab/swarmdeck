"""Exercise the installed TEASER/ICP path, including its optional evidence."""

import numpy as np
import open3d

from cslam.lidar_pr.icp_utils import compute_transform


def test_successful_registration_reports_fitness_inliers_and_measured_transform():
    cloud = open3d.geometry.PointCloud()
    cloud.points = open3d.utility.Vector3dVector(
        np.random.default_rng(31).uniform(-2, 2, (300, 3))
    )
    diagnostics = {}
    transform, success = compute_transform(
        cloud, cloud, 0.2, 18, 0.4, diagnostics=diagnostics
    )
    assert success
    assert diagnostics["inliers"] > 18
    assert diagnostics["fitness"] > 0.99
    assert (
        np.linalg.norm(
            [transform.translation.x, transform.translation.y, transform.translation.z]
        )
        < 1e-5
    )
    assert abs(abs(transform.rotation.w) - 1.0) < 1e-5
