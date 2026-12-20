import json
import uuid

import numpy as np
import pytest

from autonomy.capture_providers import (
    CAPTURE_PROVIDER_SPECS,
    CaptureClock,
    CaptureGeometry,
    CaptureProvenance,
    CovarianceProvenance,
    RawCaptureMetadata,
    capture_provider,
    endpoint_preserving_sample,
)
from autonomy.contracts import (
    Calibration,
    DeskewStatus,
    IDENTITY_SE3,
    KeyframeId,
    RayReturnSemantics,
)


def key(seq=0):
    return KeyframeId("robot_0", str(uuid.uuid4()), seq)


def calibration():
    return Calibration(
        "calibration:v1",
        "robot_0/lidar",
        "x-forward/y-left/z-up",
        (),
        "none",
        (),
        IDENTITY_SE3,
    )


def provenance(keyframe, provider, geometry, *, start=10, end=10, transform=10):
    spec = CAPTURE_PROVIDER_SPECS[provider]
    source_contract = (
        spec.registered_source_contract
        if geometry is CaptureGeometry.REGISTERED_CLOUD
        else spec.raw_source_contract
    )
    return CaptureProvenance(
        keyframe,
        geometry,
        start,
        end,
        transform,
        spec.clock,
        keyframe.session_id,
        True,
        source_contract=source_contract,
    )


def make_capture(provider, evidence, covariance=None):
    return capture_provider(provider).capture(
        evidence.keyframe_id,
        evidence,
        calibration(),
        IDENTITY_SE3,
        covariance,
    )


def test_provider_selection_is_explicit_and_validated():
    assert capture_provider().spec.name == "unknown"
    assert capture_provider(" Simulation ").spec.name == "simulation"
    with pytest.raises(ValueError, match="valid providers"):
        capture_provider("automatic")


def test_simulation_raw_tick_preserves_first_return_and_no_deskew_needed():
    item = provenance(key(), "simulation", CaptureGeometry.RAW_RAY_CAPTURE)
    capture = make_capture("simulation", item)
    assert capture.capture_start_ns == capture.capture_end_ns == 10
    assert capture.ray_return_semantics is RayReturnSemantics.FIRST_RETURN
    assert capture.deskew_status is DeskewStatus.NOT_REQUIRED


def test_provider_name_alone_never_qualifies_a_slam_keyframe_cloud():
    keyframe = key()
    item = CaptureProvenance.unqualified(keyframe, 10)
    capture = make_capture("simulation", item)
    assert capture.ray_return_semantics is RayReturnSemantics.UNKNOWN
    assert capture.deskew_status is DeskewStatus.UNKNOWN


@pytest.mark.parametrize("provider", ["superodometry", "fast_livo2"])
def test_hardware_raw_first_returns_remain_unqualified_without_deskew(provider):
    item = provenance(
        key(), provider, CaptureGeometry.RAW_RAY_CAPTURE, start=10, end=20, transform=20
    )
    capture = make_capture(provider, item)
    assert capture.ray_return_semantics is RayReturnSemantics.FIRST_RETURN
    assert capture.deskew_status is DeskewStatus.NOT_DESKEWED


def test_fast_livo_registered_cloud_is_deskewed_but_not_a_first_return_set():
    item = provenance(
        key(),
        "fast_livo2",
        CaptureGeometry.REGISTERED_CLOUD,
        start=10,
        end=20,
        transform=20,
    )
    capture = make_capture("fast_livo2", item)
    assert capture.deskew_status is DeskewStatus.DESKEWED
    assert capture.ray_return_semantics is RayReturnSemantics.UNKNOWN


def test_raw_capture_requires_one_origin_before_preserving_return_semantics():
    item = provenance(key(), "simulation", CaptureGeometry.RAW_RAY_CAPTURE)
    item = CaptureProvenance(
        item.keyframe_id,
        item.geometry,
        item.capture_start_ns,
        item.capture_end_ns,
        item.transform_timestamp_ns,
        item.clock,
        item.estimator_session_id,
        False,
        source_contract=item.source_contract,
    )
    capture = make_capture("simulation", item)
    assert capture.ray_return_semantics is RayReturnSemantics.UNKNOWN
    assert capture.deskew_status is DeskewStatus.UNKNOWN


def test_clock_keyframe_reset_and_capture_time_transform_are_checked():
    keyframe = key()
    good = provenance(keyframe, "simulation", CaptureGeometry.RAW_RAY_CAPTURE)
    wrong_key = provenance(key(), "simulation", CaptureGeometry.RAW_RAY_CAPTURE)
    with pytest.raises(ValueError, match="another keyframe"):
        capture_provider("simulation").capture(
            keyframe, wrong_key, calibration(), IDENTITY_SE3, None
        )

    wrong_session = CaptureProvenance(
        keyframe,
        good.geometry,
        10,
        10,
        10,
        good.clock,
        str(uuid.uuid4()),
        True,
        source_contract=good.source_contract,
    )
    with pytest.raises(ValueError, match="reset requires a new mission"):
        make_capture("simulation", wrong_session)

    wrong_clock = CaptureProvenance(
        keyframe,
        good.geometry,
        10,
        10,
        10,
        CaptureClock.ROS_TIME,
        keyframe.session_id,
        True,
        source_contract=good.source_contract,
    )
    with pytest.raises(ValueError, match="ros_sim_time"):
        make_capture("simulation", wrong_clock)

    with pytest.raises(ValueError, match="outside the capture interval"):
        CaptureProvenance(
            keyframe,
            good.geometry,
            10,
            20,
            21,
            good.clock,
            keyframe.session_id,
            True,
        )


def test_simulation_requires_one_tick_and_exact_end_transform_for_ray_evidence():
    with pytest.raises(ValueError, match="one simulator tick"):
        make_capture(
            "simulation",
            provenance(
                key(),
                "simulation",
                CaptureGeometry.RAW_RAY_CAPTURE,
                start=10,
                end=20,
                transform=20,
            ),
        )
    with pytest.raises(ValueError, match="match capture end"):
        make_capture(
            "simulation",
            provenance(
                key(),
                "simulation",
                CaptureGeometry.RAW_RAY_CAPTURE,
                start=10,
                end=20,
                transform=15,
            ),
        )


def test_unverified_covariance_cannot_be_smuggled_through_a_provider():
    keyframe = key()
    item = CaptureProvenance(
        keyframe,
        CaptureGeometry.RAW_RAY_CAPTURE,
        10,
        10,
        10,
        CaptureClock.ROS_SIM_TIME,
        keyframe.session_id,
        True,
        CovarianceProvenance.SIMULATOR_MODEL,
        CAPTURE_PROVIDER_SPECS["simulation"].raw_source_contract,
    )
    with pytest.raises(ValueError, match="not qualified"):
        make_capture("simulation", item, np.eye(6))


def raw_metadata(**changes):
    value = {
        "schema": "swarmdeck.raw-capture.v1",
        "provider": "simulation",
        "source_contract": ("argos.photorealistic_lidar.hit_endpoints.single_tick.v1"),
        "geometry": "raw_ray_capture",
        "stamp_ns": 123,
        "frame_id": "robot_0/base_link/lidar",
        "clock": "ros_sim_time",
        "first_return": True,
        "instantaneous": True,
        "single_sensor_origin": True,
        "producer_id": "a" * 32,
        "sensor_epoch": 1,
        "point_count": 3,
        "points_sha256": "b" * 64,
    }
    value.update(changes)
    return json.dumps(value)


def test_raw_metadata_requires_the_fixed_producer_contract():
    metadata = RawCaptureMetadata.from_json(raw_metadata())
    assert metadata.stamp_ns == 123
    assert metadata.frame_id == "robot_0/base_link/lidar"
    evidence = metadata.provenance(key())
    assert evidence.geometry is CaptureGeometry.RAW_RAY_CAPTURE
    assert evidence.capture_start_ns == evidence.capture_end_ns == 123

    for change in (
        {"source_contract": "generic-lidar"},
        {"first_return": False},
        {"first_return": 1},
        {"instantaneous": False},
        {"single_sensor_origin": False},
        {"clock": "ros_time"},
    ):
        with pytest.raises(ValueError):
            RawCaptureMetadata.from_json(raw_metadata(**change))


def test_raw_metadata_is_bounded_and_rejects_ambiguous_identity():
    with pytest.raises(ValueError, match="oversized"):
        RawCaptureMetadata.from_json(" " * 2049)
    with pytest.raises(ValueError, match="producer"):
        RawCaptureMetadata.from_json(raw_metadata(producer_id="restarted"))
    with pytest.raises(ValueError, match="oversized"):
        RawCaptureMetadata.from_json(raw_metadata(point_count=250_001))


def test_raw_geometry_without_the_provider_source_contract_stays_unknown():
    item = provenance(key(), "simulation", CaptureGeometry.RAW_RAY_CAPTURE)
    unbound = CaptureProvenance(
        item.keyframe_id,
        item.geometry,
        item.capture_start_ns,
        item.capture_end_ns,
        item.transform_timestamp_ns,
        item.clock,
        item.estimator_session_id,
        True,
        source_contract="generic-lidar",
    )
    capture = make_capture("simulation", unbound)
    assert capture.ray_return_semantics is RayReturnSemantics.UNKNOWN
    assert capture.deskew_status is DeskewStatus.UNKNOWN


def os1_32_scan(pose: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The simulated os1_32's column-major scan in ``pose``'s parent frame.

    Returns the points and each point's column and ring: 1024 columns of 33
    rings over +/-22.5 degrees, ranges varying by ring and column.
    """

    column, ring = np.meshgrid(np.arange(1024), np.arange(33), indexing="ij")
    column, ring = column.ravel(), ring.ravel()
    azimuth = 2 * np.pi * column / 1024
    elevation = np.radians(-22.5 + 45.0 * ring / 32)
    distance = 2.0 + 0.1 * ring + 0.01 * (column % 7)
    local = np.stack(
        [
            distance * np.cos(elevation) * np.cos(azimuth),
            distance * np.cos(elevation) * np.sin(azimuth),
            distance * np.sin(elevation),
        ],
        axis=1,
    ).astype(np.float32)
    return local @ pose[:3, :3].T + pose[:3, 3], column, ring


def mount(yaw: float = 0.4) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = [
        [np.cos(yaw), -np.sin(yaw), 0],
        [np.sin(yaw), np.cos(yaw), 0],
        [0, 0, 1],
    ]
    pose[:3, 3] = [-0.18, 0.02, 0.64]
    return pose


def sampled_rows(points: np.ndarray, sampled: np.ndarray) -> np.ndarray:
    """Indices of ``sampled``'s rows in ``points``; every row must be one."""

    rows = {tuple(row): index for index, row in enumerate(points)}
    return np.array([rows[tuple(row)] for row in sampled])


def test_endpoint_sampling_keeps_whole_scan_columns_with_every_ring():
    points, column, ring = os1_32_scan(mount())
    sampled = endpoint_preserving_sample(points, 4096, mount())
    rows = sampled_rows(points, sampled)
    # Every 9th column with all 33 rings, the input's order and returns kept.
    # 1024 is not a multiple of 9: one gap, where the azimuth order wraps, is
    # shorter.
    kept = np.unique(column[rows])
    assert len(sampled) == 114 * 33 == 3762
    assert len(kept) == 114 and np.count_nonzero(np.diff(kept) != 9) <= 1
    assert all(set(ring[rows][column[rows] == c]) == set(range(33)) for c in kept)
    assert np.all(np.diff(rows) > 0)
    np.testing.assert_array_equal(sampled, points[rows])
    np.testing.assert_array_equal(
        endpoint_preserving_sample(points, 4096, mount()), sampled
    )
    # A budget of 4224 keeps every 8th column.
    assert len(endpoint_preserving_sample(points, 4224, mount())) == 128 * 33


def test_endpoint_sampling_fits_columns_with_missing_returns():
    points, column, ring = os1_32_scan(mount())
    # Upward rings miss beyond the columns facing a wall.
    hit = (ring < 20) | (column < 300)
    points, column = points[hit], column[hit]
    sampled = endpoint_preserving_sample(points, 2000, mount())
    rows = sampled_rows(points, sampled)
    assert len(sampled) <= 2000
    for c in np.unique(column[rows]):
        assert np.count_nonzero(column[rows] == c) == np.count_nonzero(column == c)


def test_endpoint_sampling_is_bounded_deterministic_and_never_averages_rays():
    points = np.arange(30, dtype=np.float64).reshape(10, 3)
    np.testing.assert_array_equal(endpoint_preserving_sample(points, 20), points)
    # One azimuth, so one column larger than the budget: a uniform stride.
    line = np.stack([np.arange(10.0), np.zeros(10), np.zeros(10)], axis=1)
    np.testing.assert_array_equal(
        endpoint_preserving_sample(line, 4), line[[0, 3, 6, 9]]
    )
    for max_points in (1, 3, 7):
        sampled = endpoint_preserving_sample(points, max_points)
        assert 1 <= len(sampled) <= max_points
        sampled_rows(points, sampled)
    with pytest.raises(ValueError, match="positive integer"):
        endpoint_preserving_sample(points, 0)
    with pytest.raises(ValueError, match="4x4"):
        endpoint_preserving_sample(points, 4, np.eye(3))


def test_ouster_filtered_raw_capture_certifies_free_space():
    import hashlib

    pts = np.array([[1.0, 0.0, 0.0], [2.0, 1.0, -0.5]], dtype="<f4")
    digest = hashlib.sha256(
        np.ascontiguousarray(pts, dtype="<f4").tobytes()
    ).hexdigest()
    payload = json.dumps(
        {
            "schema": "swarmdeck.raw-capture.v1",
            "provider": "ouster_filtered",
            "source_contract": "ouster.os0_64.veil_filtered.first_returns.v1",
            "geometry": "raw_ray_capture",
            "stamp_ns": 1234567890,
            "frame_id": "os_lidar",
            "clock": "ros_time",
            "first_return": True,
            "instantaneous": True,
            "single_sensor_origin": True,
            "producer_id": "a" * 32,
            "sensor_epoch": 0,
            "point_count": len(pts),
            "points_sha256": digest,
        },
        sort_keys=True,
    )
    from autonomy.contracts import RayEvidence, RayOriginAssociation

    meta = RawCaptureMetadata.from_json(payload)
    kf = key()
    capture = make_capture("ouster_filtered", meta.provenance(kf))
    assert capture.ray_return_semantics is RayReturnSemantics.FIRST_RETURN
    assert capture.deskew_status is DeskewStatus.NOT_REQUIRED
    evidence = RayEvidence(
        capture.ray_return_semantics,
        capture.deskew_status,
        RayOriginAssociation.SINGLE_CAPTURE,
    )
    assert evidence.certifies_free_space is True
