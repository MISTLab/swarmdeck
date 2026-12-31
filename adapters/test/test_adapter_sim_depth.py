"""Turning a simulated duck detection into a point on the operator's map.

The detector is RGB-only, so a detection is a box on a video frame until depth
gives it a range and the robot's pose gives it a place. This covers the two ends
of that: the geometry (which is where a wrong sign or a confused frame
convention would put ducks in a mirrored world), and the refusals (which is what
stops a missing or frozen depth stream inventing a coordinate instead).

adapter_sim imports the whole ROS stack at module scope; conftest.py stubs it.
The arithmetic under test needs none of it.
"""

from __future__ import annotations

import math
import threading
import types
from unittest.mock import MagicMock

import numpy as np
import pytest

# The scout_mini mount, from spawn_fleet.ROBOT_PROFILES. Restated as a literal
# rather than imported, so that a change to the profile has to be acknowledged
# here instead of silently changing what these tests assert.
CAM_X = 0.322
CAM_Z = 0.090
BASE_HEIGHT = 0.1225


@pytest.fixture
def bridge(sim_module):
    """A RobotBridge with no subscriptions, holding no camera data yet."""
    instance = sim_module.RobotBridge.__new__(sim_module.RobotBridge)
    instance.node = MagicMock()
    instance.id = "robot_0"
    instance.camera_x = CAM_X
    instance.camera_z = CAM_Z
    instance.base_height = BASE_HEIGHT
    instance._camera_depth = None
    instance._camera_info = None
    instance._last_depth_warning_at = 0.0
    instance._map_to_odom = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    instance._odom_to_base = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    instance._odom_topic_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    instance._warned_no_tf_base = False
    return instance


def depth_image(metres: np.ndarray, *, sec: int = 10, nanosec: int = 0):
    """A 32FC1 depth image shaped like the one Gazebo's rgbd_camera bridges."""
    values = np.ascontiguousarray(metres, dtype="<f4")
    height, width = values.shape
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=sec, nanosec=nanosec),
            frame_id="robot_0/base_link/camera",
        ),
        width=width,
        height=height,
        encoding="32FC1",
        is_bigendian=False,
        step=width * 4,
        data=values.tobytes(),
    )


def camera_info(width: int = 64, height: int = 48, fov: float = 1.2):
    """Intrinsics for the simulated lens: 1.2 rad horizontal, centred.

    The matrix is `k`, lowercase, because that is what a ROS 2 CameraInfo
    carries — ROS 1's `K` was renamed in the IDL. depth_projection accepts
    either, and this is the one the simulated fleet actually delivers, so it is
    the one these tests exercise.
    """
    fx = (width / 2.0) / math.tan(fov / 2.0)
    return types.SimpleNamespace(
        k=[fx, 0.0, width / 2.0, 0.0, fx, height / 2.0, 0.0, 0.0, 1.0]
    )


def scene(width: int = 64, height: int = 48, *, background: float = 6.0):
    return np.full((height, width), background, dtype="<f4")


def header(sec: int = 10, nanosec: int = 0):
    return types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec, nanosec=nanosec))


# --------------------------------------------------------------- the geometry


def test_a_duck_dead_ahead_lands_in_front_of_the_robot(sim_module):
    """Optical z is the boresight, and the camera sits forward of base_link."""
    position = sim_module.camera_point_to_map(
        (0.0, 0.0, 2.0), {"x": 0.0, "y": 0.0, "yaw": 0.0}, CAM_X, CAM_Z
    )
    assert position == {"x": pytest.approx(CAM_X + 2.0), "y": pytest.approx(0.0)}


def test_a_duck_to_the_right_of_frame_lands_to_the_robots_right(sim_module):
    """Optical x is RIGHT and base_link y is LEFT: the sign must flip.

    Getting this backwards mirrors every marker about the robot's heading, which
    on a symmetric indoor map looks entirely plausible.
    """
    position = sim_module.camera_point_to_map(
        (0.5, 0.0, 2.0), {"x": 0.0, "y": 0.0, "yaw": 0.0}, CAM_X, CAM_Z
    )
    assert position == {"x": pytest.approx(CAM_X + 2.0), "y": pytest.approx(-0.5)}


def test_height_in_the_camera_frame_does_not_move_the_marker(sim_module):
    """`map_position` is a point on a 2D map; optical y (down) is dropped."""
    floor = sim_module.camera_point_to_map(
        (0.0, 0.4, 2.0), {"x": 0.0, "y": 0.0, "yaw": 0.0}, CAM_X, CAM_Z
    )
    shelf = sim_module.camera_point_to_map(
        (0.0, -0.4, 2.0), {"x": 0.0, "y": 0.0, "yaw": 0.0}, CAM_X, CAM_Z
    )
    assert floor == shelf


@pytest.mark.parametrize(
    "yaw, expected",
    [
        (math.pi / 2, (0.0, 2.322)),
        (math.pi, (-2.322, 0.0)),
        (-math.pi / 2, (0.0, -2.322)),
    ],
)
def test_the_marker_rotates_with_the_robot(sim_module, yaw, expected):
    position = sim_module.camera_point_to_map(
        (0.0, 0.0, 2.0), {"x": 0.0, "y": 0.0, "yaw": yaw}, CAM_X, CAM_Z
    )
    assert (position["x"], position["y"]) == pytest.approx(expected, abs=1e-3)


def test_the_marker_is_offset_by_where_the_robot_actually_is(sim_module):
    """The pose is the robot's SLAM pose, not the origin: both terms apply."""
    position = sim_module.camera_point_to_map(
        (0.0, 0.0, 2.0), {"x": 5.0, "y": -3.0, "yaw": math.pi / 2}, CAM_X, CAM_Z
    )
    assert (position["x"], position["y"]) == pytest.approx((5.0, -0.678), abs=1e-3)


def test_a_non_finite_depth_sample_is_refused_rather_than_placed(sim_module):
    """Gazebo returns +inf where a ray hits nothing, and inf is not a location."""
    pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    assert (
        sim_module.camera_point_to_map((0.0, 0.0, math.inf), pose, CAM_X, CAM_Z) is None
    )
    assert (
        sim_module.camera_point_to_map((math.nan, 0.0, 2.0), pose, CAM_X, CAM_Z) is None
    )


# ------------------------------------------------------- end to end, in metres


def test_a_box_in_the_depth_image_becomes_a_metric_map_position(sim_module, bridge):
    """The whole chain: depth pixels -> camera XYZ -> map, with real intrinsics.

    A duck-sized patch 2 m ahead, slightly right of centre, in front of a wall at
    6 m. The wall must not win: the box is mostly background, and averaging it
    in would drag the marker metres past the duck.
    """
    depth = scene()
    depth[20:28, 36:44] = 2.0  # the duck, right of the 32-pixel centre column
    bridge._camera_depth = depth_image(depth)
    bridge._camera_info = camera_info()

    # The same patch, as a normalised detection box.
    position = bridge._depth_map_position((36 / 64, 20 / 48, 8 / 64, 8 / 48), header())

    assert position is not None
    # The patch straddles the optical centre 7.5 px to its right; through a
    # 64 px / 1.2 rad lens that is 0.32 m of offset at 2 m of range.
    assert position["x"] == pytest.approx(CAM_X + 2.0, abs=0.02)
    assert position["y"] == pytest.approx(-0.32, abs=0.02)


def test_the_same_duck_seen_from_the_far_side_lands_in_the_same_place(bridge):
    """The marker must be anchored to the map, not carried around by the robot.

    The backend merges detections from the whole fleet onto one map, so a
    position that is only right when the robot happens to face north is worse
    than no position at all. The second robot here is the first one reflected
    through the duck and turned around: same range, mirrored bearing. If any
    sign in the optical -> base_link -> map chain is wrong, the two disagree.
    """
    depth = scene()
    depth[20:28, 28:36] = 3.0
    bridge._camera_depth = depth_image(depth)
    bridge._camera_info = camera_info()
    bbox = (28 / 64, 20 / 48, 8 / 64, 8 / 48)

    bridge._odom_to_base = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    from_south = bridge._depth_map_position(bbox, header())

    bridge._odom_to_base = {
        "x": 2 * from_south["x"],
        "y": 2 * from_south["y"],
        "yaw": math.pi,
    }
    from_north = bridge._depth_map_position(bbox, header())

    assert from_north["x"] == pytest.approx(from_south["x"], abs=1e-3)
    assert from_north["y"] == pytest.approx(from_south["y"], abs=1e-3)


# ------------------------------------------------------------- the refusals


def test_no_depth_yet_reports_no_position_rather_than_a_guess(bridge):
    bridge._camera_info = camera_info()
    assert bridge._depth_map_position((0.4, 0.4, 0.2, 0.2), header()) is None


def test_intrinsics_are_required_before_anything_is_deprojected(bridge):
    bridge._camera_depth = depth_image(scene())
    assert bridge._depth_map_position((0.4, 0.4, 0.2, 0.2), header()) is None


def test_a_frozen_depth_stream_stops_producing_positions(sim_module, bridge):
    """A stale depth frame is stale geometry: the robot has moved since.

    Both streams come off one sensor at one rate, so this cannot fire on
    ordinary jitter — only on a depth stream that has actually stopped.
    """
    depth = scene()
    depth[16:32, 24:40] = 2.0
    bridge._camera_info = camera_info()
    bbox = (24 / 64, 16 / 48, 16 / 64, 16 / 48)

    bridge._camera_depth = depth_image(depth, sec=10)
    assert bridge._depth_map_position(bbox, header(sec=10)) is not None

    # The colour frame moves on; the depth frame stays where it stopped.
    stale_by = sim_module.DEPTH_MAX_AGE_S + 0.2
    assert (
        bridge._depth_map_position(bbox, header(sec=10, nanosec=int(stale_by * 1e9)))
        is None
    )


def test_a_duck_beyond_the_usable_depth_range_is_not_placed(bridge):
    """Past the far limit a few pixels of box cover metres of room."""
    depth = scene(background=30.0)
    depth[20:28, 28:36] = 24.0
    bridge._camera_depth = depth_image(depth)
    bridge._camera_info = camera_info()

    assert (
        bridge._depth_map_position((28 / 64, 20 / 48, 8 / 64, 8 / 48), header()) is None
    )


def test_open_sky_pixels_never_become_a_position(bridge):
    """Gazebo fills unhit pixels with +inf; every one of them must be dropped."""
    depth = scene(background=math.inf)
    bridge._camera_depth = depth_image(depth)
    bridge._camera_info = camera_info()

    assert bridge._depth_map_position((0.3, 0.3, 0.4, 0.4), header()) is None


def test_the_operator_is_told_why_markers_are_missing_but_not_flooded(bridge):
    """One warning per 10 s: this runs per detection, per frame, per robot."""
    for _ in range(20):
        bridge._depth_map_position((0.4, 0.4, 0.2, 0.2), header())
    assert bridge.node.get_logger().warn.call_count == 1


def test_camera_processing_still_detects_without_a_preview_upload(
    sim_module, monkeypatch
):
    """Perception stays local and never posts a JPEG preview."""
    from unittest.mock import MagicMock

    import numpy as np

    bridge = sim_module.RobotBridge.__new__(sim_module.RobotBridge)
    bridge.node = MagicMock()
    bridge.id = "robot_0"
    bridge.http_url = "http://backend:8080"
    bridge._camera_dirty = True
    bridge._detection_enabled = True
    bridge._detection_period_s = 0.2
    bridge._last_detection_at = 0.0
    bridge._detections = None
    bridge._camera_encoding_warned = False
    bridge._depth_map_position = lambda *a, **k: {"x": 1.0, "y": 2.0}

    frame = MagicMock()
    frame.height, frame.width, frame.step = 4, 4, 12
    frame.encoding = "bgr8"
    frame.data = np.zeros(4 * 12, dtype=np.uint8).tobytes()
    bridge._camera_frame = frame

    class _Detection:
        bbox = (0.0, 0.0, 1.0, 1.0)
        polygon = ()
        label = "rubber_duck"

        def as_protocol(self, track_id):
            return {"id": track_id, "class": "rubber_duck"}

    bridge._detector = MagicMock()
    bridge._detector.detect_bgr.return_value = [_Detection()]

    posted = []
    monkeypatch.setattr(
        sim_module.urllib.request,
        "urlopen",
        lambda *a, **k: posted.append(a) or MagicMock(),
    )

    bridge.process_camera()

    assert posted == [], "an unwatched robot must not upload the JPEG"
    detections = bridge.take_detections()
    assert (
        detections and detections[0]["class"] == "rubber_duck"
    ), "detection must still run for an unwatched camera"


def _camera_bridge(sim_module):
    from unittest.mock import MagicMock

    bridge = sim_module.RobotBridge.__new__(sim_module.RobotBridge)
    bridge.node = MagicMock()
    bridge.id = "robot_0"
    bridge._camera_encoding_warned = False
    bridge.frames = []
    bridge._detect_bgr = lambda image, **_: bridge.frames.append(image)
    return bridge


def _camera_frame(encoding, width, height, channels, pad):
    from types import SimpleNamespace

    import numpy as np

    step = width * channels + pad
    rows = np.zeros((height, step), dtype=np.uint8)
    rows[:, : width * channels] = np.arange(width * channels, dtype=np.uint8)
    rows[:, width * channels :] = 255
    return SimpleNamespace(
        encoding=encoding,
        width=width,
        height=height,
        step=step,
        data=rows.tobytes(),
        header=None,
    )


# Each wire channel k of column c holds c * channels + k (see _camera_frame);
# `order` lists which wire channels land in the decoded B, G, R planes.
@pytest.mark.parametrize(
    "encoding, channels, order",
    [
        ("rgb8", 3, (2, 1, 0)),
        ("8UC3", 3, (2, 1, 0)),
        ("bgr8", 3, (0, 1, 2)),
        ("rgba8", 4, (2, 1, 0)),
        ("bgra8", 4, (0, 1, 2)),
        ("mono8", 1, None),
    ],
)
def test_camera_decoding_drops_row_padding_and_reorders_to_bgr(
    sim_module, encoding, channels, order
):
    import numpy as np

    bridge = _camera_bridge(sim_module)
    bridge._camera_frame = _camera_frame(encoding, 3, 2, channels, pad=5)
    bridge._camera_dirty = True

    bridge.process_camera()

    (image,) = bridge.frames
    columns = np.arange(3) * channels
    if order is None:
        expected = np.broadcast_to(columns, (2, 3))
    else:
        expected = np.broadcast_to(
            np.stack([columns + k for k in order], axis=-1), (2, 3, 3)
        )
    assert image.shape == expected.shape
    assert image.dtype == np.uint8
    np.testing.assert_array_equal(image, expected)
    assert bridge._camera_dirty is False


def test_unsupported_camera_encoding_warns_once(sim_module):
    bridge = _camera_bridge(sim_module)
    for _ in range(2):
        bridge._camera_frame = _camera_frame("yuv422", 3, 2, 2, pad=0)
        bridge._camera_dirty = True
        bridge.process_camera()

    assert bridge.frames == []
    bridge.node.get_logger().warn.assert_called_once()


# ------------------------------------------------------------- camera goals


def clicked(bridge, *, sec: int = 10, nanosec: int = 0):
    """Stamp the bridge's ROS clock, which judges a click's depth freshness."""
    now = types.SimpleNamespace(sec=sec, nanosec=nanosec)
    bridge.node.get_clock.return_value.now.return_value.to_msg.return_value = now
    bridge._pixel_projection_until = 0.0
    bridge._pixel_projections_in_flight = 0
    bridge._pixel_projection_lock = threading.Lock()
    return bridge


def test_a_camera_click_becomes_the_ground_point_under_it(sim_module, bridge):
    """Normalized click -> window -> depth -> map, height dropped."""
    depth = scene()
    depth[20:28, 36:44] = 2.0
    bridge._camera_depth = depth_image(depth)
    bridge._camera_info = camera_info()
    clicked(bridge)

    point, reason = bridge.project_pixel(40 / 64, 24 / 48)

    assert reason is None
    assert set(point) == {"x", "y", "height"}
    assert point["x"] == pytest.approx(CAM_X + 2.0, abs=0.02)
    # 7.5 px right of the optical centre at 2 m, through the 1.2 rad lens.
    assert point["y"] == pytest.approx(-0.35, abs=0.05)
    # On the boresight: the lens height above the floor.
    assert point["height"] == pytest.approx(BASE_HEIGHT + CAM_Z, abs=0.05)


def test_a_camera_click_high_in_the_frame_reports_a_hit_above_the_floor(bridge):
    """The server tells walls from floor by this height."""
    depth = scene()
    depth[2:10, 28:36] = 2.0
    bridge._camera_depth = depth_image(depth)
    bridge._camera_info = camera_info()
    clicked(bridge)

    point, _ = bridge.project_pixel(0.5, 6 / 48)

    # 18 px above the optical centre at 2 m: 0.77 m above the lens.
    assert point["height"] == pytest.approx(BASE_HEIGHT + CAM_Z + 0.77, abs=0.05)


def test_detections_still_report_a_2d_position(bridge):
    depth = scene()
    depth[20:28, 36:44] = 2.0
    bridge._camera_depth = depth_image(depth)
    bridge._camera_info = camera_info()

    position = bridge._depth_map_position((36 / 64, 20 / 48, 8 / 64, 8 / 48), header())

    assert set(position) == {"x", "y"}


def test_a_camera_click_on_open_sky_has_no_point(sim_module, bridge):
    bridge._camera_depth = depth_image(scene(background=math.inf))
    bridge._camera_info = camera_info()
    clicked(bridge)

    assert bridge.project_pixel(0.5, 0.2) == (None, "no_depth")


def test_a_camera_click_beyond_the_depth_range_has_no_point(sim_module, bridge):
    bridge._camera_depth = depth_image(scene(background=sim_module.DEPTH_MAX_M + 4))
    bridge._camera_info = camera_info()
    clicked(bridge)

    assert bridge.project_pixel(0.5, 0.5) == (None, "no_depth")


def test_a_camera_click_on_stale_depth_waits_then_has_no_point(
    sim_module, bridge, monkeypatch
):
    """A frozen depth stream is refused after the short wait for a fresh frame."""
    monkeypatch.setattr(sim_module, "PIXEL_PROJECTION_WAIT_S", 0.1)
    depth = scene()
    depth[16:32, 24:40] = 2.0
    bridge._camera_depth = depth_image(depth, sec=10)
    bridge._camera_info = camera_info()
    clicked(bridge, sec=11)

    assert bridge.project_pixel(0.5, 0.5) == (None, "stale_depth")


def test_a_camera_click_before_the_first_depth_frame_says_depth_is_starting(
    sim_module, bridge, monkeypatch
):
    monkeypatch.setattr(sim_module, "PIXEL_PROJECTION_WAIT_S", 0.1)
    clicked(bridge)

    assert bridge.project_pixel(0.5, 0.5) == (None, "depth_starting")


def test_a_cold_depth_stream_gets_the_first_frame_wait(sim_module):
    """A first subscription took 2.5 s to deliver on tuf."""
    assert sim_module.PIXEL_PROJECTION_WAIT_S >= 3.0


def test_a_camera_click_gets_the_first_depth_frame_that_arrives(
    sim_module, bridge, monkeypatch
):
    clicked(bridge)
    bridge._camera_info = camera_info()
    depth = scene()
    depth[20:28, 28:36] = 2.0
    polls = []

    def arrives_on_third_poll(seconds):
        polls.append(seconds)
        if len(polls) == 3:
            bridge._camera_depth = depth_image(depth)

    monkeypatch.setattr(sim_module.time, "sleep", arrives_on_third_poll)

    point, reason = bridge.project_pixel(0.5, 0.5)

    assert reason is None and point is not None
    assert len(polls) == 3


def test_camera_goal_mode_opens_depth_only_while_armed(sim_module, bridge, monkeypatch):
    """Without a detector the depth pair is subscribed on demand."""
    clock = [100.0]
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: clock[0])
    bridge._depth_subscriptions = []
    clicked(bridge)

    bridge._reconcile_depth_subscriptions()
    assert bridge.node.create_subscription.call_count == 0

    bridge.arm_pixel_projection(True)
    bridge._reconcile_depth_subscriptions()
    bridge._reconcile_depth_subscriptions()
    topics = [call.args[1] for call in bridge.node.create_subscription.call_args_list]
    assert topics == ["/robot_0/camera/depth_image", "/robot_0/camera/camera_info"]

    bridge._camera_depth = depth_image(scene())
    bridge.arm_pixel_projection(False)
    bridge._reconcile_depth_subscriptions()
    assert bridge.node.destroy_subscription.call_count == 2
    assert bridge._depth_subscriptions == []
    assert bridge._camera_depth is None


def test_a_lost_disarm_closes_depth_after_the_idle_timeout(
    sim_module, bridge, monkeypatch
):
    clock = [100.0]
    monkeypatch.setattr(sim_module.time, "monotonic", lambda: clock[0])
    bridge._depth_subscriptions = []
    clicked(bridge)
    bridge.arm_pixel_projection(True)
    bridge._reconcile_depth_subscriptions()

    clock[0] += sim_module.PIXEL_PROJECTION_IDLE_S - 1.0
    bridge._reconcile_depth_subscriptions()
    assert bridge.node.destroy_subscription.call_count == 0

    clock[0] += 2.0
    bridge._reconcile_depth_subscriptions()
    assert bridge.node.destroy_subscription.call_count == 2


def test_a_disarm_that_overtakes_a_click_keeps_its_depth_open(
    sim_module, bridge, monkeypatch
):
    """Goal mode ends with the click, so its disarm can arrive mid-projection."""
    monkeypatch.setattr(sim_module, "PIXEL_PROJECTION_WAIT_S", 2.0)
    clicked(bridge)
    bridge._depth_subscriptions = []
    bridge._camera_info = camera_info()
    answer = []
    worker = threading.Thread(
        target=lambda: answer.append(bridge.project_pixel(40 / 64, 24 / 48)[0])
    )
    worker.start()
    for _ in range(200):
        if bridge._pixel_projections_in_flight:
            break
        threading.Event().wait(0.005)
    assert bridge._pixel_projections_in_flight == 1

    bridge.arm_pixel_projection(False)
    bridge._reconcile_depth_subscriptions()
    assert len(bridge._depth_subscriptions) == 2

    depth = scene()
    depth[20:28, 36:44] = 2.0
    bridge._camera_depth = depth_image(depth)
    worker.join(3.0)
    assert answer and answer[0] is not None
    bridge._reconcile_depth_subscriptions()
    assert bridge._depth_subscriptions == []


def test_an_unarmed_click_opens_depth_only_while_it_is_in_flight(
    sim_module, bridge, monkeypatch
):
    """A click does not arm: after it, depth closes on the next tick."""
    monkeypatch.setattr(sim_module, "PIXEL_PROJECTION_WAIT_S", 0.1)
    clicked(bridge)
    bridge._depth_subscriptions = []
    opened = []
    bridge._depth_is_fresh = lambda: (
        bridge._reconcile_depth_subscriptions(),
        opened.append(len(bridge._depth_subscriptions)),
    )[0]

    bridge.project_pixel(0.5, 0.5)

    assert opened and opened[0] == 2
    assert bridge._pixel_projection_until == 0.0
    bridge._reconcile_depth_subscriptions()
    assert bridge._depth_subscriptions == []


def test_every_simulated_robot_offers_camera_goals(sim_module):
    bridge = sim_module.RobotBridge.__new__(sim_module.RobotBridge)
    assert "project_pixel" in bridge.capabilities()


def test_simulated_camera_goals_need_the_planner_in_the_navigation_frame(sim_module):
    bridge = sim_module.RobotBridge.__new__(sim_module.RobotBridge)
    bridge.navigation_frame = "robot_0/odom"
    bridge.objective_planner = types.SimpleNamespace(frame="robot_0/odom")
    assert "project_pixel" in bridge.capabilities()

    bridge.objective_planner = types.SimpleNamespace(frame="robot_0/map")
    assert "project_pixel" not in bridge.capabilities()


def test_fleet_busy_retries_newest_frame_without_consuming_period(sim_module):
    bridge = _camera_bridge(sim_module)
    gate = bridge._fleet_inference_gate = sim_module.FairInferenceGate()
    bridge._fleet_inference_deferrals = 0
    bridge._detection_enabled = True
    bridge._last_detection_at = 0.0
    bridge._detection_period_s = 0.0
    bridge._camera_dirty = True
    bridge._camera_frame = types.SimpleNamespace(header=1)
    bridge._image_to_bgr = lambda msg: msg.header
    assert gate.try_acquire("robot_busy")
    bridge.process_camera()
    assert bridge.frames == []
    assert bridge._camera_dirty
    assert bridge._fleet_inference_deferrals == 1
    assert bridge._last_detection_at == 0.0
    bridge._camera_frame = types.SimpleNamespace(header=2)
    gate.release("robot_busy")
    bridge.process_camera()
    assert bridge.frames == [2]
    assert not bridge._camera_dirty
    assert gate.try_acquire("robot_busy")
    gate.release("robot_busy")


def test_fleet_inference_gate_serves_waiters_fifo_without_starvation(sim_module):
    gate = sim_module.FairInferenceGate(stale_after_s=10.0)
    assert gate.try_acquire("robot_0", now=0.0)
    assert not gate.try_acquire("robot_1", now=0.1)
    assert not gate.try_acquire("robot_2", now=0.2)
    assert not gate.try_acquire("robot_3", now=0.3)

    served = []
    gate.release("robot_0")
    for robot_id, now in (("robot_1", 0.4), ("robot_2", 0.5), ("robot_3", 0.6)):
        assert gate.try_acquire(robot_id, now=now)
        served.append(robot_id)
        gate.release(robot_id)
    assert served == ["robot_1", "robot_2", "robot_3"]


def test_fleet_inference_gate_is_fifo_under_thread_contention(sim_module):
    import threading
    import time

    gate = sim_module.FairInferenceGate(stale_after_s=5.0)
    assert gate.try_acquire("owner")
    served = []
    served_lock = threading.Lock()
    threads = []

    def wait_for_turn(robot_id, queued):
        assert not gate.try_acquire(robot_id)
        queued.set()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if gate.try_acquire(robot_id):
                with served_lock:
                    served.append(robot_id)
                gate.release(robot_id)
                return
            time.sleep(0.001)
        raise AssertionError(f"{robot_id} starved behind the inference gate")

    for robot_id in ("robot_1", "robot_2", "robot_3"):
        queued = threading.Event()
        worker = threading.Thread(target=wait_for_turn, args=(robot_id, queued))
        worker.start()
        threads.append(worker)
        assert queued.wait(1.0)

    gate.release("owner")
    for worker in threads:
        worker.join(3.0)
        assert not worker.is_alive()
    assert served == ["robot_1", "robot_2", "robot_3"]


def test_fleet_inference_gate_drops_inactive_waiter(sim_module):
    gate = sim_module.FairInferenceGate(stale_after_s=1.0)
    assert gate.try_acquire("robot_0", now=0.0)
    assert not gate.try_acquire("robot_1", now=0.1)
    assert not gate.try_acquire("robot_2", now=0.2)

    # robot_1 disappeared; robot_2 remains active and refreshes its waiter.
    assert not gate.try_acquire("robot_2", now=1.11)
    gate.release("robot_0")
    assert gate.try_acquire("robot_2", now=1.12)
    gate.release("robot_2")


def test_fleet_gate_released_on_camera_failure(sim_module):
    bridge = _camera_bridge(sim_module)
    bridge._fleet_inference_gate = sim_module.FairInferenceGate()
    bridge._detection_enabled = True
    bridge._last_detection_at = 0.0
    bridge._detection_period_s = 0.0
    bridge._camera_dirty = True
    bridge._camera_frame = types.SimpleNamespace(header=1)
    bridge._image_to_bgr = MagicMock(side_effect=ValueError("bad frame"))
    bridge.process_camera()
    assert bridge._fleet_inference_gate.try_acquire("robot_0")
    bridge._fleet_inference_gate.release("robot_0")
    bridge.node.get_logger().warn.assert_called_once()


def test_fleet_gate_logs_deferrals_and_age_of_newest_frame(sim_module):
    import time

    bridge = _camera_bridge(sim_module)
    gate = bridge._fleet_inference_gate = sim_module.FairInferenceGate()
    bridge._fleet_inference_deferrals = 0
    bridge._detection_enabled = True
    bridge._last_detection_at = 0.0
    bridge._detection_period_s = 0.0
    bridge._camera_dirty = True
    bridge._camera_frame = types.SimpleNamespace(header=1)
    bridge._camera_received_monotonic = time.monotonic() - 0.25
    bridge._image_to_bgr = lambda msg: msg.header
    bridge._fleet_inference_last_report_at = time.monotonic() - 31.0
    assert gate.try_acquire("robot_busy")
    bridge.process_camera()
    gate.release("robot_busy")
    assert "deferrals=1" in bridge.node.get_logger().info.call_args.args[0]

    bridge._camera_frame = types.SimpleNamespace(header=2)
    bridge._camera_received_monotonic = time.monotonic()
    bridge._fleet_inference_last_report_at = time.monotonic() - 31.0
    bridge.process_camera()
    report = bridge.node.get_logger().info.call_args.args[0]
    assert "grants=1" in report
    assert "max_frame_age_ms=" in report
    assert bridge.frames == [2]


def test_gate_releases_after_metrics_failure(sim_module):
    bridge = _camera_bridge(sim_module)
    gate = bridge._fleet_inference_gate = sim_module.FairInferenceGate()
    bridge._detection_enabled = bridge._camera_dirty = True
    bridge._camera_frame = object()
    bridge._last_detection_at = bridge._detection_period_s = 0.0
    bridge._report_fleet_inference_window = MagicMock(side_effect=RuntimeError("log"))
    try:
        bridge.process_camera()
    except RuntimeError as exc:
        assert str(exc) == "log"
    else:
        raise AssertionError("metrics failure not exercised")
    assert gate.try_acquire("robot_1")
    gate.release("robot_1")


def test_retry_behind_disconnected_head_keeps_fifo_position(sim_module):
    gate = sim_module.FairInferenceGate(stale_after_s=1)
    assert gate.try_acquire("a", 0)
    assert not gate.try_acquire("b", 0.1)
    assert not gate.try_acquire("c", 0.2)
    gate.release("a")
    assert not gate.try_acquire("c", 0.9)
    assert not gate.try_acquire("d", 1.3)
    assert gate.try_acquire("c", 1.4)
    gate.release("c")
