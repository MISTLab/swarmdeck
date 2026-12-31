"""Aslan's Fast-LIVO2 odometry: the estimator and its /laser_odometry bridge.

Runs in the swarmdeck-fast-livo2 image (deploy/docker/fast_livo2), as the
compose `slam` service when ASLAN_ODOMETRY_BACKEND=fast_livo2
(aslan_odometry.sh). Inputs are the Ouster OS0-64 cloud and the VN-100; the
parameter file is the repo's, mounted, so the estimator and
fastlivo_odom_to_base read one calibration.

FAST-LIVO2 advertises every output under an absolute name (/path,
/cloud_registered, ...), so each is moved under /fast_livo2/ to keep them off
aslan's global names. Its camera_init -> aft_mapped TF stays a separate tree.
If either process exits the launch shuts down and Docker restarts the
service: a pose bridge without its estimator, or the reverse, is no odometry.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

_REPO = Path(__file__).resolve().parents[3]
FAST_LIVO_CONFIG = _REPO / "deploy/docker/fast_livo2/config/aslan_ouster.yaml"
ODOM_TO_BASE = _REPO / "adapters/adapter_ros2/fastlivo_odom_to_base.py"
NAMESPACE = "/fast_livo2"
# Every topic FAST-LIVO2 advertises (LIVMapper::initializeSubscribersAndPublishers).
OUTPUTS = (
    "aft_mapped_to_init",
    "path",
    "cloud_registered",
    "cloud_effected",
    "cloud_visual_sub_map_before",
    "Laser_map",
    "planner_normal",
    "voxels",
    "visualization_marker",
    "dyn_obj",
    "dyn_obj_removed",
    "dyn_obj_dbg_hist",
    "mavros/vision_pose/pose",
    "rgb_img",
    "LIVO2/imu_propagate",
)


def generate_launch_description() -> LaunchDescription:
    estimator = Node(
        package="fast_livo",
        executable="fastlivo_mapping",
        name="fast_livo",
        output="screen",
        parameters=[str(FAST_LIVO_CONFIG)],
        remappings=[(f"/{name}", f"{NAMESPACE}/{name}") for name in OUTPUTS],
    )
    bridge = ExecuteProcess(
        cmd=[
            "python3",
            str(ODOM_TO_BASE),
            "--ros-args",
            "-p",
            f"in_topic:={NAMESPACE}/aft_mapped_to_init",
            "-p",
            "out_topic:=/laser_odometry",
            "-p",
            f"fast_livo_config:={FAST_LIVO_CONFIG}",
        ],
        output="screen",
    )
    return LaunchDescription(
        [
            estimator,
            bridge,
            *(
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=process, on_exit=[EmitEvent(event=Shutdown())]
                    )
                )
                for process in (estimator, bridge)
            ),
        ]
    )
