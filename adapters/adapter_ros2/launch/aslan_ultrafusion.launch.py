"""Aslan's UltraFusion LIO odometry: uf_node and its /laser_odometry bridge.

Runs in the swarmdeck-ultrafusion:local image when ASLAN_ODOMETRY_BACKEND=ultrafusion
(aslan_odometry.sh). uf_node consumes /ouster/points and /vectornav/imu using
/uf_cfg/aslan_lio.yaml, publishes under /ultrafusion/*, and fastlivo_odom_to_base.py
re-expresses /ultrafusion/odom_lidar (already in os_lidar frame) into map ->
aslan_base_link /laser_odometry with finite-difference twist and speed gating.
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

_REPO = Path(__file__).resolve().parents[3]
IDENTITY_CONFIG = _REPO / "deploy/docker/ultrafusion/aslan_lidar_identity.yaml"
ODOM_TO_BASE = _REPO / "adapters/adapter_ros2/fastlivo_odom_to_base.py"
LOST_WATCHDOG = _REPO / "adapters/adapter_ros2/launch/uf_lost_watchdog.py"
_MODE = os.environ.get("ASLAN_ULTRAFUSION_MODE", "lvwio").strip().lower()
if _MODE not in {"lio", "lwio", "lvio", "lvwio"}:
    raise ValueError(
        f"Unsupported ASLAN_ULTRAFUSION_MODE={_MODE!r}; use lio|lwio|lvio|lvwio"
    )
UF_CONFIG = f"/uf_cfg/aslan_{_MODE}.yaml"
UF_OUT_DIR = f"/tmp/uf_aslan_{_MODE}"


def generate_launch_description() -> LaunchDescription:
    estimator = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            (
                f"rm -rf {UF_OUT_DIR} && "
                f"exec ros2 run ultrafusion_reconstructed uf_node {UF_CONFIG} --ros-args "
                "-r /odom_lidar:=/ultrafusion/odom_lidar "
                "-r /odom_lidar_by_imu_pre:=/ultrafusion/odom_lidar_by_imu_pre "
                "-r /result_lidar_path:=/ultrafusion/result_lidar_path"
            ),
        ],
        output="screen",
    )
    bridge = ExecuteProcess(
        cmd=[
            "python3",
            str(ODOM_TO_BASE),
            "--ros-args",
            "-p",
            "in_topic:=/ultrafusion/odom_lidar",
            "-p",
            "out_topic:=/laser_odometry",
            "-p",
            "frame_id:=map",
            "-p",
            "child_frame:=aslan_base_link",
            "-p",
            f"fast_livo_config:={IDENTITY_CONFIG}",
        ],
        output="screen",
    )
    watchdog = ExecuteProcess(
        cmd=["python3", str(LOST_WATCHDOG)],
        output="screen",
    )
    return LaunchDescription(
        [
            estimator,
            bridge,
            watchdog,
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
