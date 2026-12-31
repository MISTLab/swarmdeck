"""Botman's UltraFusion odometry: uf_node and its /laser_odometry bridge.

Runs in the swarmdeck-ultrafusion:local image when BOTMAN_ODOMETRY_BACKEND=ultrafusion
(botman_odometry.sh). Mirrors aslan_ultrafusion.launch.py so Botman and Aslan
share identical odometry behavior and /laser_odometry frame conventions.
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
_MODE = os.environ.get("BOTMAN_ULTRAFUSION_MODE", "lvwio").strip().lower()
if _MODE not in {"lio", "lwio", "lvio", "lvwio"}:
    raise ValueError(
        f"Unsupported BOTMAN_ULTRAFUSION_MODE={_MODE!r}; use lio|lwio|lvio|lvwio"
    )
UF_CONFIG = f"/uf_cfg/botman_{_MODE}.yaml"
UF_OUT_DIR = f"/tmp/uf_botman_{_MODE}"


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
            "child_frame:=botman_base_link",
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
