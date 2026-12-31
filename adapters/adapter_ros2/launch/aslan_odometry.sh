#!/bin/bash
# Aslan's odometry, the compose `slam` service: publishes /laser_odometry,
# the `map` pose of aslan_base_link (the lidar origin, physical-forward axes)
# that odom_tf, Nav2's controller and the adapter read.
#
# ASLAN_ODOMETRY_BACKEND selects the estimator, ASLAN_ODOMETRY_IMAGE the
# image it runs in (deploy/robots/aslan.env derives the image from the
# backend):
#   fast_livo2     swarmdeck-fast-livo2 (deploy/docker/fast_livo2), LiDAR-inertial
#   superodometry  bunker:dev, MIST's SuperOdometry, same topics
set -u

case "${ASLAN_ODOMETRY_BACKEND:-}" in
fast_livo2)
    if [ ! -x /fast_livo_ws/install/lib/fast_livo/fastlivo_mapping ]; then
        echo "ASLAN_ODOMETRY_BACKEND=fast_livo2 but this image has no fastlivo_mapping;" \
            "set ASLAN_ODOMETRY_IMAGE to a swarmdeck-fast-livo2 image" >&2
        exit 2
    fi
    set +u
    . /opt/ros/humble/setup.bash
    . /fast_livo_ws/install/setup.bash
    set -u
    exec ros2 launch /app/swarmdeck/adapters/adapter_ros2/launch/aslan_fast_livo2.launch.py
    ;;
ultrafusion)
    if [ ! -x /uf_ws/install/ultrafusion_reconstructed/lib/ultrafusion_reconstructed/uf_node ] && \
       [ ! -x /uf_ws/install/lib/ultrafusion_reconstructed/uf_node ]; then
        echo "ASLAN_ODOMETRY_BACKEND=ultrafusion but this image has no uf_node;" \
            "set ASLAN_ODOMETRY_IMAGE to swarmdeck-ultrafusion:local" >&2
        exit 2
    fi
    set +u
    . /opt/ros/humble/setup.bash
    . /uf_ws/install/setup.bash
    set -u
    exec ros2 launch /app/swarmdeck/adapters/adapter_ros2/launch/aslan_ultrafusion.launch.py
    ;;
superodometry)
    export LD_LIBRARY_PATH="/usr/local/lib:${LD_LIBRARY_PATH:-}"
    set +u
    . /workspace/install/setup.bash 2>/dev/null || true
    . /aslan_overlay/setup.bash 2>/dev/null || true
    set -u
    exec ros2 launch \
        /app/swarmdeck/adapters/adapter_ros2/launch/aslan_bunker.launch.py \
        start_base:=false \
        start_lidar:=false \
        start_slam:=true \
        start_imu:=true \
        start_vectornav:=false \
        imu_topic:="${ASLAN_IMU_TOPIC:-/vectornav/imu}" \
        config_file:="/app/swarmdeck/adapters/adapter_ros2/config/${ASLAN_SUPERODOM_CONFIG:-aslan_superodom.yaml}" \
        calibration_file:="/app/swarmdeck/adapters/adapter_ros2/config/${ASLAN_SUPERODOM_CALIB:-aslan_superodom_calibration.yaml}"
    ;;
*)
    echo "ASLAN_ODOMETRY_BACKEND must be ultrafusion, fast_livo2 or superodometry," \
        "not '${ASLAN_ODOMETRY_BACKEND:-}'" >&2
    exit 2
    ;;
esac
