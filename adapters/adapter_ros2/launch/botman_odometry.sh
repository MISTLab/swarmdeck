#!/bin/bash
# Botman's odometry, the compose `slam` service: publishes /laser_odometry,
# the `map` pose of botman_base_link (the lidar origin, physical-forward axes)
# that odom_tf, Nav2's controller and the adapter read.
#
# BOTMAN_ODOMETRY_BACKEND selects the estimator, BOTMAN_ODOMETRY_IMAGE the
# image it runs in (deploy/robots/botman.env derives the image from the
# backend):
#   ultrafusion    swarmdeck-ultrafusion:local, LiDAR-visual-wheel-inertial
#   superodometry  bunker_super_odom:dev, MIST's SuperOdometry, same topics
set -u

case "${BOTMAN_ODOMETRY_BACKEND:-ultrafusion}" in
ultrafusion)
    if [ ! -x /uf_ws/install/ultrafusion_reconstructed/lib/ultrafusion_reconstructed/uf_node ] && \
       [ ! -x /uf_ws/install/lib/ultrafusion_reconstructed/uf_node ]; then
        echo "BOTMAN_ODOMETRY_BACKEND=ultrafusion but this image has no uf_node;" \
            "set BOTMAN_ODOMETRY_IMAGE to swarmdeck-ultrafusion:local" >&2
        exit 2
    fi
    set +u
    . /opt/ros/humble/setup.bash
    . /uf_ws/install/setup.bash
    set -u
    exec ros2 launch /app/swarmdeck/adapters/adapter_ros2/launch/botman_ultrafusion.launch.py
    ;;
superodometry)
    export LD_LIBRARY_PATH="/usr/local/lib:${LD_LIBRARY_PATH:-}"
    set +u
    . /workspace/install/setup.bash 2>/dev/null || true
    set -u
    exec ros2 launch \
        /app/swarmdeck/adapters/adapter_ros2/launch/botman_bunker.launch.py \
        start_base:=false \
        start_lidar:=false \
        start_slam:=true \
        start_imu:=true \
        start_vectornav:=false \
        imu_topic:=/vectornav/imu \
        config_file:="/app/swarmdeck/adapters/adapter_ros2/config/${BOTMAN_SUPERODOM_CONFIG:-botman_superodom.yaml}" \
        calibration_file:="/app/swarmdeck/adapters/adapter_ros2/config/${BOTMAN_SUPERODOM_CALIB:-botman_superodom_calibration.yaml}"
    ;;
*)
    echo "BOTMAN_ODOMETRY_BACKEND must be ultrafusion or superodometry," \
        "not '${BOTMAN_ODOMETRY_BACKEND:-}'" >&2
    exit 2
    ;;
esac
