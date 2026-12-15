#!/usr/bin/env bash
# Start the ROS side of the ARGoS simulated fleet, then its adapter.
set -eo pipefail

# ROS setup scripts reference optional unbound vars; disable nounset while sourcing.
set +u
source /opt/ros/jazzy/setup.bash
source /app/swarmdeck_ros/install/setup.bash
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

BACKEND_HOST="${BACKEND_HOST:-server}"
BACKEND_PORT="${BACKEND_PORT:-8080}"
CONFIG="${SWARMDECK_CONFIG:-/app/configs/4robot.yaml}"
RUNTIME_DIR="${RUNTIME_DIR:-/run/swarmdeck}"
# Must outlast staggered per-robot bringup before adapter discovery.
ADAPTER_DELAY="${ADAPTER_DELAY:-60}"
TARGETS="${SWARMDECK_TARGETS:-10}"
ODOMETRY="${SWARMDECK_ODOMETRY:-fast_livo2}"
EXPLORE_SECONDS="${EXPLORE_SECONDS:-0}"
export EXPLORE_SECONDS

mkdir -p /app/sessions "${RUNTIME_DIR}"

# Clear the previous run's generated experiment BEFORE anything regenerates it.
#
# The runtime directory is a named volume and outlives the containers, so a
# stale file is one the argos service can read and act on before this launch
# has rewritten it: switching to `odometry:=drift` left ARGoS waiting on the
# estimator socket named in the PREVIOUS run's experiment, which nothing was
# ever going to bind. Any change of robot count, world seed or fleet config has
# the same hazard.
#
# This delete does NOT on its own close that window, and must not be relied on
# to. It lands only after the two ROS setup scripts above, seconds into this
# container's startup, while argos-entrypoint.sh reaches its first check in
# milliseconds and wins the race essentially every time. The guarantee lives
# there instead: argos refuses any session.argos older than its own start.
# Deleting here is still worth doing, so that a failed generation leaves no
# file at all rather than a plausible-looking wrong one.
rm -f "${RUNTIME_DIR}/session.argos" "${RUNTIME_DIR}/indoor.gltf" \
      "${RUNTIME_DIR}/indoor.bin" "${RUNTIME_DIR}/indoor_collision.gltf" \
      "${RUNTIME_DIR}/indoor_collision.bin"

echo "[sim] launching session config=${CONFIG}"
ros2 launch swarmdeck_bringup session.launch.py \
  "config:=${CONFIG}" \
  "runtime_dir:=${RUNTIME_DIR}" \
  "launch_argos:=false" \
  "targets:=${TARGETS}" \
  "odometry:=${ODOMETRY}" \
  "headless:=true" \
  &
LAUNCH_PID=$!

cleanup() {
  echo "[sim] shutting down"
  # Let the simulation-only exploration controller send stop_explore while
  # the dashboard and adapter are still available.
  if [ -n "${EXPLORE_PID:-}" ]; then
    kill -TERM "${EXPLORE_PID}" 2>/dev/null || true
    wait "${EXPLORE_PID}" 2>/dev/null || true
  fi
  kill "${ADAPTER_PID:-}" "${LAUNCH_PID}" "${MEDIA_PIDS[@]:-}" 2>/dev/null || true
  wait || true
}
trap cleanup EXIT INT TERM

echo "[sim] waiting ${ADAPTER_DELAY}s for the bridge, SLAM and Nav2 before adapter_sim"
sleep "${ADAPTER_DELAY}"

if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
  echo "[sim] session.launch exited early" >&2
  wait "${LAUNCH_PID}" || true
  exit 1
fi

echo "[sim] starting adapter_sim -> ${BACKEND_HOST}:${BACKEND_PORT}"
ADAPTER_ARGS=(--host "${BACKEND_HOST}" --port "${BACKEND_PORT}")
if [ -n "${SWARMDECK_ROBOT_COUNT:-}" ]; then
  ADAPTER_ARGS+=(--robots "${SWARMDECK_ROBOT_COUNT}")
fi
python3 /app/adapters/adapter_sim/adapter_sim.py "${ADAPTER_ARGS[@]}" &
ADAPTER_PID=$!

if [ "${EXPLORE_SECONDS}" -gt 0 ]; then
  ROBOT_COUNT="${SWARMDECK_ROBOT_COUNT:-$(python3 - "$CONFIG" <<'PY'
import sys, yaml
print((yaml.safe_load(open(sys.argv[1])).get("fleet") or {}).get("robot_count", 4))
PY
)}"
  ROBOT_PREFIX="$(python3 - "$CONFIG" <<'PY'
import sys, yaml
print((yaml.safe_load(open(sys.argv[1])).get("fleet") or {}).get("robot_prefix", "robot_"))
PY
)"
  python3 /app/adapters/adapter_sim/explore_schedule.py \
    --url "ws://${BACKEND_HOST}:${BACKEND_PORT}/ws" \
    --duration "${EXPLORE_SECONDS}" \
    --robots "${ROBOT_COUNT}" \
    --prefix "${ROBOT_PREFIX}" &
  EXPLORE_PID=$!
fi

# Video, the same way a real robot delivers it: H.264 to MediaMTX over RTSP,
# then WHEP to the browser. adapter_sim deliberately sends no images over the
# adapter connection (it runs the detector on them and nothing else), so
# without these the dashboard's camera panel has no source for a simulated
# robot and reports it unavailable.
#
# --raw-topic, not --topic: the ARGoS bridge publishes sensor_msgs/Image, and
# nothing in simulation produces a compressed one.
MEDIA_PIDS=()
if [ "${SWARMDECK_VIDEO:-true}" = "true" ]; then
  COUNT="${SWARMDECK_ROBOT_COUNT:-$(python3 - "$CONFIG" <<'PY'
import sys, yaml
print((yaml.safe_load(open(sys.argv[1])).get("fleet") or {}).get("robot_count", 4))
PY
)}"
  PREFIX="$(python3 - "$CONFIG" <<'PY'
import sys, yaml
print((yaml.safe_load(open(sys.argv[1])).get("fleet") or {}).get("robot_prefix", "robot_"))
PY
)"
  for i in $(seq 0 $((COUNT - 1))); do
    RID="${PREFIX}${i}"
    echo "[sim] video ${RID} -> rtsp://${MEDIA_HOST:-mediamtx}:${MEDIA_RTSP_PORT:-8554}/${RID}"
    python3 /app/adapters/media/ros2_rtsp.py \
      --robot-id "${RID}" \
      --topic "/${RID}/camera/image/compressed" \
      --raw-topic "/${RID}/camera/image" \
      --rtsp-url "rtsp://${MEDIA_HOST:-mediamtx}:${MEDIA_RTSP_PORT:-8554}/${RID}" \
      --bitrate-kbps "${VIDEO_BITRATE_KBPS:-500}" \
      --fps "${VIDEO_FPS:-5}" \
      --width "${VIDEO_WIDTH:-320}" \
      --height "${VIDEO_HEIGHT:-240}" &
    MEDIA_PIDS+=($!)
  done
fi

# Exit if either child dies.
while kill -0 "${LAUNCH_PID}" 2>/dev/null && kill -0 "${ADAPTER_PID}" 2>/dev/null; do
  sleep 2
done

if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
  echo "[sim] session.launch ended" >&2
  wait "${LAUNCH_PID}" || true
  exit 1
fi
echo "[sim] adapter_sim ended" >&2
wait "${ADAPTER_PID}" || true
exit 1
