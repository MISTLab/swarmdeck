#!/usr/bin/env bash
# The drone adapter's ordered EGO commands against a real EGO-Planner, in
# containers (tests/integration/ego_ordered_commands.py says what it checks).
#
#   EGO_IT_DRONE_IMAGE=swarmdeck-drone:<tag> EGO_IT_SIM_IMAGE=swarmdeck-sim:<tag> \
#     tests/integration/ego_ordered_commands.sh
#
# Not part of the pytest gate: it needs Docker and both images, built from
# this checkout (deploy/docker/Dockerfile.drone, Dockerfile.sim). It starts
# no simulator and takes no stack lock: EGO runs alone in a --network none
# container on a private ROS domain (EGO_IT_DOMAIN, default 191), and the
# adapter joins that container's network and IPC namespaces, as the sim
# stack's drone service joins the sim's. Mounts mirror
# deploy/compose/docker-compose.yml, so the checkout's configs, launch and
# adapter code run against the images' EGO and traj_utils messages.
#
# Steps: the two images' traj_utils type hashes must be equal; EGO starts
# from drone.launch.py with configs/5robot_subt_drone.yaml and must have
# fsm/ordered_commands true; then the incident phase, a restarted adapter,
# and a restarted adapter whose clock was set back, against the same EGO;
# then EGO killed with SIGKILL mid-goal (lane ego-health): the launch must
# respawn it, and the adapter's health watch must see it down and back.
# Last, EGO from configs/1drone_subt.yaml (fsm/ordered_commands false) and
# the adapter's legacy link. Exit status 0 when every step passes.
# EGO_IT_LOG_DIR keeps EGO's logs.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DRONE_IMAGE="${EGO_IT_DRONE_IMAGE:-swarmdeck-drone:local}"
SIM_IMAGE="${EGO_IT_SIM_IMAGE:-swarmdeck-sim:local}"
DOMAIN="${EGO_IT_DOMAIN:-191}"
LOG_DIR="${EGO_IT_LOG_DIR:-}"
NAME="ego-ordered-it-$$"
STATE="$NAME-state"
DDS=/app/deploy/dds/fastdds_large_data.xml
failed=0

stop_ego() {
  if [ -n "$LOG_DIR" ]; then
    mkdir -p "$LOG_DIR"
    docker logs "$NAME" > "$LOG_DIR/ego-$1.log" 2>&1 || true
  fi
  docker rm -f "$NAME" > /dev/null 2>&1 || true
}
cleanup() {
  stop_ego last
  docker volume rm "$STATE" > /dev/null 2>&1 || true
}
trap cleanup EXIT

step() { echo "== $*"; }
fail() { echo "FAIL: $*"; failed=1; }

step "traj_utils type hashes: $DRONE_IMAGE vs $SIM_IMAGE"
type_hash() {
  docker run --rm --entrypoint cat "$1" "$2" \
    | python3 -c 'import json, sys; print(json.load(sys.stdin)["type_hashes"][0]["hash_string"])'
}
for message in PlannerCommand CommandState Bspline MultiBsplines DataDisp; do
  drone=$(type_hash "$DRONE_IMAGE" "/opt/ego/install/traj_utils/share/traj_utils/msg/$message.json")
  sim=$(type_hash "$SIM_IMAGE" "/opt/swarmdeck-ego-msgs/share/traj_utils/msg/$message.json")
  echo "$message drone $drone sim $sim"
  if [ -z "$drone" ] || [ "$drone" != "$sim" ]; then
    fail "traj_utils/$message differs between the images"
  fi
done

# start_ego CONFIG ROBOT: EGO as the sim stack's drone service runs it;
# prints its fsm/ordered_commands.
start_ego() {
  docker run -d --name "$NAME" --network none --ipc shareable --shm-size 2g \
    -e ROS_DOMAIN_ID="$DOMAIN" \
    -e FASTRTPS_DEFAULT_PROFILES_FILE="$DDS" \
    -e SWARMDECK_CONFIG="/app/configs/$1" \
    -v "$REPO/configs:/app/configs:ro" \
    -v "$REPO/deploy/drone:/app/deploy/drone:ro" \
    -v "$REPO/deploy/dds:/app/deploy/dds:ro" \
    -v "$REPO/swarmdeck_ros/src:/app/swarmdeck_ros/src:ro" \
    -v "$REPO/adapters/protocol:/app/adapters/protocol:ro" \
    -v "$REPO/adapters/drone_config.py:/app/adapters/drone_config.py:ro" \
    "$DRONE_IMAGE" bash -lc "source /opt/ros/jazzy/setup.bash \
      && source /opt/ego/install/setup.bash \
      && exec ros2 launch /app/deploy/drone/drone.launch.py" > /dev/null \
    || { echo "FAIL: EGO did not start"; exit 1; }
  local value=""
  for _ in $(seq 60); do
    value=$(docker exec "$NAME" bash -lc "source /opt/ros/jazzy/setup.bash \
      && source /opt/ego/install/setup.bash \
      && ros2 param get /$2/ego/ego_planner fsm/ordered_commands" 2>/dev/null \
      | grep -o "Boolean value is: [A-Za-z]*")
    [ -n "$value" ] && break
    sleep 1
  done
  echo "${value:-<no answer>}"
}

docker volume create "$STATE" > /dev/null
step "EGO from drone.launch.py, configs/5robot_subt_drone.yaml"
ordered=$(start_ego 5robot_subt_drone.yaml robot_4)
echo "fsm/ordered_commands: $ordered"
[ "$ordered" = "Boolean value is: True" ] || fail "EGO is not in ordered mode"

adapter() {
  docker run --rm --network "container:$NAME" --ipc "container:$NAME" \
    -e ROS_DOMAIN_ID="$DOMAIN" \
    -e FASTRTPS_DEFAULT_PROFILES_FILE="$DDS" \
    -e SWARMDECK_ADAPTER_STATE_DIR=/app/sessions/adapter-state \
    -v "$STATE:/app/sessions/adapter-state" \
    -v "$REPO/adapters:/app/adapters:ro" \
    -v "$REPO/deploy/dds:/app/deploy/dds:ro" \
    -v "$REPO/tests/integration/ego_ordered_commands.py:/app/tests/integration/ego_ordered_commands.py:ro" \
    --entrypoint bash "$SIM_IMAGE" -lc "source /opt/ros/jazzy/setup.bash \
      && source /app/swarmdeck_ros/install/setup.bash \
      && exec python3 /app/tests/integration/ego_ordered_commands.py $*"
}

step "incident: A unreachable, then B, cancel, C"
adapter --phase incident || fail "incident"
echo "EGO's memory after the incident (RSS kB, VSZ kB):" \
  $(docker exec "$NAME" ps -o rss=,vsz= -C ego_planner_nod)
step "adapter restart"
adapter --phase restart || fail "adapter restart"
step "adapter restart, clock set back"
adapter --phase restart --clock-rollback || fail "adapter restart, clock set back"

step "EGO's log"
astar=$(docker logs "$NAME" 2>&1 | grep -c "a star error")
echo "a star errors: $astar"
[ "$astar" -gt 0 ] || fail "EGO never ran a failing A* for the unreachable goals"
if docker logs "$NAME" 2>&1 | grep -q "process has died"; then
  fail "an EGO process died"
fi

step "respawn: EGO killed mid-goal, respawned by the launch"
before=$(docker exec "$NAME" pgrep -x ego_planner_nod)
respawn_log=$(mktemp)
adapter --phase respawn > "$respawn_log" 2>&1 &
respawn_pid=$!
for _ in $(seq 180); do
  grep -q KILL_EGO_NOW "$respawn_log" && break
  kill -0 "$respawn_pid" 2> /dev/null || break
  sleep 0.5
done
if grep -q KILL_EGO_NOW "$respawn_log"; then
  docker exec "$NAME" pkill -9 -x ego_planner_nod || fail "could not kill EGO"
fi
wait "$respawn_pid" || fail "respawn"
cat "$respawn_log"
rm -f "$respawn_log"
after=$(docker exec "$NAME" pgrep -x ego_planner_nod)
echo "EGO pid before the kill $before, after $after"
[ -n "$after" ] && [ "$after" != "$before" ] || fail "EGO was not respawned"
docker logs "$NAME" 2>&1 | grep -q "ego_planner_node-1\]: process has died" \
  || fail "the launch did not see EGO die"
stop_ego ordered

step "EGO from drone.launch.py, configs/1drone_subt.yaml (legacy)"
ordered=$(start_ego 1drone_subt.yaml robot_0)
echo "fsm/ordered_commands: $ordered"
[ "$ordered" = "Boolean value is: False" ] || fail "EGO is not in legacy mode"
step "legacy: goal and cancel topics"
adapter --phase legacy || fail "legacy"
if docker logs "$NAME" 2>&1 | grep -q "process has died"; then
  fail "an EGO process died"
fi

if [ "$failed" -ne 0 ]; then
  echo "FAIL"
  exit 1
fi
echo "PASS"
