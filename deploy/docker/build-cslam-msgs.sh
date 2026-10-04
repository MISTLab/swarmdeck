#!/usr/bin/env bash
set -eo pipefail

revision="${1:?C-SLAM interfaces revision is required}"
repository="${2:?C-SLAM interfaces repository is required}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

# Only the pinned interface repository is fetched: no optimizer in the sim.
workspace=/tmp/cslam-msgs-workspace
source_dir="$workspace/src/cslam_interfaces"
git init --quiet "$source_dir"
git -C "$source_dir" fetch --quiet --depth 1 "$repository" "$revision"
git -C "$source_dir" checkout --quiet FETCH_HEAD

# Ordered interface-touching subset of Dockerfile.cslam's patch chain.
# Include the CMake hunks as well as the messages (e.g. RobotHeartbeat).
patches=(
  cslam-solution-version.patch
  cslam-map-epoch.patch
  cslam-optimizer-election.patch
  cslam-closure-instrumentation.patch
  cslam-inter-robot-gate.patch
)
for patch in "${patches[@]}"; do
  git -C "$workspace/src" apply --include='cslam_interfaces/*' \
    "/tmp/cslam-msgs-patches/$patch"
done

cd "$workspace"
colcon build --packages-select cslam_common_interfaces --merge-install \
  --executor sequential \
  --install-base /opt/swarmdeck-cslam-msgs \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cd /
rm -rf "$workspace" /tmp/cslam-msgs-patches
