#!/usr/bin/env bash
set -eo pipefail

revision="${1:?EGO revision is required}"
repository="${2:?EGO repository is required}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
# The drone adapter speaks EGO-Planner's ordered commands
# (traj_utils/PlannerCommand, traj_utils/CommandState; adapters/ego_link.py).
# EGO's traj_utils package also builds a planning library that needs PCL, so
# build only its messages here: a package of the same name, holding the pinned
# revision's msg/ files unchanged, gives the same types and type hashes as the
# drone image's traj_utils, without compiling the planner.
source_dir=/tmp/ego-msgs-source
git init --quiet "$source_dir"
git -C "$source_dir" fetch --quiet --depth 1 "$repository" "$revision"
git -C "$source_dir" checkout --quiet FETCH_HEAD
messages="$source_dir/src/planner/traj_utils/msg"
for required in PlannerCommand CommandState; do
  if [ ! -f "$messages/$required.msg" ]; then
    echo "EGO revision $revision has no traj_utils/$required" >&2
    exit 1
  fi
done

package=/tmp/ego-msgs-package/traj_utils
mkdir -p "$package/msg"
cp "$messages"/*.msg "$package/msg/"
cat > "$package/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>traj_utils</name>
  <version>0.0.0</version>
  <description>EGO-Planner-Swarm's traj_utils messages only (SwarmDeck adapter).</description>
  <maintainer email="swarmdeck@example.com">SwarmDeck</maintainer>
  <license>GPL-3.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>builtin_interfaces</depend>
  <depend>geometry_msgs</depend>
  <depend>std_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
XML
cat > "$package/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(traj_utils)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
file(GLOB messages RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" msg/*.msg)
rosidl_generate_interfaces(${PROJECT_NAME} ${messages}
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE

cd /tmp/ego-msgs-package
colcon build --packages-select traj_utils --merge-install \
  --executor sequential \
  --install-base /opt/swarmdeck-ego-msgs \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cd /
rm -rf "$source_dir" /tmp/ego-msgs-package
