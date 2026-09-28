cmake_minimum_required(VERSION 3.16)
project(cslam_native_regression)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
foreach(dependency rclcpp tf2_ros cslam_common_interfaces geometry_msgs nav_msgs sensor_msgs std_msgs diagnostic_msgs)
  find_package(${dependency} REQUIRED)
endforeach()
find_package(GTSAM REQUIRED)
if(NOT CSLAM_SOURCE)
  set(CSLAM_SOURCE /cslam_ws/src/cslam)
endif()
foreach(test pose_graph_rounds pose_graph_inliers pose_graph_election pose_graph_gate pose_graph_noise)
add_executable(${test}
  ${test}.cpp
  ${CSLAM_SOURCE}/src/back_end/decentralized_pgo.cpp
  ${CSLAM_SOURCE}/src/back_end/gtsam_utils.cpp
  ${CSLAM_SOURCE}/src/back_end/utils/logger.cpp
  ${CSLAM_SOURCE}/src/back_end/utils/simulated_rendezvous.cpp)
target_include_directories(${test} PRIVATE ${CSLAM_SOURCE}/include)
ament_target_dependencies(${test} rclcpp tf2_ros cslam_common_interfaces
  geometry_msgs nav_msgs sensor_msgs std_msgs diagnostic_msgs)
target_link_libraries(${test} gtsam)
# Inspect counters/input state in the test without introducing production seams.
target_compile_options(${test} PRIVATE -fno-access-control)
endforeach()

foreach(test closure_diagnostics inter_robot_gate benchmark_inter_robot_gate backend_noise)
  add_executable(${test} ../${test}.cpp)
  target_include_directories(${test} PRIVATE ${CSLAM_SOURCE}/include)
  target_link_libraries(${test} gtsam)
endforeach()
