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
foreach(test pose_graph_false_closure pose_graph_gnc_configuration pose_graph_rounds pose_graph_inliers pose_graph_election pose_graph_gate pose_graph_noise pose_graph_simulation)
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

# Replay is built with the suite but requires persisted stdin, so is not a CTest.
foreach(test closure_diagnostics inter_robot_gate benchmark_inter_robot_gate backend_noise replay_gate_residuals)
  add_executable(${test} ../${test}.cpp)
  target_include_directories(${test} PRIVATE ${CSLAM_SOURCE}/include)
  target_link_libraries(${test} gtsam)
endforeach()

# Simulation must exercise configured factor noise, not only enable the gate.
enable_testing()
foreach(test pose_graph_inliers pose_graph_rounds pose_graph_election pose_graph_gate pose_graph_noise pose_graph_simulation closure_diagnostics inter_robot_gate backend_noise)
  add_test(NAME ${test} COMMAND ${test})
endforeach()
foreach(test pose_graph_inliers pose_graph_rounds)
  add_test(NAME ${test}_simulation COMMAND ${CMAKE_COMMAND} -E env
    CSLAM_TEST_SIMULATION=1 $<TARGET_FILE:${test}>)
endforeach()
add_test(NAME pose_graph_rounds_residual COMMAND pose_graph_rounds residual)
add_test(NAME pose_graph_rounds_residual_simulation COMMAND ${CMAKE_COMMAND} -E env
  CSLAM_TEST_SIMULATION=1 $<TARGET_FILE:pose_graph_rounds> residual)

foreach(case BothSolvesProtectOdometryAndPriors InterClosuresRemainRejectable FirstLinkIsNotIndependentEvidence)
  add_test(NAME GncConfiguration.${case} COMMAND pose_graph_gnc_configuration ${case}
    --ros-args --params-file /cslam_ws/install/swarmdeck_cslam/share/swarmdeck_cslam/config/cslam_lidar.yaml)
endforeach()

foreach(case CompactEvidenceFor1000Poses ExceptionsRetainIndices)
  add_test(NAME GncConfiguration.${case} COMMAND pose_graph_gnc_configuration ${case})
endforeach()

foreach(case RedundantWrongMeasurementRejectedOrQuantified FirstLinkAmbiguityQuantifiesMapDisplacement)
  add_test(NAME FalseClosure.${case} COMMAND pose_graph_false_closure ${case}
    --ros-args --params-file /cslam_ws/install/swarmdeck_cslam/share/swarmdeck_cslam/config/cslam_lidar.yaml)
endforeach()
