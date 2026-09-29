#pragma once
#include <cslam/back_end/decentralized_pgo.h>
#include <cstdlib>

// These fixtures assemble factors directly. Apply the selected production noise
// model too, otherwise setting the simulation parameter would test only the gate.
inline rclcpp::NodeOptions test_model_options(bool simulation = std::getenv("CSLAM_TEST_SIMULATION") != nullptr) {
  return rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("backend.use_simulation_model", simulation)});
}
inline void configured_noise(cslam::DecentralizedPGO& manager,
                             gtsam::NonlinearFactorGraph& graph) {
  for (auto& factor : graph) {
    const auto* b = dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3>*>(factor.get());
    if (!b) continue;
    const auto noise = cslam::odometry_factor(*b)
        ? manager.backend_noise_.odometry(b->measured().translation().norm())
        : manager.backend_noise_.closure();
    const auto* stamped = dynamic_cast<const cslam::StampedBetweenFactor*>(b);
    factor = boost::make_shared<cslam::StampedBetweenFactor>(
        b->key1(), b->key2(), b->measured(), noise, stamped ? stamped->stamp_ns : 0);
  }
}
