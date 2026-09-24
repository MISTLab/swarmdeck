#include <cslam/back_end/decentralized_pgo.h>
#include <cassert>
#include <iostream>

using namespace cslam;

std::shared_ptr<rclcpp::Node> make_node() {
  auto node = std::make_shared<rclcpp::Node>("graph_inliers_test", "/r0");
  node->declare_parameter<int>("max_nb_robots", 2);
  node->declare_parameter<int>("robot_id", 0);
  node->declare_parameter<int64_t>("swarmdeck.map_epoch", 0);
  node->declare_parameter<std::string>("swarmdeck.epoch_state_path", "");
  node->declare_parameter<std::string>("swarmdeck.mission_id", "native-test");
  node->declare_parameter<int>("backend.pose_graph_optimization_start_period_ms", 100000);
  node->declare_parameter<int>("backend.pose_graph_optimization_loop_period_ms", 100000);
  node->declare_parameter<int>("backend.max_waiting_time_sec", 100);
  node->declare_parameter<bool>("backend.enable_broadcast_tf_frames", false);
  node->declare_parameter<double>("backend.upright_prior_sigma_rad", 0.01);
  node->declare_parameter<double>("backend.upright_prior_level_max_rad", 0.05);
  node->declare_parameter<double>("neighbor_management.heartbeat_period_sec", 100.0);
  node->declare_parameter<bool>("evaluation.enable_logs", false);
  node->declare_parameter<std::string>("evaluation.log_folder", "");
  node->declare_parameter<bool>("evaluation.enable_gps_recording", false);
  node->declare_parameter<bool>("evaluation.enable_simulated_rendezvous", false);
  node->declare_parameter<std::string>("evaluation.rendezvous_schedule_file", "");
  node->declare_parameter<bool>("evaluation.enable_pose_timestamps_recording", false);
  node->declare_parameter<bool>("visualization.enable", false);
  node->declare_parameter<int>("visualization.publishing_period_ms", 100000);
  return node;
}

bool two_robot_inliers(DecentralizedPGO &manager) {
  // Extend the actual collected graph (including anchor and attitude priors)
  // with a second robot. Both chains must be protected, not just robot 0's.
  auto graph = boost::make_shared<gtsam::NonlinearFactorGraph>(
      *manager.aggregate_pose_graph_.first);
  auto initial = boost::make_shared<gtsam::Values>(
      *manager.aggregate_pose_graph_.second);
  auto key = [](int robot, int i) {
    return gtsam::LabeledSymbol(GRAPH_LABEL, ROBOT_LABEL(robot), i);
  };
  const gtsam::Pose3 step(gtsam::Rot3(), gtsam::Point3(0.5, 0, 0));
  const auto upright_noise = gtsam::noiseModel::Isotropic::Sigma(2, 0.01);
  const gtsam::Unit3 up(0, 0, 1);
  for (int i = 0; i < 400; ++i) {
    initial->insert(key(1, i),
        gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.5 * i, 10, 0)));
    graph->emplace_shared<gtsam::Pose3AttitudeFactor>(
        key(1, i), up, upright_noise, up);
    if (i > 0)
      graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
          key(1, i - 1), key(1, i), step, manager.default_noise_model_);
  }
  const gtsam::Pose3 false_frame(gtsam::Rot3::Rz(M_PI / 2),
                                 gtsam::Point3(60, -140, 0));
  for (int i = 0; i < 6; ++i) {
    const auto later = initial->at<gtsam::Pose3>(key(1, 300 + i));
    const auto earlier = initial->at<gtsam::Pose3>(key(1, 100 + i));
    graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        key(1, 300 + i), key(1, 100 + i),
        false_frame.compose(later).between(earlier), manager.default_noise_model_);
    // Genuine inter-robot matches constrain the relative component placement.
    graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        key(0, i), key(1, i),
        gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 10, 0)),
        manager.default_noise_model_);
  }
  // Consecutive numeric ids do NOT make a cross-robot factor odometry.
  const gtsam::Pose3 false_inter_robot(gtsam::Rot3::Rz(M_PI / 2),
                                      gtsam::Point3(0.5, 10, 0));
  graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      key(0, 200), key(1, 201), false_inter_robot, manager.default_noise_model_);
  manager.optimization_succeeded_ = false;
  const auto result = manager.optimize(graph, initial);
  assert(manager.optimization_succeeded_);
  int violations[2] = {0, 0};
  for (int robot = 0; robot < 2; ++robot) {
    for (int i = 1; i < 400; ++i) {
      const auto relative = result.at<gtsam::Pose3>(key(robot, i - 1)).between(
          result.at<gtsam::Pose3>(key(robot, i)));
      const auto error = step.between(relative);
      if (error.translation().norm() > 0.1 ||
          gtsam::Rot3::Logmap(error.rotation()).norm() > M_PI / 180)
        ++violations[robot];
    }
  }
  const auto inter_robot_relative = result.at<gtsam::Pose3>(key(0, 200)).between(
      result.at<gtsam::Pose3>(key(1, 201)));
  const double false_rotation_error = gtsam::Rot3::Logmap(
      false_inter_robot.between(inter_robot_relative).rotation()).norm();
  std::cout << "2 robots: odometry violations=" << violations[0] << ","
            << violations[1] << "; false consecutive-id inter-robot residual="
            << false_rotation_error * 180 / M_PI << " deg" << std::endl;
  return violations[0] == 0 && violations[1] == 0 &&
         false_rotation_error > M_PI / 4;
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = make_node();
  DecentralizedPGO manager(node);
  auto key = [](int i) { return gtsam::LabeledSymbol(GRAPH_LABEL, ROBOT_LABEL(0), i); };
  // A 400-keyframe chain with a six-match alias: each later pose is falsely
  // co-located with an earlier pose at a 90-degree heading difference.
  const gtsam::Pose3 step(gtsam::Rot3(), gtsam::Point3(0.5, 0, 0));
  for (int i = 0; i < 400; ++i) {
    manager.odometry_pose_estimates_->insert(
        key(i), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.5 * i, 0, 0)));
    if (i > 0)
      manager.pose_graph_->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
          key(i - 1), key(i), step, manager.default_noise_model_);
  }
  const gtsam::Pose3 false_frame(gtsam::Rot3::Rz(M_PI / 2),
                                 gtsam::Point3(50, -150, 0));
  for (int i = 0; i < 6; ++i) {
    const auto later = manager.odometry_pose_estimates_->at<gtsam::Pose3>(key(300 + i));
    const auto earlier = manager.odometry_pose_estimates_->at<gtsam::Pose3>(key(100 + i));
    // Transform the whole later segment rigidly, so all six aliases agree.
    const auto alias = false_frame.compose(later).between(earlier);
    manager.pose_graph_->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        key(300 + i), key(100 + i), alias, manager.default_noise_model_);
  }
  *manager.current_pose_estimates_ = *manager.odometry_pose_estimates_;
  manager.start_optimization();
  manager.optimization_result_.wait();
  const auto result = manager.optimization_result_.get();
  assert(manager.optimization_succeeded_);
  int violations = 0;
  double max_translation = 0, max_rotation = 0;
  for (int i = 1; i < 400; ++i) {
    const auto relative = result.at<gtsam::Pose3>(key(i - 1)).between(
        result.at<gtsam::Pose3>(key(i)));
    const auto error = step.between(relative);
    const double translation = error.translation().norm();
    const double rotation = gtsam::Rot3::Logmap(error.rotation()).norm();
    max_translation = std::max(max_translation, translation);
    max_rotation = std::max(max_rotation, rotation);
    if (translation > 0.1 || rotation > M_PI / 180) ++violations;
  }
  std::cout << "400 keyframes, 6 false closures: odometry violations=" << violations
            << ", max translation=" << max_translation
            << " m, max rotation=" << max_rotation * 180 / M_PI << " deg" << std::endl;
  const bool two_robot_ok = two_robot_inliers(manager);
  rclcpp::shutdown();
  return violations == 0 && two_robot_ok ? 0 : 1;
}
