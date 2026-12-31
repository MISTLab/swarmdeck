#include <cslam/back_end/decentralized_pgo.h>
#include "configured_noise.h"
#include <algorithm>
#include <cassert>
#include <iostream>

using namespace cslam;

std::shared_ptr<rclcpp::Node> make_node(const std::string &name = "graph_inliers_test") {
  auto node = std::make_shared<rclcpp::Node>(name, "/r0", test_model_options());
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
  configured_noise(manager, *graph);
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

gtsam::LabeledSymbol pose_key(int robot, int i) {
  return gtsam::LabeledSymbol(GRAPH_LABEL, ROBOT_LABEL(robot), i);
}

// Angle between the gravity directions two attitudes see in the body frame.
// A yaw-only correction of an odometry frame leaves it at zero.
double gravity_change_deg(const gtsam::Rot3 &odometry, const gtsam::Rot3 &estimate) {
  const gtsam::Point3 up(0, 0, 1);
  const gtsam::Point3 a = odometry.unrotate(up);
  const gtsam::Point3 b = estimate.unrotate(up);
  return std::atan2(a.cross(b).norm(), a.dot(b)) * 180 / M_PI;
}

// Gravity-aligned odometry of a robot that drives level, climbs a 2-degree
// slope with 1.5 degrees of camber (2.5 degrees of tilt, inside the old
// level gate), crosses a 10-degree bump halfway up and returns to level.
gtsam::Values slope_odometry(int robot) {
  gtsam::Values values;
  gtsam::Pose3 pose;
  for (int i = 0; i < 200; ++i) {
    double pitch_deg = 0, roll_deg = 0;
    if (i >= 40 && i < 160) { pitch_deg = -2.0; roll_deg = 1.5; }
    if (i >= 95 && i < 105) pitch_deg = -10.0;
    const auto attitude = gtsam::Rot3::Ypr(
        0.005 * i, pitch_deg * M_PI / 180, roll_deg * M_PI / 180);
    const gtsam::Point3 position = i == 0 ? gtsam::Point3(0, 0, 0)
        : pose.translation() + pose.rotation().rotate(gtsam::Point3(0.5, 0, 0));
    pose = gtsam::Pose3(attitude, position);
    values.insert(pose_key(robot, i), pose);
  }
  return values;
}

// Level odometry with a gentle yaw drift.
gtsam::Values level_odometry(int robot) {
  gtsam::Values values;
  for (int i = 0; i < 200; ++i)
    values.insert(pose_key(robot, i), gtsam::Pose3(gtsam::Rot3::Rz(-0.003 * i),
                                                  gtsam::Point3(0.5 * i, 0, 0)));
  return values;
}

void add_odometry(gtsam::NonlinearFactorGraph &graph, const gtsam::Values &odometry,
                  int robot, const gtsam::SharedNoiseModel &noise) {
  for (size_t i = 1; i < odometry.size(); ++i)
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        pose_key(robot, i - 1), pose_key(robot, i),
        odometry.at<gtsam::Pose3>(pose_key(robot, i - 1))
            .between(odometry.at<gtsam::Pose3>(pose_key(robot, i))),
        noise);
}

// Largest change of a pose's gravity direction from its odometry, skipping
// poses within `margin` keyframes of an accepted closure's endpoint.
double max_gravity_change_deg(const gtsam::Values &odometry, const gtsam::Values &result,
                              const std::vector<int> &endpoints = {}, int margin = 0) {
  double worst = 0;
  for (const auto &key_value : odometry) {
    const int index = gtsam::LabeledSymbol(key_value.key).index();
    if (std::any_of(endpoints.begin(), endpoints.end(),
                    [&](int endpoint) { return std::abs(index - endpoint) <= margin; }))
      continue;
    worst = std::max(worst, gravity_change_deg(
        odometry.at<gtsam::Pose3>(key_value.key).rotation(),
        result.at<gtsam::Pose3>(key_value.key).rotation()));
  }
  return worst;
}

// Robot 0 alone on the slope and the bump, no closures: every pose, sloped
// or not, must keep the attitude its odometry measured.
bool slope_keeps_odometry_attitude() {
  auto node = make_node("graph_slope_test");
  DecentralizedPGO manager(node);
  const auto odometry = slope_odometry(0);
  manager.odometry_pose_estimates_->insert(odometry);
  add_odometry(*manager.pose_graph_, odometry, 0, manager.default_noise_model_);
  *manager.current_pose_estimates_ = odometry;
  configured_noise(manager, *manager.pose_graph_);
  manager.start_optimization();
  manager.optimization_result_.wait();
  const auto result = manager.optimization_result_.get();
  assert(manager.optimization_succeeded_);
  const double change = max_gravity_change_deg(odometry, result);
  std::cout << "slope and bump: max attitude change=" << change << " deg" << std::endl;
  return change < 0.1;
}

// Robot 0 on the slope, robot 1 level in its own gravity-aligned odometry
// frame. Four mutually consistent inter-robot closures place robot 1 with a
// 1.8-degree roll and pitch error, as a scan registration can; a cluster of
// six aliases on robot 0 adds a tilt with a 90-degree heading error. Neither
// may tilt either chain. Without the prior robot 1's whole chain rotates by
// the 1.8 degrees. With it, the accepted closures still bend each pose they
// touch (about 0.4 degrees against equal odometry and prior sigmas), which
// fades below 0.03 degrees within three keyframes, so the chain check
// skips those poses and the bend is bounded on its own.
bool closures_cannot_tilt_chains() {
  auto node = make_node("graph_closure_tilt_test");
  DecentralizedPGO manager(node);
  const auto odometry0 = slope_odometry(0);
  const auto odometry1 = level_odometry(1);
  manager.odometry_pose_estimates_->insert(odometry0);
  add_odometry(*manager.pose_graph_, odometry0, 0, manager.default_noise_model_);
  *manager.current_pose_estimates_ = odometry0;
  const gtsam::Pose3 false_frame(gtsam::Rot3::Ypr(M_PI / 2, 0.05, -0.04),
                                 gtsam::Point3(30, -60, 2));
  for (int i = 0; i < 6; ++i) {
    const auto later = odometry0.at<gtsam::Pose3>(pose_key(0, 150 + i));
    const auto earlier = odometry0.at<gtsam::Pose3>(pose_key(0, 50 + i));
    manager.pose_graph_->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        pose_key(0, 150 + i), pose_key(0, 50 + i),
        false_frame.compose(later).between(earlier), manager.default_noise_model_);
  }
  auto graph1 = boost::make_shared<gtsam::NonlinearFactorGraph>();
  add_odometry(*graph1, odometry1, 1, manager.default_noise_model_);
  const gtsam::Pose3 tilted_placement(
      gtsam::Rot3::Ypr(1.0, 1.5 * M_PI / 180, 1.0 * M_PI / 180),
      gtsam::Point3(20, 5, 0.5));
  const int closures[4][2] = {{60, 10}, {80, 20}, {120, 30}, {140, 40}};
  for (const auto &pair : closures) {
    graph1->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        pose_key(0, pair[0]), pose_key(1, pair[1]),
        odometry0.at<gtsam::Pose3>(pose_key(0, pair[0])).between(
            tilted_placement.compose(odometry1.at<gtsam::Pose3>(pose_key(1, pair[1])))),
        manager.default_noise_model_);
  }
  manager.current_neighbors_ids_.robots.ids = {1};
  manager.connected_robots_.insert(1);
  manager.received_pose_graphs_connectivity_[1] = {0};
  configured_noise(manager, *graph1);
  manager.other_robots_graph_and_estimates_[1] = {
      graph1, boost::make_shared<gtsam::Values>(odometry1)};
  configured_noise(manager, *manager.pose_graph_);
  manager.start_optimization();
  manager.optimization_result_.wait();
  const auto result = manager.optimization_result_.get();
  assert(manager.optimization_succeeded_);
  const double change0 = max_gravity_change_deg(odometry0, result, {60, 80, 120, 140}, 3);
  const double change1 = max_gravity_change_deg(odometry1, result, {10, 20, 30, 40}, 3);
  const double bend = std::max(max_gravity_change_deg(odometry0, result),
                               max_gravity_change_deg(odometry1, result));
  std::cout << "tilted closures: max attitude change robot 0=" << change0
            << " deg, robot 1=" << change1 << " deg; at closure endpoints "
            << bend << " deg" << std::endl;
  return change0 < 0.1 && change1 < 0.1 && bend < 0.6;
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
  configured_noise(manager, *manager.pose_graph_);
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
  std::cout << "Alias diagnostics: " << manager.closure_diagnostics_json_ << std::endl;
  std::cout << "400 keyframes, 6 false closures: odometry violations=" << violations
            << ", max translation=" << max_translation
            << " m, max rotation=" << max_rotation * 180 / M_PI << " deg" << std::endl;
  const bool two_robot_ok = two_robot_inliers(manager);
  const bool slope_ok = slope_keeps_odometry_attitude();
  const bool closures_ok = closures_cannot_tilt_chains();
  rclcpp::shutdown();
  return violations == 0 && two_robot_ok && slope_ok && closures_ok ? 0 : 1;
}
