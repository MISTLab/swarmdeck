#include <cslam/back_end/decentralized_pgo.h>
#include "configured_noise.h"
#include <algorithm>
#include <cassert>
#include <iostream>

using namespace cslam;

std::shared_ptr<rclcpp::Node> make_node(const std::string &name = "graph_inliers_test") {
  auto node = std::make_shared<rclcpp::Node>(name, "/r0", test_model_options(true));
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

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = make_node("gate_wire_test");
  DecentralizedPGO manager(node);
  manager.gate_parameters_ = GateParameters::simulation();
  auto key=[](int r,int i){return gtsam::LabeledSymbol(GRAPH_LABEL, ROBOT_LABEL(r),i);};
  auto pose=[](double x,double yaw=0.0){return gtsam::Pose3(gtsam::Rot3::Rz(yaw),gtsam::Point3(x,0,0));};
  auto graph=boost::make_shared<gtsam::NonlinearFactorGraph>();
  auto initial=boost::make_shared<gtsam::Values>();
  const auto noise=manager.default_noise_model_;
  graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key(0,0),key(0,152),pose(45),noise);
  graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key(3,0),key(3,144),pose(35,14.5*M_PI/180),noise);
  graph->emplace_shared<StampedBetweenFactor>(key(0,0),key(3,0),pose(12.8),noise,1);
  graph->emplace_shared<StampedBetweenFactor>(key(0,152),key(3,144),pose(.2,31.8*M_PI/180),noise,252600000000ULL);
  configured_noise(manager, *graph);
  for (size_t i=0;i<2;++i) {
    const auto* b=dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3>*>((*graph)[i].get());
    (*graph)[i]=boost::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        b->key1(),b->key2(),b->measured(),manager.backend_noise_.odometry(b->measured().translation().norm()));
  }
  auto wire=gtsam_factors_to_msg(graph);
  assert(wire.back().stamp_ns == 252600000000ULL);
  graph=edges_msg_to_gtsam(wire);
  assert(dynamic_cast<StampedBetweenFactor*>(graph->back().get())->stamp_ns==252600000000ULL);
  graph->addPrior(key(0,0),pose(0),noise);
  // Deliberately inconsistent, mixed-generation initial values: not a reference.
  for(auto k:graph->keys()) initial->insert(k,pose(900,1));
  auto result=manager.optimize(graph,initial);
  assert(manager.optimization_succeeded_);
  auto relative=result.at<gtsam::Pose3>(key(0,152)).between(result.at<gtsam::Pose3>(key(3,144)));
  assert(std::abs(relative.x()-2.8)<1e-5);
  assert(manager.closure_diagnostics_json_.find("refused")!=std::string::npos);
  assert(manager.closure_diagnostics_json_.find("\"weight\"")!=std::string::npos);
  // A failed trusted pre-solve cannot succeed or publish fallback estimates.
  graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key(1,9),key(1,10),pose(1),noise);
  manager.optimization_succeeded_=false;
  manager.optimize(graph,initial);
  assert(!manager.optimization_succeeded_);
  assert(manager.pre_solve_failures_.load()==1);
  manager.odometry_pose_estimates_->insert(key(0,1),pose(1));
  manager.optimizer_state_=OptimizerState::START_OPTIMIZATION;
  manager.start_optimization();
  assert(manager.optimizer_state_==OptimizerState::IDLE);
  assert(manager.missing_keyframe0_skips_.load()==1);
  std::string status;
  auto subscriber=node->create_subscription<std_msgs::msg::String>(
      "cslam/backend_status", rclcpp::QoS(1).transient_local(),
      [&](std_msgs::msg::String::ConstSharedPtr m){status=m->data;});
  manager.heartbeat_timer_callback();
  for(int i=0;i<100 && status.empty();++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  assert(status.find("\"pre_solve_failures\":1")!=std::string::npos);
  assert(status.find("\"missing_keyframe0_skips\":1")!=std::string::npos);
  assert(status.find("\"mission_id\":\"native-test\"")!=std::string::npos);
  rclcpp::shutdown();
  std::cout << "Optimizer gate and measurement-stamp wire roundtrip passed\n";
}
