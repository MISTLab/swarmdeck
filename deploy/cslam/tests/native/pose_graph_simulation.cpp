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
  rclcpp::init(argc,argv);
  for (double spacing : {.25, .5}) {
  const int steps=std::lround(150.0/spacing);
  auto node=make_node("realistic_drift_test");
  DecentralizedPGO manager(node);
  assert(node->get_parameter("backend.use_simulation_model").as_bool());
  auto graph=boost::make_shared<gtsam::NonlinearFactorGraph>();
  auto initial=boost::make_shared<gtsam::Values>();
  auto key=[](int r,int i){return gtsam::LabeledSymbol(GRAPH_LABEL,ROBOT_LABEL(r),i);};
  for(int r=0;r<2;++r) for(int i=0;i<=steps;++i) {
    const double t=i/double(steps), sign=r ? -1.0 : 1.0;
    const gtsam::Pose3 odom(gtsam::Rot3::Rz(sign*t*3*M_PI/180),
                           gtsam::Point3(spacing*i+sign*.5*t,2.8*r,0));
    initial->insert(key(r,i),odom);
    if(i) {
      const auto step=initial->at<gtsam::Pose3>(key(r,i-1)).between(odom);
      graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
          key(r,i-1),key(r,i),step,manager.backend_noise_.odometry(step.translation().norm()));
    }
    graph->emplace_shared<gtsam::Pose3AttitudeFactor>(key(r,i),gtsam::Unit3(0,0,1),
        gtsam::noiseModel::Isotropic::Sigma(2,.01),gtsam::Unit3(0,0,1));
  }
  const gtsam::Pose3 correct(gtsam::Rot3(),gtsam::Point3(0,2.8,0));
  graph->emplace_shared<StampedBetweenFactor>(key(0,0),key(1,0),correct,manager.backend_noise_.closure(),1);
  graph->emplace_shared<StampedBetweenFactor>(key(0,steps),key(1,steps),correct,manager.backend_noise_.closure(),2);
  graph->addPrior(key(0,0),gtsam::Pose3(),manager.default_noise_model_);
  const auto solved=manager.optimize(graph,initial);
  assert(manager.optimization_succeeded_);
  const auto& diagnostics=manager.closure_diagnostics_json_;
  assert(diagnostics.find("\"decision\":\"admitted\"")!=std::string::npos);
  const auto closure=diagnostics.rfind("\"from\":[0,"+std::to_string(steps)+"]");
  assert(closure!=std::string::npos);
  const auto weight_at=diagnostics.find("\"weight\":",closure);
  const double weight=std::stod(diagnostics.substr(weight_at+9));
  assert(weight>.95);
  const auto error=correct.between(solved.at<gtsam::Pose3>(key(0,steps)).between(solved.at<gtsam::Pose3>(key(1,steps))));
  assert(error.translation().norm()<.5);

  std::cout<<"Simulation spacing="<<spacing<<"m: 2 x 150m, .5m/3deg each; correct closure weight="<<weight<<", final residual="<<error.translation().norm()<<"m/"<<gtsam::Rot3::Logmap(error.rotation()).norm()*180/M_PI<<"deg\n";
  }
  rclcpp::shutdown();
}
