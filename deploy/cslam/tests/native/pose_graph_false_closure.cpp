#include <cslam/back_end/decentralized_pgo.h>
#include "configured_noise.h"
#include <boost/property_tree/json_parser.hpp>
#include <cassert>
#include <iostream>
#include <sstream>
using namespace cslam;
using boost::property_tree::ptree;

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
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  const bool redundant = args.at(1) == "RedundantWrongMeasurementRejectedOrQuantified";
  auto node = make_node("false_closure_test");
  DecentralizedPGO manager(node);
  auto key=[](int r,int i){return gtsam::LabeledSymbol(GRAPH_LABEL, ROBOT_LABEL(r),i);};
  auto pose=[](double x,double yaw=0.0){return gtsam::Pose3(gtsam::Rot3::Rz(yaw),gtsam::Point3(x,0,0));};
  auto graph=boost::make_shared<gtsam::NonlinearFactorGraph>();
  auto initial=boost::make_shared<gtsam::Values>();
  const auto noise=manager.default_noise_model_;
  for(int r=0;r<2;++r) {
    graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key(r,0),key(r,1),pose(1),noise);
    for(int i=0;i<2;++i) {
      initial->insert(key(r,i),pose(i+10*r));
      graph->emplace_shared<gtsam::Pose3AttitudeFactor>(key(r,i),gtsam::Unit3(0,0,1),
          gtsam::noiseModel::Isotropic::Sigma(2,0.01),gtsam::Unit3(0,0,1));
    }
  }
  graph->addPrior(key(0,0),pose(0),noise);
  // C-SLAM deduplicates identical endpoint pairs before gating. Establish
  // connectivity through a different pair so the injected edge is evaluated.
  if(redundant) graph->emplace_shared<StampedBetweenFactor>(key(0,0),key(1,0),pose(10),noise,1);
  // Original relative translation is 10 m and yaw 0. Inject +10 m, +20 degrees.
  graph->emplace_shared<StampedBetweenFactor>(key(0,1),key(1,1),pose(20,M_PI/9),noise,2);
  configured_noise(manager, *graph);
  const auto result=manager.optimize(graph,initial);
  assert(manager.optimization_succeeded_);
  ptree evidence;
  std::istringstream stream(manager.closure_diagnostics_json_);
  boost::property_tree::read_json(stream,evidence);
  bool rejected=false, first_link=false;
  for(const auto& entry:evidence.get_child("gate_decisions")) {
    if(entry.second.get<uint64_t>("stamp_ns")!=2) continue;
    rejected=entry.second.get<std::string>("decision")=="refused";
    first_link=entry.second.get<bool>("first_link");
  }
  for(const auto& entry:evidence.get_child("closures")) {
    // The injected registration has keyframe 1 at both ends.
    if(entry.second.get_child("from").back().second.get_value<int>()==1 &&
       entry.second.get<double>("weight")<0.5) rejected=true;
  }
  double squares=0, maximum=0;
  for(int i=0;i<2;++i) {
    const double displacement=(result.at<gtsam::Pose3>(key(1,i)).translation()-
                               initial->at<gtsam::Pose3>(key(1,i)).translation()).norm();
    squares+=displacement*displacement;
    maximum=std::max(maximum,displacement);
  }
  const double rms=std::sqrt(squares/2);
  assert(std::isfinite(rms) && std::isfinite(maximum));
  if(redundant) assert(rejected);
  else {
    assert(first_link && !rejected);
    assert(rms>0 && maximum>0);
  }
  std::cout << "FALSE_CLOSURE rejected=" << rejected << " rms_displacement_m=" << rms
            << " max_displacement_m=" << maximum << '\n';
  std::cout << "GNC_EVIDENCE " << manager.closure_diagnostics_json_ << '\n';
  rclcpp::shutdown();
}
