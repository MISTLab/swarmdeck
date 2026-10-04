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


ptree parse(const std::string& text) {
  ptree tree;
  std::istringstream stream(text);
  boost::property_tree::read_json(stream, tree);
  return tree;
}

void BothSolvesProtectOdometryAndPriors(const ptree& evidence) {
  for (const auto& prefix : {std::string(""), std::string("trusted_pre_solve.")}) {
    const auto& config = evidence.get_child(prefix + "gnc_configuration");
    assert(config.get<std::string>("solver") == "LM");
    assert(config.get<std::string>("loss_family") == "TLS");
    assert(config.get<std::string>("threshold_mode") == "per_factor_whitened_cost");
    assert(config.get<int>("frontend_min_inliers") == 18);
    assert(config.get<size_t>("factor_counts.odometry") == 2);
    assert(config.get<size_t>("factor_counts.pose_prior") == 1);
    assert(config.get<size_t>("factor_counts.attitude_prior") == 4);
    size_t threshold_count = 0;
    for (const auto& entry : config.get_child("threshold_values"))
      threshold_count += entry.second.get<size_t>("count");
    assert(threshold_count == config.get<size_t>("factor_counts.total"));
    size_t odometry = 0, priors = 0;
    for (const auto& entry : config.get_child("known_inliers")) {
      const auto& inlier = entry.second;
      assert(inlier.get<double>("min_weight") == 1.0);
      assert(inlier.get<double>("max_weight") == 1.0);
      const auto& kind = entry.first;
      assert(kind != "inter_closure");
      if (kind == "odometry") odometry += inlier.get<size_t>("count");
      if (kind == "pose_prior" || kind == "attitude_prior") priors += inlier.get<size_t>("count");
    }
    assert(config.get_child("known_inlier_exceptions").empty());
    assert(odometry == 2 && priors == 5);
  }
}

void InterClosuresRemainRejectable(const ptree& evidence) {
  bool rejected = false;
  for (const auto& entry : evidence.get_child("gate_decisions")) {
    if (entry.second.get<std::string>("decision") == "refused") rejected = true;
  }
  for (const auto& entry : evidence.get_child("closures")) {
    if (entry.second.get<double>("weight") < 0.5) rejected = true;
  }
  assert(rejected);
  assert(evidence.get<size_t>("gnc_configuration.factor_counts.inter_closure") == 1);
}

void FirstLinkIsNotIndependentEvidence(const ptree& evidence) {
  bool found = false;
  for (const auto& entry : evidence.get_child("gate_decisions")) {
    if (entry.second.get<std::string>("decision") != "first_link") continue;
    const bool first_link = entry.second.get<bool>("first_link");
    const bool independently_verified = entry.second.get<bool>("independently_verified");
    assert(first_link);
    assert(!independently_verified);
    found = true;
  }
  assert(found);
}

// No solve is needed for the size test: GNC initializes protected weights to 1.
// Use the same odometry + per-pose attitude priors as a deployed graph.
std::string sized_configuration(size_t poses, bool inject_exceptions = false) {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values seed;
  auto key = [](size_t i) { return gtsam::LabeledSymbol('x', 'A', i); };
  const auto noise = gtsam::noiseModel::Isotropic::Sigma(6, 0.1);
  graph.addPrior(key(0), gtsam::Pose3(), noise);
  for (size_t i = 0; i < poses; ++i) {
    seed.insert(key(i), gtsam::Pose3());
    graph.emplace_shared<gtsam::Pose3AttitudeFactor>(key(i), gtsam::Unit3(0,0,1),
        gtsam::noiseModel::Isotropic::Sigma(2,0.01), gtsam::Unit3(0,0,1));
    if (i) graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        key(i-1), key(i), gtsam::Pose3(), noise);
  }
  if (inject_exceptions) graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      key(0), key(poses-1), gtsam::Pose3(), noise);
  DiagnosticGncParams params;
  DiagnosticGncParams::IndexVector known;
  for (size_t i = 0; i < graph.size(); ++i) known.push_back(i);
  params.setKnownInliers(known);
  gtsam::GncOptimizer<DiagnosticGncParams> optimizer(graph, seed, params);
  if (inject_exceptions) {
    auto weights = optimizer.getWeights();
    weights(3) = 0.25;  // Odometry 0 -> 1, normally protected at exactly 1.
    optimizer.setWeights(weights);
  }
  return gnc_configuration(graph, optimizer);
}

void CompactEvidenceFor1000Poses() {
  const auto small = sized_configuration(10);
  const auto large = sized_configuration(1000);
  assert(large.size() < 2048);
  assert(large.size() <= small.size() + 64);  // Only count digit widths grow.
  const auto config = parse(large);
  assert(config.get<size_t>("factor_counts.total") == 2000);
  assert(config.get<size_t>("known_inliers.odometry.count") == 999);
  assert(config.get<size_t>("known_inliers.attitude_prior.count") == 1000);
  assert(config.get<size_t>("known_inliers.pose_prior.count") == 1);
  assert(config.get_child("known_inlier_exceptions").empty());
  assert(config.get_child("threshold_values").size() == 2);
  for (const auto& entry : config.get_child("threshold_values"))
    assert(entry.second.get<size_t>("count") == 1000);
  std::cout << "GNC_SIZE poses=1000 bytes=" << large.size() << '\n';
}

void ExceptionsRetainIndices() {
  const auto config = parse(sized_configuration(1000, true));
  assert(config.get<double>("known_inliers.odometry.min_weight") == 0.25);
  assert(config.get<double>("known_inliers.odometry.max_weight") == 1.0);
  const auto& exceptions = config.get_child("known_inlier_exceptions");
  assert(exceptions.size() == 2);
  const auto& anomaly = exceptions.front().second;
  assert(anomaly.get<size_t>("index") == 3);
  assert(anomaly.get<std::string>("kind") == "odometry");
  assert(anomaly.get<double>("weight") == 0.25);
  const auto& closure = exceptions.back().second;
  assert(closure.get<size_t>("index") == 2000);
  assert(closure.get<std::string>("kind") == "intra_closure");
  assert(closure.get<double>("weight") == 1.0);
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
  const std::string test = arguments.size() > 1 ? arguments[1] : "all";
  if (test == "CompactEvidenceFor1000Poses" || test == "ExceptionsRetainIndices") {
    if (test == "CompactEvidenceFor1000Poses") CompactEvidenceFor1000Poses();
    else ExceptionsRetainIndices();
    rclcpp::shutdown();
    return 0;
  }
  auto node = make_node("gnc_configuration_test");
  // Production must declare the frontend parameter and consume the YAML override.
  assert(!node->has_parameter("frontend.registration_min_inliers"));
  DecentralizedPGO manager(node);
  auto key=[](int r,int i){return gtsam::LabeledSymbol(GRAPH_LABEL, ROBOT_LABEL(r),i);};
  auto pose=[](double x){return gtsam::Pose3(gtsam::Rot3(),gtsam::Point3(x,0,0));};
  auto graph=boost::make_shared<gtsam::NonlinearFactorGraph>();
  auto initial=boost::make_shared<gtsam::Values>();
  const auto noise=manager.default_noise_model_;
  for (int r=0; r<2; ++r) {
    graph->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key(r,0),key(r,1),pose(1),noise);
    for (int i=0; i<2; ++i) {
      initial->insert(key(r,i),pose(i+10*r));
      graph->emplace_shared<gtsam::Pose3AttitudeFactor>(key(r,i),gtsam::Unit3(0,0,1),
          gtsam::noiseModel::Isotropic::Sigma(2,0.01),gtsam::Unit3(0,0,1));
    }
  }
  graph->addPrior(key(0,0),pose(0),noise);
  graph->emplace_shared<StampedBetweenFactor>(key(0,0),key(1,0),pose(10),noise,1);
  graph->emplace_shared<StampedBetweenFactor>(key(0,1),key(1,1),pose(100),noise,2);
  manager.optimize(graph,initial);
  assert(manager.optimization_succeeded_);
  const auto evidence=parse(manager.closure_diagnostics_json_);
  if(test=="all" || test=="BothSolvesProtectOdometryAndPriors") BothSolvesProtectOdometryAndPriors(evidence);
  if(test=="all" || test=="InterClosuresRemainRejectable") InterClosuresRemainRejectable(evidence);
  if(test=="all" || test=="FirstLinkIsNotIndependentEvidence") FirstLinkIsNotIndependentEvidence(evidence);
  std::cout << "GNC_EVIDENCE " << manager.closure_diagnostics_json_ << '\n';
  rclcpp::shutdown();
}
