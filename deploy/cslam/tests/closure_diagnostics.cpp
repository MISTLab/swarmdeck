#include <cslam/back_end/closure_diagnostics.h>
#include <cassert>
#include <iostream>
int main() {
  gtsam::NonlinearFactorGraph graph;
  auto key = [](char robot, int i) { return gtsam::LabeledSymbol('x', robot, i); };
  auto noise = gtsam::noiseModel::Isotropic::Sigma(6, 0.1);
  graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key('A', 0), key('A', 1), gtsam::Pose3(), noise);
  graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key('A', 152), key('D', 144), gtsam::Pose3(gtsam::Rot3(),gtsam::Point3(.1234567,0,0)), noise);
  gtsam::Vector weights(2); weights << 1.0, 0.25;
  const auto json = cslam::closure_diagnostics(graph, weights);
  assert(json.find("\"weight\":0.25") != std::string::npos);
  assert(json.find("\"from\":[0,152]") != std::string::npos);
  assert(json.find("\"to\":[3,144]") != std::string::npos);
  assert(json.find("\"from\":[0,0]") == std::string::npos);
  assert(json.find("\"translation\":[0.1235,0,0]") != std::string::npos);
  assert(cslam::diagnostic_number(std::numeric_limits<double>::infinity()) == "null");
  assert(cslam::diagnostic_radians(std::numeric_limits<double>::quiet_NaN()) == "null");
  weights(1) = std::numeric_limits<double>::infinity();
  assert(cslam::closure_diagnostics(graph, weights).find("\"weight\":null") != std::string::npos);
  // Change runtime parameters to catch evidence that merely repeats defaults.
  gtsam::NonlinearFactorGraph runtime_graph;
  runtime_graph.addPrior(key('A', 0), gtsam::Pose3(), noise);
  gtsam::Values seed;
  seed.insert(key('A', 0), gtsam::Pose3());
  cslam::DiagnosticGncParams params;
  params.setLossType(gtsam::GM);
  params.muStep = 1.7;
  params.maxIterations = 23;
  params.relativeCostTol = 0.002;
  params.weightsTol = 0.003;
  params.baseOptimizerParams.maxIterations = 17;
  params.setKnownInliers({0});
  gtsam::GncOptimizer<cslam::DiagnosticGncParams> optimizer(runtime_graph, seed, params);
  optimizer.setInlierCostThresholds(7.5);
  optimizer.optimize();
  const auto evidence = cslam::gnc_configuration(runtime_graph, optimizer);
  assert(evidence.find("\"loss_family\":\"GM\"") != std::string::npos);
  assert(evidence.find("\"max_iterations\":23") != std::string::npos);
  assert(evidence.find("\"lm_max_iterations\":17") != std::string::npos);
  assert(evidence.find("\"threshold_values\":[{\"value\":7.5,\"count\":1}]") != std::string::npos);
  assert(evidence.find("\"frontend_min_inliers\":null") != std::string::npos);
  assert(evidence.find("\"frontend_min_inliers_reason\":\"parameter_unavailable\"") != std::string::npos);
  assert(evidence.find("\"pose_prior\":{\"count\":1,\"min_weight\":1,\"max_weight\":1}") != std::string::npos);
  std::cout << json << std::endl;
}
