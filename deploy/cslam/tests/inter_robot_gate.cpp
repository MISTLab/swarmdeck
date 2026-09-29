#include <cslam/back_end/inter_robot_gate.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <cassert>
#include <iostream>
using namespace cslam;
using Between = gtsam::BetweenFactor<gtsam::Pose3>;
auto key(int robot, int i) { return gtsam::LabeledSymbol('x', 'A' + robot, i); }
double decision_number(const std::string& json, const std::string& field) {
  const auto closure=json.find("\"from\":[0,152]");
  assert(closure!=std::string::npos);
  const std::string marker="\""+field+"\":";
  const auto at=json.find(marker,closure);
  assert(at!=std::string::npos);
  return std::stod(json.substr(at+marker.size()));
}
void near(double actual, double expected, double tolerance=1e-4) {
  assert(std::abs(actual-expected)<=tolerance);
}
void run13_residuals() {
  auto noise = gtsam::noiseModel::Isotropic::Sigma(6, .01);
  // Persisted extrema across all run-13 solves: four wrong admits, then
  // a synthetic 1.15 m slide with little rotation on a short path, and
  // the largest good translation/rotation residuals combined conservatively.
  const double rows[][4] = {{1.1159,7.135,98.8591,0},
      {1.2278,.300,61.0884,0}, {1.2227,.235,49.9192,0},
      {2.4975,.294,47.6964,0}, {1.15,.3,50.,0}, {.13,1.19,47.6964,1}};
  for (const auto& row : rows) {
    gtsam::NonlinearFactorGraph graph;
    auto pose=[](double x,double degrees=0.) {
      return gtsam::Pose3(gtsam::Rot3::Rz(degrees*M_PI/180),gtsam::Point3(x,0,0));
    };
    graph.emplace_shared<Between>(key(0,0),key(0,1),pose(row[2]/2),noise);
    graph.emplace_shared<Between>(key(1,0),key(1,1),pose(row[2]/2),noise);
    graph.emplace_shared<StampedBetweenFactor>(key(0,0),key(1,0),pose(0),noise,1);
    graph.emplace_shared<StampedBetweenFactor>(key(0,1),key(1,1),pose(row[0],row[1]),noise,2);
    auto result=gate_inter_robot_closures(graph,GateParameters::simulation());
    assert((result.decisions.find("\"decision\":\"admitted\"")!=std::string::npos)==bool(row[3]));
  }
}
void run14_on3_rotation_alias() {
  // on-3 (1,174)->(2,136): 1.11 m / 7.39 degrees at 126 m of path.
  // The old 0.02 degrees/m slope admitted it at a 7.56-degree bound.
  auto params = GateParameters::simulation();
  auto old = params;
  old.rotation_per_m = .02*M_PI/180;
  assert(gate_residual_consistent(1.11,7.39*M_PI/180,126.,old));
  assert(!gate_residual_consistent(1.11,7.39*M_PI/180,126.,params));
  near(gate_bounds(126.,params).second*180/M_PI,6.0);
  // Largest good run-14 rotation residual remains admitted.
  assert(gate_residual_consistent(.13,.6*M_PI/180,126.,params));
}
int main() {
  run13_residuals();
  run14_on3_rotation_alias();
  gtsam::NonlinearFactorGraph graph;
  auto noise = gtsam::noiseModel::Isotropic::Sigma(6, 0.01);
  auto pose = [](double x, double yaw=0.0) { return gtsam::Pose3(gtsam::Rot3::Rz(yaw), gtsam::Point3(x,0,0)); };
  // Run-12: ~45 m + 35 m graph path; closure slid 2.6 m and yawed 17 degrees.
  const double detour = std::sqrt(22.5*22.5 - 17.5*17.5);
  graph.emplace_shared<Between>(key(0,0), key(0,76), gtsam::Pose3(gtsam::Rot3(),gtsam::Point3(17.5,detour,0)), noise);
  graph.emplace_shared<Between>(key(0,76), key(0,152), gtsam::Pose3(gtsam::Rot3(),gtsam::Point3(17.5,-detour,0)), noise);
  graph.emplace_shared<Between>(key(3,0), key(3,144), pose(35, 14.5*M_PI/180), noise);
  graph.emplace_shared<StampedBetweenFactor>(key(0,0), key(3,0), pose(2.8), noise, 1);
  graph.emplace_shared<StampedBetweenFactor>(key(0,152), key(3,144), pose(0.2,31.8*M_PI/180), noise, 252600000000ULL);
  graph.addPrior(key(0,0), pose(0), noise);
  GateParameters params = GateParameters::simulation();
  // Historical run-12 numeric regression keeps the original envelope.
  params.translation_floor=1.; params.translation_per_m=.02;
  params.rotation_floor=3*M_PI/180; params.rotation_per_m=.02*M_PI/180;
  auto result = gate_inter_robot_closures(graph, params);
  assert(result.graph.size() == graph.size()-1);
  assert(result.decisions.find("refused") != std::string::npos);
  assert(result.decisions.find("\"from\":[0,152]") != std::string::npos);
  assert(result.decisions.find("rotation_error_rad") != std::string::npos);
  near(decision_number(result.decisions,"translation_error_m"),2.6);
  near(decision_number(result.decisions,"rotation_error_rad")*180/M_PI,17.3,.001);
  near(decision_number(result.decisions,"graph_path_m"),82.8);
  near(decision_number(result.decisions,"translation_bound_m"),4.968);
  near(decision_number(result.decisions,"rotation_bound_rad")*180/M_PI,9,.001);
  // The same error must remain refused late in a mission, at a 400 m path.
  auto long_graph = graph;
  const double long_detour = std::sqrt(std::pow((400.0-35.0-2.8)/2,2)-17.5*17.5);
  long_graph[0] = boost::make_shared<Between>(key(0,0), key(0,76),
      gtsam::Pose3(gtsam::Rot3(),gtsam::Point3(17.5,long_detour,0)), noise);
  long_graph[1] = boost::make_shared<Between>(key(0,76), key(0,152),
      gtsam::Pose3(gtsam::Rot3(),gtsam::Point3(17.5,-long_detour,0)), noise);
  auto late = gate_inter_robot_closures(long_graph, params);
  assert(late.decisions.find("refused") != std::string::npos);
  near(decision_number(late.decisions,"graph_path_m"),400.0);
  near(decision_number(late.decisions,"translation_bound_m"),5.0);
  near(decision_number(late.decisions,"rotation_bound_rad")*180/M_PI,10,.001);
  long_graph[4] = boost::make_shared<StampedBetweenFactor>(key(0,152), key(3,144),
      pose(10.8,14.5*M_PI/180), noise, 252600000000ULL);
  assert(gate_inter_robot_closures(long_graph, params).decisions.find("refused") != std::string::npos);
  // Election/delivery order and initial solution generations cannot affect admission.
  std::reverse(graph.begin(), graph.end());
  auto reversed = gate_inter_robot_closures(graph, params);
  assert(result.decisions == reversed.decisions);
  // Different elected optimizers have different feedback priors. Neither
  // its key nor its tilt may influence the canonical admission reference.
  for (auto k : graph.keys())
    graph.emplace_shared<gtsam::Pose3AttitudeFactor>(k, gtsam::Unit3(0,0,1),
        gtsam::noiseModel::Isotropic::Sigma(2,.01), gtsam::Unit3(0,0,1));
  const auto gravity_reference = gate_inter_robot_closures(graph, params);
  for (size_t i=0;i<graph.size();++i)
    if (dynamic_cast<const gtsam::PriorFactor<gtsam::Pose3>*>(graph[i].get())) graph.remove(i);
  graph.addPrior(key(3,0), gtsam::Pose3(gtsam::Rot3::Ypr(1,.3,.2),gtsam::Point3(100,90,5)), noise);
  const auto different_optimizer = gate_inter_robot_closures(graph, params);
  assert(gravity_reference.decisions == different_optimizer.decisions);
  // Restore the original prior for the independent PCM checks below.
  graph.remove(graph.size()-1);
  graph.addPrior(key(0,0), pose(0), noise);
  // A second spatially distinct refused closure agreeing in relative frame is PCM evidence.
  graph.emplace_shared<Between>(key(0,152), key(0,153), pose(0.25), noise);
  graph.emplace_shared<Between>(key(3,144), key(3,145), pose(0.25), noise);
  const auto bad = pose(0.2,31.8*M_PI/180);
  graph.emplace_shared<StampedBetweenFactor>(key(0,153), key(3,145), pose(0.25).inverse()*bad*pose(0.25), noise, 253000000000ULL);
  auto pcm = gate_inter_robot_closures(graph, params);
  assert(pcm.graph.size() == graph.nrFactors()-2);
  assert(pcm.decisions.find("pcm_admitted") == std::string::npos);
  // Both sides need independent, >=30 m-separated observations.
  graph.remove(graph.size()-1);
  graph.emplace_shared<Between>(key(0,153), key(0,154), pose(30), noise);
  graph.emplace_shared<StampedBetweenFactor>(key(0,154), key(3,145),
      pose(30.25).inverse()*bad*pose(.25), noise, 253250000000ULL);
  assert(gate_inter_robot_closures(graph, params).decisions.find("pcm_admitted") == std::string::npos);
  graph.remove(graph.size()-1);
  graph.emplace_shared<StampedBetweenFactor>(key(0,154), key(3,144),
      pose(30.25).inverse()*bad, noise, 253300000000ULL);
  assert(gate_inter_robot_closures(graph, params).decisions.find("pcm_admitted") == std::string::npos);
  graph.remove(graph.size()-1);
  graph.emplace_shared<Between>(key(3,145), key(3,146), pose(30), noise);
  graph.emplace_shared<StampedBetweenFactor>(key(0,154), key(3,146),
      pose(30.25).inverse()*bad*pose(30.25), noise, 253500000000ULL);
  auto separated = gate_inter_robot_closures(graph, params);
  assert(separated.decisions.find("pcm_admitted") != std::string::npos);
  assert(separated.graph.size() == graph.nrFactors());
  // A duplicate reversed registration is not independent confirmation.
  graph.remove(graph.size()-1);
  graph.emplace_shared<StampedBetweenFactor>(key(3,144), key(0,152), bad.inverse(), noise, 254000000000ULL);
  auto duplicate = gate_inter_robot_closures(graph, params);
  assert(duplicate.decisions.find("pcm_admitted") == std::string::npos);
  std::cout << result.decisions << std::endl;
}
