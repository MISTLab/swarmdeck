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
  std::cout << json << std::endl;
}
