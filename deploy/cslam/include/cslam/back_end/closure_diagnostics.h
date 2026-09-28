#pragma once
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/LabeledSymbol.h>
#include <iomanip>
#include <sstream>

namespace cslam {
inline bool odometry_factor(const gtsam::BetweenFactor<gtsam::Pose3>& factor) {
  const gtsam::LabeledSymbol a(factor.key1()), b(factor.key2());
  return a.chr() == b.chr() && a.label() == b.label() &&
      (a.index() + 1 == b.index() || b.index() + 1 == a.index());
}
inline void diagnostic_keys(std::ostream& out, gtsam::Key from, gtsam::Key to) {
  const gtsam::LabeledSymbol a(from), b(to);
  out << "\"from\":[" << int(a.label() - 'A') << ',' << a.index()
      << "],\"to\":[" << int(b.label() - 'A') << ',' << b.index() << ']';
}
inline std::string closure_diagnostics(const gtsam::NonlinearFactorGraph& graph,
                                       const gtsam::Vector& weights,
                                       const std::string& decisions = "[]",
                                       double pre_solve_ms = 0.0,
                                       const std::string& trusted = "{}") {
  std::ostringstream out;
  out << std::setprecision(17) << "{\"pre_solve_ms\":" << pre_solve_ms
      << ",\"trusted_pre_solve\":" << trusted
      << ",\"gate_decisions\":" << decisions << ",\"closures\":[";
  bool first = true;
  for (size_t i = 0; i < graph.size(); ++i) {
    const auto* factor = dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3>*>(graph[i].get());
    if (!factor || odometry_factor(*factor)) continue;
    if (!first) out << ',';
    first = false;
    out << '{'; diagnostic_keys(out, factor->key1(), factor->key2());
    const auto& pose = factor->measured();
    const auto q = pose.rotation().toQuaternion();
    out << ",\"translation\":[" << pose.x() << ',' << pose.y() << ',' << pose.z()
        << "],\"quaternion_xyzw\":[" << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w()
        << "],\"weight\":" << weights(i) << '}';
  }
  out << "]}";
  return out.str();
}
}  // namespace cslam
