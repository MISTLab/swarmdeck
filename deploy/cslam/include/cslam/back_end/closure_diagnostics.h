#pragma once
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/LabeledSymbol.h>
#include <iomanip>
#include <cmath>
#include <sstream>

namespace cslam {
// Round telemetry only; optimizer measurements and gate comparisons stay exact.
inline std::string diagnostic_number(double value, int decimals = 4) {
  if (!std::isfinite(value)) return "null";
  std::ostringstream out;
  out << std::fixed << std::setprecision(decimals) << value;
  auto text = out.str();
  if (text.find('.') != std::string::npos) {
    while (text.back() == '0') text.pop_back();
    if (text.back() == '.') text.pop_back();
  }
  return text == "-0" ? "0" : text;
}
inline std::string diagnostic_radians(double value) {
  const double degrees = std::round(value * 180.0 / M_PI * 1000.0) / 1000.0;
  return diagnostic_number(degrees * M_PI / 180.0, 8);
}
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
  out << "{\"pre_solve_ms\":" << diagnostic_number(pre_solve_ms, 3)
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
    out << ",\"translation\":[" << diagnostic_number(pose.x()) << ',' << diagnostic_number(pose.y()) << ',' << diagnostic_number(pose.z())
        << "],\"quaternion_xyzw\":[" << diagnostic_number(q.x(),6) << ',' << diagnostic_number(q.y(),6) << ',' << diagnostic_number(q.z(),6) << ',' << diagnostic_number(q.w(),6)
        << "],\"weight\":" << diagnostic_number(weights(i),6) << '}';
  }
  out << "]}";
  return out.str();
}
}  // namespace cslam
