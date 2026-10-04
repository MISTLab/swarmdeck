#pragma once
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/LabeledSymbol.h>
#include <gtsam/nonlinear/GncOptimizer.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <algorithm>
#include <map>
#include <type_traits>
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
inline const char* diagnostic_factor_kind(const gtsam::NonlinearFactor& factor) {
  if (const auto* b = dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3>*>(&factor)) {
    if (odometry_factor(*b)) return "odometry";
    return gtsam::LabeledSymbol(b->key1()).label() == gtsam::LabeledSymbol(b->key2()).label()
        ? "intra_closure" : "inter_closure";
  }
  if (dynamic_cast<const gtsam::PriorFactor<gtsam::Pose3>*>(&factor)) return "pose_prior";
  if (dynamic_cast<const gtsam::Pose3AttitudeFactor*>(&factor)) return "attitude_prior";
  return "other";
}
using DiagnosticGncParams = gtsam::GncParams<gtsam::LevenbergMarquardtParams>;
// Thresholds belong to GncOptimizer, not GncParams in GTSAM 4.2. Read the
// actual per-factor whitened costs; do not substitute TEASER's match count.
inline std::string gnc_configuration(const gtsam::NonlinearFactorGraph& graph,
    const gtsam::GncOptimizer<DiagnosticGncParams>& optimizer,
    int frontend_min_inliers = -1) {
  const auto& params = optimizer.getParams();
  const auto& lm = params.baseOptimizerParams;
  const auto& thresholds = optimizer.getInlierCostThresholds();
  const auto& weights = optimizer.getWeights();
  std::ostringstream out;
  out << std::setprecision(17);
  out << "{\"solver\":\""
      << (std::is_same<DiagnosticGncParams::OptimizerType,
                      gtsam::LevenbergMarquardtOptimizer>::value ? "LM" : "unknown")
      << "\",\"loss_family\":\"" << (params.lossType == gtsam::TLS ? "TLS" : "GM")
      << "\",\"threshold_mode\":\"per_factor_whitened_cost\",\"threshold_values\":[";
  // Normal odometry/prior evidence must not grow per pose: this block is
  // repeated in both solves and sent with each peer OptimizationResult.
  std::map<double, size_t> threshold_counts;
  for (Eigen::Index i = 0; i < thresholds.size(); ++i) ++threshold_counts[thresholds(i)];
  bool first = true;
  for (const auto& entry : threshold_counts) {
    if (!first) out << ',';
    first = false;
    out << "{\"value\":" << entry.first << ",\"count\":" << entry.second << '}';
  }
  out << "],\"convergence\":{\"max_iterations\":" << params.maxIterations
      << ",\"mu_step\":" << params.muStep
      << ",\"relative_cost_tolerance\":" << params.relativeCostTol
      << ",\"weights_tolerance\":" << params.weightsTol
      << ",\"lm_max_iterations\":" << lm.maxIterations
      << ",\"lm_relative_error_tolerance\":" << lm.relativeErrorTol
      << ",\"lm_absolute_error_tolerance\":" << lm.absoluteErrorTol
      << ",\"lm_error_tolerance\":" << lm.errorTol
      << "},\"known_inliers\":{";
  struct WeightSummary {
    size_t count = 0;
    double min = 1.0, max = 1.0;
  };
  std::map<std::string, WeightSummary> known_inliers;
  for (const auto index : params.knownInliers) {
    auto& summary = known_inliers[diagnostic_factor_kind(*graph.at(index))];
    const double weight = weights(index);
    if (summary.count++ == 0) summary.min = summary.max = weight;
    else {
      summary.min = std::min(summary.min, weight);
      summary.max = std::max(summary.max, weight);
    }
  }
  first = true;
  for (const auto& entry : known_inliers) {
    if (!first) out << ',';
    first = false;
    out << '\"' << entry.first << "\":{\"count\":" << entry.second.count
        << ",\"min_weight\":" << entry.second.min
        << ",\"max_weight\":" << entry.second.max << '}';
  }
  out << "},\"known_inlier_exceptions\":[";
  first = true;
  for (const auto index : params.knownInliers) {
    const std::string kind = diagnostic_factor_kind(*graph.at(index));
    // Preserve exact indices for anomalies and unexpected protected kinds,
    // rather than enumerating every ordinary odometry/attitude/pose prior.
    if (weights(index) == 1.0 &&
        (kind == "odometry" || kind == "pose_prior" || kind == "attitude_prior")) continue;
    if (!first) out << ',';
    first = false;
    out << "{\"index\":" << index << ",\"kind\":\"" << kind
        << "\",\"weight\":" << weights(index) << '}';
  }
  std::map<std::string, size_t> counts{{"odometry",0}, {"pose_prior",0},
      {"attitude_prior",0}, {"intra_closure",0}, {"inter_closure",0}, {"other",0}};
  for (const auto& factor : graph) if (factor) ++counts[diagnostic_factor_kind(*factor)];
  out << "],\"factor_counts\":{\"total\":" << graph.size();
  for (const auto& entry : counts) out << ",\"" << entry.first << "\":" << entry.second;
  out << "},\"frontend_min_inliers\":";
  if (frontend_min_inliers >= 0) out << frontend_min_inliers;
  else out << "null,\"frontend_min_inliers_reason\":\"parameter_unavailable\"";
  out << '}';
  return out.str();
}
inline std::string closure_diagnostics(const gtsam::NonlinearFactorGraph& graph,
                                       const gtsam::Vector& weights,
                                       const std::string& decisions = "[]",
                                       double pre_solve_ms = 0.0,
                                       const std::string& trusted = "{}",
                                       const std::string& configuration = "null") {
  std::ostringstream out;
  out << "{\"pre_solve_ms\":" << diagnostic_number(pre_solve_ms, 3)
      << ",\"gnc_configuration\":" << configuration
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
