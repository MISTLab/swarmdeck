#pragma once
#include "cslam/back_end/closure_diagnostics.h"
#include "cslam/back_end/stamped_between_factor.h"
#include <gtsam/nonlinear/GncOptimizer.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <algorithm>
#include <chrono>
#include <map>
#include <queue>
#include <set>

namespace cslam {
struct GateParameters {
  // Hardware: the intra gate's conservative drift envelope and rotation cap.
  double translation_floor = 0.25, translation_per_m = 0.10;
  double rotation_floor = 0.05, rotation_per_m = 0.005;
  double multiplier = 5.0, rotation_cap = 0.5, translation_cap = 100.0;
  double pcm_min_separation_m = 30.0;
  double pcm_translation = 1.0, pcm_rotation = 3.0 * M_PI / 180.0;
  static GateParameters simulation() {
    GateParameters p;
    p.translation_floor = 0.3; p.translation_per_m = 0.005;
    p.rotation_floor = 2.0 * M_PI / 180.0;
    p.rotation_per_m = 0.01 * M_PI / 180.0;
    p.multiplier = 3.0; p.rotation_cap = 10.0 * M_PI / 180.0; p.translation_cap = 5.0;
    return p;
  }
};
inline std::pair<double,double> gate_bounds(double path, const GateParameters& p) {
  return {std::min(p.translation_cap,p.multiplier*std::max(p.translation_floor,p.translation_per_m*path)),
          std::min(p.rotation_cap,p.multiplier*std::max(p.rotation_floor,p.rotation_per_m*path))};
}
inline bool gate_residual_consistent(double translation, double rotation, double path,
                                     const GateParameters& p) {
  const auto bounds=gate_bounds(path,p);
  return std::isfinite(translation) && std::isfinite(rotation) &&
      translation<=bounds.first && rotation<=bounds.second;
}
struct GateResult {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values reference;
  std::string decisions = "[]";
  std::string trusted_diagnostics = "{}";
  double pre_solve_ms = 0.0;
};
inline bool inter_robot_factor(const gtsam::BetweenFactor<gtsam::Pose3>& f) {
  return gtsam::LabeledSymbol(f.key1()).label() != gtsam::LabeledSymbol(f.key2()).label();
}

// Recomputed from measurements only on every changed graph. No optimizer-local
// admission history or per-robot optimized values can bias an election.
inline GateResult gate_inter_robot_closures(const gtsam::NonlinearFactorGraph& input,
                                           const GateParameters& params) {
  using Between = gtsam::BetweenFactor<gtsam::Pose3>;
  const auto start = std::chrono::steady_clock::now();
  GateResult result;
  std::vector<StampedBetweenFactor> candidates;
  std::vector<gtsam::NonlinearFactor::shared_ptr> local;
  for (const auto& f : input) {
    if (!f) continue;
    const auto* b = dynamic_cast<const Between*>(f.get());
    if (b && inter_robot_factor(*b)) {
      const auto* stamped = dynamic_cast<const StampedBetweenFactor*>(b);
      bool forward = b->key1() < b->key2();
      candidates.emplace_back(forward ? b->key1() : b->key2(),
          forward ? b->key2() : b->key1(), forward ? b->measured() : b->measured().inverse(),
          b->noiseModel(), stamped ? stamped->stamp_ns : 0);
    } else local.push_back(f);
  }
  // Sort also the intra/odometry factors: GTSAM summation must not depend on
  // which peer supplied the graph. Priors follow between factors.
  auto factor_order = [](const auto& a, const auto& b) {
    if (a->keys() != b->keys()) return a->keys() < b->keys();
    return std::string(typeid(*a).name()) < std::string(typeid(*b).name());
  };
  std::sort(local.begin(), local.end(), factor_order);
  auto order = [](const StampedBetweenFactor& a, const StampedBetweenFactor& b) {
    const auto ka = std::make_tuple(a.stamp_ns, a.key1(), a.key2());
    const auto kb = std::make_tuple(b.stamp_ns, b.key1(), b.key2());
    if (ka != kb) return ka < kb;
    const auto ma = a.measured().matrix(), mb = b.measured().matrix();
    return std::lexicographical_compare(ma.data(), ma.data()+16, mb.data(), mb.data()+16);
  };
  std::sort(candidates.begin(), candidates.end(), order);
  std::set<std::pair<gtsam::Key,gtsam::Key>> seen;
  candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [&](const auto& c) {
    return !seen.insert({c.key1(), c.key2()}).second;
  }), candidates.end());
  std::map<gtsam::Key,gtsam::Key> parent;
  auto root = [&](gtsam::Key k) {
    if (!parent.count(k)) parent[k] = k;
    while (parent[k] != k) k = parent[k];
    return k;
  };
  auto join = [&](gtsam::Key a, gtsam::Key b) { parent[root(b)] = root(a); };
  for (const auto& f : local) {
    result.graph.push_back(f);
    if (const auto* b = dynamic_cast<const Between*>(f.get())) join(b->key1(), b->key2());
  }
  std::vector<std::string> decisions(candidates.size());
  for (size_t i=0; i<candidates.size(); ++i) {
    const auto& c = candidates[i];
    if (root(c.key1()) != root(c.key2())) {
      join(c.key1(), c.key2());
      result.graph.push_back(c);
      decisions[i] = "first_link";
    }
  }
  // The elected optimizer's feedback prior belongs only to the final solve.
  // Reference admission uses one immutable, gravity-aligned gauge on the
  // smallest key, independent of the election and previous solution tilt.
  gtsam::NonlinearFactorGraph trusted;
  const auto canonical_key = *result.graph.keys().begin();
  gtsam::Rot3 canonical_rotation;
  for (const auto& f : result.graph) {
    if (dynamic_cast<const gtsam::PriorFactor<gtsam::Pose3>*>(f.get())) continue;
    trusted.push_back(f);
    const auto* attitude = dynamic_cast<const gtsam::Pose3AttitudeFactor*>(f.get());
    if (attitude && attitude->key() == canonical_key) {
      const auto up = attitude->bRef().unitVector();
      canonical_rotation = gtsam::Rot3::Ypr(0.0,
          std::asin(std::clamp(-up.x(), -1.0, 1.0)), std::atan2(up.y(),up.z()));
    }
  }
  const auto anchor_noise = gtsam::noiseModel::Diagonal::Sigmas(
      (gtsam::Vector(6) << .01,.01,.01,.1,.1,.1).finished());
  trusted.addPrior(canonical_key, gtsam::Pose3(canonical_rotation,gtsam::Point3::Zero()), anchor_noise);
  // Build a joint seed by composing trusted measurements, never mixed peer
  // solution generations. Prefer odometry before intra edges on traversal.
  std::map<gtsam::Key, std::vector<std::pair<gtsam::Key,gtsam::Pose3>>> adjacency;
  gtsam::Values seed;
  std::vector<const Between*> seed_edges;
  for (const auto& f : trusted) {
    if (const auto* b = dynamic_cast<const Between*>(f.get())) {
      seed_edges.push_back(b);
      adjacency[b->key1()].push_back({b->key2(),b->measured()});
      adjacency[b->key2()].push_back({b->key1(),b->measured().inverse()});
    } else if (const auto* p = dynamic_cast<const gtsam::PriorFactor<gtsam::Pose3>*>(f.get())) {
      if (!seed.exists(p->key())) seed.insert(p->key(), p->prior());
    }
  }
  // Seed from the odometry forest first, then first links. An intra alias
  // shortcut must not initialize a whole chain in the wrong GNC basin.
  std::stable_sort(seed_edges.begin(), seed_edges.end(), [](const auto* a, const auto* b) {
    auto priority=[](const auto* f) { return odometry_factor(*f) ? 0 : (inter_robot_factor(*f) ? 1 : 2); };
    return priority(a) < priority(b);
  });
  parent.clear();
  decltype(adjacency) seed_adjacency;
  for (const auto* b : seed_edges) {
    if (root(b->key1()) == root(b->key2())) continue;
    join(b->key1(), b->key2());
    seed_adjacency[b->key1()].push_back({b->key2(), b->measured()});
    seed_adjacency[b->key2()].push_back({b->key1(), b->measured().inverse()});
  }
  if (seed.empty() && !adjacency.empty()) seed.insert(adjacency.begin()->first, gtsam::Pose3());
  std::queue<gtsam::Key> pending;
  for (const auto& v : seed) pending.push(v.key);
  while (!pending.empty()) {
    auto a = pending.front(); pending.pop();
    for (const auto& edge : seed_adjacency[a]) {
      if (!seed.exists(edge.first)) {
        seed.insert(edge.first, seed.at<gtsam::Pose3>(a) * edge.second);
        pending.push(edge.first);
      }
    }
  }
  if (seed.size() != trusted.keys().size())
    throw std::runtime_error("Trusted closure graph is disconnected");
  gtsam::GncParams<gtsam::LevenbergMarquardtParams> robust_params;
  gtsam::FastVector<size_t> known;
  for (size_t i=0; i<trusted.size(); ++i) {
    const auto* b=dynamic_cast<const Between*>(trusted[i].get());
    if (!b || odometry_factor(*b)) known.push_back(i);
  }
  robust_params.setKnownInliers(known);
  gtsam::GncOptimizer<decltype(robust_params)> pre_solver(trusted, seed, robust_params);
  result.reference = pre_solver.optimize();
  result.trusted_diagnostics = closure_diagnostics(trusted, pre_solver.getWeights());
  result.pre_solve_ms = std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-start).count();
  auto path_length = [&](gtsam::Key from, gtsam::Key to) {
    std::map<gtsam::Key,double> distance;
    using Entry = std::pair<double,gtsam::Key>;
    std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> todo;
    distance[from] = 0; todo.push({0,from});
    while (!todo.empty()) {
      auto [d,k] = todo.top(); todo.pop();
      if (k == to) return d;
      if (d > distance[k]) continue;
      for (const auto& e : adjacency[k]) {
        const auto delta = result.reference.at<gtsam::Pose3>(k).between(
            result.reference.at<gtsam::Pose3>(e.first));
        const double next = d + delta.translation().norm();
        if (!distance.count(e.first) || next < distance[e.first]) {
          distance[e.first] = next; todo.push({next,e.first});
        }
      }
    }
    throw std::runtime_error("No trusted path for inter-robot closure");
  };
  std::vector<double> translation(candidates.size(),0), rotation(candidates.size(),0),
      paths(candidates.size(),0), tb(candidates.size(),0), rb(candidates.size(),0);
  std::vector<size_t> refused;
  for (size_t i=0; i<candidates.size(); ++i) {
    if (!decisions[i].empty()) continue;
    const auto& c = candidates[i];
    const auto expected = result.reference.at<gtsam::Pose3>(c.key1()).between(
        result.reference.at<gtsam::Pose3>(c.key2()));
    const auto error = expected.between(c.measured());
    translation[i] = error.translation().norm();
    rotation[i] = gtsam::Rot3::Logmap(error.rotation()).norm();
    paths[i] = path_length(c.key1(),c.key2());
    std::tie(tb[i],rb[i]) = gate_bounds(paths[i],params);
    if (!gate_residual_consistent(translation[i],rotation[i],paths[i],params)) {
      decisions[i] = "refused"; refused.push_back(i);
    } else decisions[i] = "admitted";
  }
  // PCM tests the cycle in the first closure's relative frame. Duplicates
  // cannot supply confirmation. Each admitted refusal has an agreeing mate;
  // no transitive clustering can admit an unsupported closure.
  std::map<size_t, std::set<size_t>> pcm_adj;
  for (size_t a=0; a<refused.size(); ++a) for (size_t b=a+1; b<refused.size(); ++b) {
    const auto i=refused[a], j=refused[b];
    const auto& c=candidates[i]; const auto& d=candidates[j];
    if (gtsam::LabeledSymbol(c.key1()).label()!=gtsam::LabeledSymbol(d.key1()).label() ||
        gtsam::LabeledSymbol(c.key2()).label()!=gtsam::LabeledSymbol(d.key2()).label()) continue;
    const auto left = result.reference.at<gtsam::Pose3>(c.key1()).between(result.reference.at<gtsam::Pose3>(d.key1()));
    const auto right = result.reference.at<gtsam::Pose3>(d.key2()).between(result.reference.at<gtsam::Pose3>(c.key2()));
    if (c.key1() == d.key1() || c.key2() == d.key2() ||
        left.translation().norm() < params.pcm_min_separation_m ||
        right.translation().norm() < params.pcm_min_separation_m) continue;
    const auto error = c.measured().between(left * d.measured() * right);
    if (error.translation().norm() <= params.pcm_translation &&
        gtsam::Rot3::Logmap(error.rotation()).norm() <= params.pcm_rotation) {
      decisions[i] = decisions[j] = "pcm_admitted";
      pcm_adj[i].insert(j);
      pcm_adj[j].insert(i);
    }
  }
  // If a PCM-confirmed cluster outvotes an uncorroborated (or outnumbered)
  // first_link, supersede the bad first_link, drop it from result.graph, and
  // re-solve result.reference in the PCM cluster's pose basin so the final
  // GncOptimizer actually self-corrects instead of staying in the wrong basin.
  if (!pcm_adj.empty()) {
    using RobotPair = std::pair<unsigned char, unsigned char>;
    auto pair_of = [&](size_t idx) -> RobotPair {
      const unsigned char l1 = gtsam::LabeledSymbol(candidates[idx].key1()).label();
      const unsigned char l2 = gtsam::LabeledSymbol(candidates[idx].key2()).label();
      return l1 < l2 ? RobotPair{l1, l2} : RobotPair{l2, l1};
    };
    std::map<RobotPair, size_t> first_link_for_pair;
    std::map<RobotPair, size_t> admitted_for_pair;
    std::map<unsigned char, std::vector<std::pair<unsigned char, size_t>>> tree_adj;
    for (size_t i = 0; i < candidates.size(); ++i) {
      const auto rp = pair_of(i);
      if (decisions[i] == "first_link") {
        first_link_for_pair[rp] = i;
        tree_adj[rp.first].push_back({rp.second, i});
        tree_adj[rp.second].push_back({rp.first, i});
      } else if (decisions[i] == "admitted") {
        ++admitted_for_pair[rp];
      }
    }
    // Find the largest mutually-consistent PCM clique per robot pair.
    std::map<RobotPair, std::vector<size_t>> best_pcm_cluster;
    for (const auto& [u, nbrs] : pcm_adj) {
      std::vector<size_t> clique = {u};
      for (size_t v : nbrs) {
        bool all_agree = true;
        for (size_t m : clique) {
          if (m != u && !pcm_adj[m].count(v)) { all_agree = false; break; }
        }
        if (all_agree) clique.push_back(v);
      }
      std::sort(clique.begin(), clique.end());
      const auto rp = pair_of(u);
      auto& best = best_pcm_cluster[rp];
      if (clique.size() > best.size() || (clique.size() == best.size() && clique < best))
        best = std::move(clique);
    }
    std::set<size_t> superseded;
    std::set<size_t> winning_pcm;
    for (const auto& [rp, cluster] : best_pcm_cluster) {
      if (cluster.size() < 2) continue;
      const auto it = first_link_for_pair.find(rp);
      if (it != first_link_for_pair.end()) {
        const size_t support = 1 + admitted_for_pair[rp];
        if (cluster.size() > support) {
          superseded.insert(it->second);
          winning_pcm.insert(cluster.begin(), cluster.end());
        }
      } else {
        // Transitive case: unique path of first_links between rp.first and rp.second.
        std::map<unsigned char, std::pair<unsigned char, size_t>> prev;
        std::queue<unsigned char> q;
        q.push(rp.first);
        prev[rp.first] = {rp.first, candidates.size()};
        while (!q.empty() && !prev.count(rp.second)) {
          auto cur = q.front(); q.pop();
          for (const auto& [nxt, fl_idx] : tree_adj[cur]) {
            if (!prev.count(nxt)) { prev[nxt] = {cur, fl_idx}; q.push(nxt); }
          }
        }
        if (prev.count(rp.second)) {
          std::vector<size_t> unsupported_links;
          for (unsigned char cur = rp.second; cur != rp.first; cur = prev[cur].first) {
            const size_t fl_idx = prev[cur].second;
            if (admitted_for_pair[pair_of(fl_idx)] == 0)
              unsupported_links.push_back(fl_idx);
          }
          if (unsupported_links.size() == 1) {
            superseded.insert(unsupported_links.front());
            winning_pcm.insert(cluster.begin(), cluster.end());
          }
        }
      }
    }
    if (!superseded.empty()) {
      // Rebuild result.graph without superseded first_links; winning_pcm and
      // re-admitted closures will be appended below in the final loop.
      result.graph = gtsam::NonlinearFactorGraph();
      for (const auto& f : local) result.graph.push_back(f);
      for (size_t i = 0; i < candidates.size(); ++i) {
        if (decisions[i] == "first_link" && !superseded.count(i))
          result.graph.push_back(candidates[i]);
      }
      gtsam::NonlinearFactorGraph trusted2;
      for (const auto& f : result.graph) {
        if (dynamic_cast<const gtsam::PriorFactor<gtsam::Pose3>*>(f.get())) continue;
        trusted2.push_back(f);
      }
      for (size_t idx : winning_pcm) trusted2.push_back(candidates[idx]);
      trusted2.addPrior(canonical_key,
          gtsam::Pose3(canonical_rotation, gtsam::Point3::Zero()), anchor_noise);
      std::map<gtsam::Key, std::vector<std::pair<gtsam::Key, gtsam::Pose3>>> adjacency2;
      gtsam::Values seed2;
      std::vector<const Between*> seed_edges2;
      for (const auto& f : trusted2) {
        if (const auto* b = dynamic_cast<const Between*>(f.get())) {
          seed_edges2.push_back(b);
          adjacency2[b->key1()].push_back({b->key2(), b->measured()});
          adjacency2[b->key2()].push_back({b->key1(), b->measured().inverse()});
        } else if (const auto* p = dynamic_cast<const gtsam::PriorFactor<gtsam::Pose3>*>(f.get())) {
          if (!seed2.exists(p->key())) seed2.insert(p->key(), p->prior());
        }
      }
      std::stable_sort(seed_edges2.begin(), seed_edges2.end(), [](const auto* a, const auto* b) {
        auto priority = [](const auto* f) {
          return odometry_factor(*f) ? 0 : (inter_robot_factor(*f) ? 1 : 2);
        };
        return priority(a) < priority(b);
      });
      parent.clear();
      decltype(adjacency2) seed_adj2;
      for (const auto* b : seed_edges2) {
        if (root(b->key1()) == root(b->key2())) continue;
        join(b->key1(), b->key2());
        seed_adj2[b->key1()].push_back({b->key2(), b->measured()});
        seed_adj2[b->key2()].push_back({b->key1(), b->measured().inverse()});
      }
      if (seed2.empty() && !adjacency2.empty()) seed2.insert(adjacency2.begin()->first, gtsam::Pose3());
      std::queue<gtsam::Key> pending2;
      for (const auto& v : seed2) pending2.push(v.key);
      while (!pending2.empty()) {
        auto a = pending2.front(); pending2.pop();
        for (const auto& edge : seed_adj2[a]) {
          if (!seed2.exists(edge.first)) {
            seed2.insert(edge.first, seed2.at<gtsam::Pose3>(a) * edge.second);
            pending2.push(edge.first);
          }
        }
      }
      if (seed2.size() == trusted2.keys().size()) {
        gtsam::GncParams<gtsam::LevenbergMarquardtParams> robust_params2;
        gtsam::FastVector<size_t> known2;
        for (size_t i = 0; i < trusted2.size(); ++i) {
          const auto* b = dynamic_cast<const Between*>(trusted2[i].get());
          if (!b || odometry_factor(*b)) known2.push_back(i);
        }
        robust_params2.setKnownInliers(known2);
        gtsam::GncOptimizer<decltype(robust_params2)> pre_solver2(trusted2, seed2, robust_params2);
        result.reference = pre_solver2.optimize();
        adjacency = std::move(adjacency2);
        result.pre_solve_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
        for (size_t i = 0; i < candidates.size(); ++i) {
          if (decisions[i] == "first_link" && !superseded.count(i)) continue;
          const auto& c = candidates[i];
          const auto expected = result.reference.at<gtsam::Pose3>(c.key1()).between(
              result.reference.at<gtsam::Pose3>(c.key2()));
          const auto error = expected.between(c.measured());
          translation[i] = error.translation().norm();
          rotation[i] = gtsam::Rot3::Logmap(error.rotation()).norm();
          paths[i] = path_length(c.key1(), c.key2());
          std::tie(tb[i], rb[i]) = gate_bounds(paths[i], params);
          if (winning_pcm.count(i)) {
            decisions[i] = "pcm_admitted";
          } else {
            decisions[i] = gate_residual_consistent(translation[i], rotation[i], paths[i], params)
                ? "admitted" : "refused";
          }
        }
      }
    }
  }
  std::ostringstream log;
  log << '[';
  for (size_t i=0; i<candidates.size(); ++i) {
    if (i) log << ',';
    log << '{'; diagnostic_keys(log,candidates[i].key1(),candidates[i].key2());
    log << ",\"stamp_ns\":" << candidates[i].stamp_ns
        << ",\"decision\":\"" << decisions[i] << "\",\"translation_error_m\":" << diagnostic_number(translation[i])
        << ",\"rotation_error_rad\":" << diagnostic_radians(rotation[i]) << ",\"graph_path_m\":" << diagnostic_number(paths[i])
        << ",\"translation_bound_m\":" << diagnostic_number(tb[i]) << ",\"rotation_bound_rad\":" << diagnostic_radians(rb[i]) << '}';
    if (decisions[i] == "admitted" || decisions[i] == "pcm_admitted") result.graph.push_back(candidates[i]);
  }
  log << ']'; result.decisions = log.str();
  return result;
}
}
