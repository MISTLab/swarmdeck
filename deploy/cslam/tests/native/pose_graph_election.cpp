// Optimizer election (cslam-optimizer-election.patch): a robot defers only to
// a robot with priority that it is linked to through accepted inter-robot
// closures. Three real DecentralizedPGO instances exchange pose graph
// requests, pose graphs and results over ROS; the neighbor monitor is played
// by the test.
#include <cslam/back_end/decentralized_pgo.h>
#include <algorithm>
#include <functional>
#include <optional>
#include <iostream>
#include <set>

using namespace cslam;
using Result = cslam_common_interfaces::msg::OptimizationResult;

constexpr int kRobots = 3;

std::shared_ptr<rclcpp::Node> make_node(int robot_id) {
  auto node = std::make_shared<rclcpp::Node>(
      "graph_election_test", "/r" + std::to_string(robot_id));
  node->declare_parameter<int>("max_nb_robots", kRobots);
  node->declare_parameter<int>("robot_id", robot_id);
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

gtsam::LabeledSymbol pose_key(int robot, int i) {
  return gtsam::LabeledSymbol(GRAPH_LABEL, ROBOT_LABEL(robot), i);
}

// Where each robot's odometry frame sits in the world.
gtsam::Pose3 placement(int robot) {
  return gtsam::Pose3(gtsam::Rot3::Rz(0.2 * robot), gtsam::Point3(2 * robot, 3 * robot, 0));
}

struct Robot {
  int id;
  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<DecentralizedPGO> manager;
  gtsam::Values truth;  // world poses
  std::vector<Result> reports;  // every result published to this robot
  rclcpp::Subscription<Result>::SharedPtr recorder;

  explicit Robot(int robot_id) : id(robot_id), node(make_node(robot_id)) {
    manager = std::make_unique<DecentralizedPGO>(node);
    recorder = node->create_subscription<Result>(
        "/r" + std::to_string(id) + "/cslam/optimized_estimates", 100,
        [this](Result::ConstSharedPtr msg) { reports.push_back(*msg); });
  }

  // Odometry with first pose at the identity, as odometry_callback stores it.
  void drive(const gtsam::Values &odometry) {
    auto &m = *manager;
    m.odometry_pose_estimates_->insert(odometry);
    for (size_t i = 1; i < odometry.size(); ++i)
      m.pose_graph_->emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
          pose_key(id, i - 1), pose_key(id, i),
          odometry.at<gtsam::Pose3>(pose_key(id, i - 1))
              .between(odometry.at<gtsam::Pose3>(pose_key(id, i))),
          m.default_noise_model_);
    m.current_pose_estimates_->insert(pose_key(id, 0), odometry.at<gtsam::Pose3>(pose_key(id, 0)));
    m.latest_local_pose_ = odometry.at<gtsam::Pose3>(pose_key(id, odometry.size() - 1));
  }

  // A straight 100-keyframe drive, measured exactly.
  void drive_straight() {
    gtsam::Values odometry;
    for (int i = 0; i < 100; ++i) {
      const gtsam::Pose3 pose(gtsam::Rot3(), gtsam::Point3(0.5 * i, 0, 0));
      odometry.insert(pose_key(id, i), pose);
      truth.insert(pose_key(id, i), placement(id).compose(pose));
    }
    drive(odometry);
  }

  std::set<unsigned int> optimizers_since(size_t first) const {
    std::set<unsigned int> ids;
    for (size_t i = first; i < reports.size(); ++i) ids.insert(reports[i].optimizer_robot_id);
    return ids;
  }
};

struct Fleet {
  std::vector<std::unique_ptr<Robot>> robots;

  Fleet() {
    for (int id = 0; id < kRobots; ++id) robots.push_back(std::make_unique<Robot>(id));
  }

  DecentralizedPGO &manager(int id) { return *robots[id]->manager; }

  void spin() {
    for (auto &robot : robots) rclcpp::spin_some(robot->node);
  }

  bool discovered() {
    for (auto &robot : robots) {
      auto &m = *robot->manager;
      // Legacy topics (no swarmdeck.mesh_topics): one subscription each.
      if (m.pose_graph_subscribers_.front()->get_publisher_count() < kRobots ||
          m.get_pose_graph_subscribers_.front()->get_publisher_count() < kRobots ||
          m.optimized_estimates_subscribers_.front()->get_publisher_count() < kRobots ||
          robot->recorder->get_publisher_count() < kRobots)
        return false;
    }
    return true;
  }

  bool wait_for_discovery() {
    for (int i = 0; i < 500 && !discovered(); ++i) {
      spin();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return discovered();
  }

  // One accepted inter-robot closure from the world poses, delivered to the
  // listed robots only (all of them unless given).
  void link(int a, int ka, int b, int kb, std::vector<int> receivers = {}) {
    if (receivers.empty()) receivers = {0, 1, 2};
    cslam_common_interfaces::msg::InterRobotLoopClosure msg;
    manager(a).epochs_->stamp(msg);
    msg.robot0_id = a;
    msg.robot0_keyframe_id = ka;
    msg.robot1_id = b;
    msg.robot1_keyframe_id = kb;
    msg.success = true;
    msg.transform = gtsam_pose_to_transform_msg(
        robots[a]->truth.at<gtsam::Pose3>(pose_key(a, ka))
            .between(robots[b]->truth.at<gtsam::Pose3>(pose_key(b, kb))));
    auto shared = std::make_shared<const decltype(msg)>(msg);
    for (int receiver : receivers) manager(receiver).inter_robot_loop_closure_callback(shared);
  }

  // Three mutually consistent closures between two robots.
  void link_robots(int a, int b, std::vector<int> receivers = {}) {
    for (int i : {20, 50, 80}) link(a, i, b, i + 5, receivers);
  }

  // Let queued requests, graphs and results arrive.
  void settle() {
    for (int i = 0; i < 40; ++i) {
      spin();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  // One optimization round of every robot, all in range of each other, with
  // the origins their heartbeats advertise. `during_solve` runs once, as soon
  // as `solver`'s optimization has been dispatched.
  // Starts a robot's round and elects it, with every other robot in range.
  void start_round(Robot &robot) {
    robot.manager->optimization_callback();
    cslam_common_interfaces::msg::RobotIdsAndOrigin msg;
    for (auto &other : robots) {
      if (other->id == robot.id) continue;
      msg.robots.ids.push_back(other->id);
      msg.origins.ids.push_back(other->manager->origin_robot_id_);
    }
    robot.manager->epochs_->stamp(msg);
    robot.manager->current_neighbors_callback(
        std::make_shared<const cslam_common_interfaces::msg::RobotIdsAndOrigin>(msg));
  }

  // Steps one robot's state machine, spinning every node, until `done`.
  bool step_until(int id, std::function<bool(const DecentralizedPGO &)> done) {
    for (int step = 0; step < 2000; ++step) {
      if (done(manager(id))) return true;
      manager(id).optimization_loop_callback();
      spin();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    std::cout << "robot " << id << " did not reach the expected state" << std::endl;
    return false;
  }

  bool round(int solver = -1, std::function<void()> during_solve = {}) {
    for (auto &robot : robots) robot->manager->optimization_callback();
    for (auto &robot : robots) start_round(*robot);
    for (int step = 0; step < 2000; ++step) {
      bool idle = true;
      for (auto &robot : robots) {
        auto &m = *robot->manager;
        m.optimization_loop_callback();
        if (m.optimizer_state_ == OptimizerState::OPTIMIZATION) {
          if (robot->id == solver && during_solve) {
            during_solve();
            during_solve = {};
          }
          m.optimization_result_.wait();
        }
        idle &= m.optimizer_state_ == OptimizerState::IDLE;
      }
      spin();
      if (idle) {
        settle();
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    std::cout << "round did not finish" << std::endl;
    return false;
  }

  std::vector<size_t> report_counts() const {
    std::vector<size_t> counts;
    for (const auto &robot : robots) counts.push_back(robot->reports.size());
    return counts;
  }

  // Robots whose poses the latest report to `id` was solved with.
  std::set<unsigned int> participants(int id) const {
    const auto &reports = robots[id]->reports;
    if (reports.empty()) return {};
    return {reports.back().participant_robot_ids.begin(),
            reports.back().participant_robot_ids.end()};
  }
};

bool check(bool condition, const std::string &what) {
  std::cout << (condition ? "  ok: " : "  FAILED: ") << what << std::endl;
  return condition;
}

std::string ids(const std::set<unsigned int> &set) {
  std::string text = "{";
  for (auto id : set) text += (text.size() > 1 ? "," : "") + std::to_string(id);
  return text + "}";
}

// Robot 1 drives a 15 m square and 6 m past its start, with odometry that
// over-reads distance by 1% and yaw by 2 mrad per keyframe. Ten intra-robot
// loop closures relate the second pass to the first.
void drive_drifting_loop(Fleet &fleet, int id) {
  auto &robot = *fleet.robots[id];
  gtsam::Values odometry;
  gtsam::Pose3 truth, measured;
  for (int i = 0; i < 132; ++i) {
    if (i > 0) {
      const double turn = i % 30 == 0 ? M_PI / 2 : 0.0;
      truth = truth.compose(gtsam::Pose3(gtsam::Rot3::Rz(turn), gtsam::Point3(0.5, 0, 0)));
      measured = measured.compose(
          gtsam::Pose3(gtsam::Rot3::Rz(turn + 0.002), gtsam::Point3(0.505, 0, 0)));
    }
    odometry.insert(pose_key(id, i), measured);
    robot.truth.insert(pose_key(id, i), placement(id).compose(truth));
  }
  robot.drive(odometry);
  for (int k = 0; k < 10; ++k) {
    cslam_common_interfaces::msg::IntraRobotLoopClosure msg;
    robot.manager->epochs_->stamp(msg);
    msg.keyframe0_id = 120 + k;
    msg.keyframe1_id = k;
    msg.success = true;
    msg.transform = gtsam_pose_to_transform_msg(
        robot.truth.at<gtsam::Pose3>(pose_key(id, 120 + k))
            .between(robot.truth.at<gtsam::Pose3>(pose_key(id, k))));
    robot.manager->intra_robot_loop_closure_callback(
        std::make_shared<const cslam_common_interfaces::msg::IntraRobotLoopClosure>(msg));
  }
}

// Largest distance of a robot's poses from their true place in its own frame.
double max_error_m(const Robot &robot, const gtsam::Values &estimate) {
  double worst = 0;
  for (const auto &key_value : robot.truth) {
    const auto truth = placement(robot.id).inverse().compose(
        robot.truth.at<gtsam::Pose3>(key_value.key));
    worst = std::max(worst, (estimate.at<gtsam::Pose3>(key_value.key).translation() -
                             truth.translation()).norm());
  }
  return worst;
}

// No inter-robot links: every robot optimizes alone, nobody collects a graph,
// and robot 1's intra-robot closures correct its drift. Before the patch robots
// 1 and 2 deferred to robot 0 and were never optimized.
bool unlinked_robots_optimize_alone() {
  std::cout << "unlinked robots optimize alone" << std::endl;
  Fleet fleet;
  fleet.robots[0]->drive_straight();
  drive_drifting_loop(fleet, 1);
  fleet.robots[2]->drive_straight();
  bool ok = fleet.wait_for_discovery() && fleet.round();
  for (int id = 0; id < kRobots; ++id) {
    const auto &robot = *fleet.robots[id];
    ok &= check(robot.reports.size() == 1 && robot.optimizers_since(0) == std::set<unsigned int>{unsigned(id)} &&
                    fleet.participants(id) == std::set<unsigned int>{unsigned(id)},
                "robot " + std::to_string(id) + " solved alone by itself, optimizers " +
                    ids(robot.optimizers_since(0)));
    ok &= check(fleet.manager(id).pose_graph_sources_.empty(),
                "robot " + std::to_string(id) + " collected no pose graph");
  }
  if (fleet.robots[1]->reports.empty()) return false;
  const double odometry = max_error_m(*fleet.robots[1], *fleet.manager(1).odometry_pose_estimates_);
  const double solved = max_error_m(
      *fleet.robots[1], *values_msg_to_gtsam(fleet.robots[1]->reports.back().estimates));
  std::cout << "  robot 1 drift: odometry " << odometry << " m, solved " << solved << " m"
            << std::endl;
  ok &= check(odometry > 1.0 && solved < 0.2 * odometry, "intra-robot closures reduce the drift");
  return ok;
}

// Robots 1 and 2 are linked, robot 0 is present but not linked to either:
// robot 1 optimizes {1,2} and robot 0 optimizes {0}.
bool linked_pair_beside_unlinked_lower_id() {
  std::cout << "1-2 linked, 0 unlinked" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(1, 2);
  bool ok = fleet.wait_for_discovery() && fleet.round();
  ok &= check(fleet.robots[0]->optimizers_since(0) == std::set<unsigned int>{0} &&
                  fleet.participants(0) == std::set<unsigned int>{0},
              "robot 0 solves {0}, participants " + ids(fleet.participants(0)));
  ok &= check(fleet.manager(0).pose_graph_sources_.empty(), "robot 0 collects no graph");
  ok &= check(fleet.manager(1).pose_graph_sources_ == std::set<unsigned int>{2},
              "robot 1 collects robot 2's graph only");
  for (int id : {1, 2})
    ok &= check(fleet.robots[id]->optimizers_since(0) == std::set<unsigned int>{1} &&
                    fleet.participants(id) == std::set<unsigned int>{1, 2},
                "robot " + std::to_string(id) + " solved by robot 1 with {1,2}, optimizers " +
                    ids(fleet.robots[id]->optimizers_since(0)));
  return ok;
}

// Robots only reported to by `optimizer` since the given report counts, with
// the latest report solved over `participants`.
bool owned_by(Fleet &fleet, const std::vector<size_t> &since, unsigned int optimizer,
              const std::set<unsigned int> &participants) {
  bool ok = true;
  for (auto id : participants) {
    const auto optimizers = fleet.robots[id]->optimizers_since(since[id]);
    ok &= check(optimizers == std::set<unsigned int>{optimizer} &&
                    fleet.participants(id) == participants,
                "robot " + std::to_string(id) + " reported to by " + ids(optimizers) +
                    " with " + ids(fleet.participants(id)));
  }
  return ok;
}

// A transitive chain 0-2-1: robot 0 is the only optimizer.
bool transitive_chain_has_one_optimizer() {
  std::cout << "chain 0-2-1" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(0, 2);
  fleet.link_robots(2, 1);
  bool ok = fleet.wait_for_discovery() && fleet.round();
  ok &= check(!fleet.manager(1).is_optimizer() && !fleet.manager(2).is_optimizer(),
              "robots 1 and 2 defer");
  ok &= check(fleet.manager(0).pose_graph_sources_ == std::set<unsigned int>{1, 2},
              "robot 0 collects robots 1 and 2");
  ok &= owned_by(fleet, {0, 0, 0}, 0, {0, 1, 2});
  return ok;
}

// Robot 1 owns {1,2}; a closure then links robot 2 to robot 0, either between
// rounds or while robot 1 is solving. Ownership moves to robot 0, robot 1
// publishes nothing more, and robot 0's solution orders after robot 1's.
bool link_moves_ownership(bool during_solve) {
  std::cout << "0-2 link appears " << (during_solve ? "during robot 1's solve" : "between rounds")
            << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(1, 2);
  bool ok = fleet.wait_for_discovery();
  uint64_t owner_clock = 0;
  if (during_solve) {
    auto link = [&fleet]() { fleet.link_robots(0, 2); };
    ok &= fleet.round(1, link);
    ok &= check(fleet.robots[1]->optimizers_since(0).count(1) == 0 &&
                    fleet.robots[2]->optimizers_since(0).empty(),
                "robot 1 drops the solution it computed for {1,2}");
  } else {
    ok &= fleet.round() && owned_by(fleet, {0, 0, 0}, 1, {1, 2});
    if (fleet.robots[2]->reports.empty()) return false;
    owner_clock = fleet.robots[2]->reports.back().solution_clock;
    fleet.link_robots(0, 2);
  }
  const auto since = fleet.report_counts();
  ok &= fleet.round() && owned_by(fleet, since, 0, {0, 1, 2});
  ok &= check(!fleet.robots[2]->reports.empty() &&
                  fleet.robots[2]->reports.back().solution_clock > owner_clock &&
                  fleet.manager(2).applied_optimizer_id_ == 0 &&
                  fleet.manager(1).applied_optimizer_id_ == 0,
              "robots 1 and 2 adopt robot 0's solution");
  return ok;
}

// Robot 1 owns {1,2}, then robots 0 and 2 receive a 0-2 closure that robot 1
// has not received yet; robot 2's graph reports it. Robot 1 skips its round
// instead of solving {1,2} beside robot 0, or of republishing its cached
// solution for the unchanged {1,2} graph.
bool stale_view_defers() {
  std::cout << "robot 1 has not seen the 0-2 link" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(1, 2);
  bool ok = fleet.wait_for_discovery() && fleet.round() &&
            owned_by(fleet, {0, 0, 0}, 1, {1, 2});
  fleet.link_robots(0, 2, {0, 2});
  const auto since = fleet.report_counts();
  ok &= fleet.round();
  ok &= check(fleet.manager(1).pose_graph_sources_ == std::set<unsigned int>{2},
              "robot 1 elects itself and collects robot 2");
  ok &= owned_by(fleet, since, 0, {0, 1, 2});
  return ok;
}

// Robot 2 has not received the 1-2 closure yet, so its graph does not report
// the link: robot 1 leaves it out, and each optimizes alone.
bool unacknowledged_link_is_not_solved() {
  std::cout << "robot 2 has not seen the 1-2 link" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(1, 2, {1});
  bool ok = fleet.wait_for_discovery() && fleet.round();
  ok &= check(fleet.manager(1).pose_graph_sources_ == std::set<unsigned int>{2},
              "robot 1 collects robot 2");
  for (unsigned int id = 0; id < kRobots; ++id) ok &= owned_by(fleet, {0, 0, 0}, id, {id});
  return ok;
}

// Solving state helpers for the handover races below.
bool solving(const DecentralizedPGO &m) { return m.optimizer_state_ == OptimizerState::OPTIMIZATION; }
bool idle(const DecentralizedPGO &m) { return m.optimizer_state_ == OptimizerState::IDLE; }

bool reported_by(const Robot &robot, unsigned int optimizer) {
  return robot.optimizers_since(0).count(optimizer) > 0;
}

// Review r0: robot 1 is solving {1,2} when a 0-2 closure reaches robots 0 and
// 2 only. Robot 0 collects and solves {0,1,2}, then robot 1 finishes before
// robot 0 publishes. Robot 0's request for robot 1's graph revokes robot 1's
// round, so robot 1 publishes nothing for {1,2}.
bool delayed_link_during_solve_is_revoked() {
  std::cout << "0-2 link reaches robots 0 and 2 only while robot 1 solves" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(1, 2);
  bool ok = fleet.wait_for_discovery();
  fleet.start_round(*fleet.robots[1]);
  ok &= fleet.step_until(1, solving);
  fleet.manager(1).optimization_result_.wait();
  fleet.link_robots(0, 2, {0, 2});
  fleet.start_round(*fleet.robots[0]);
  ok &= fleet.step_until(0, solving);
  fleet.manager(0).optimization_result_.wait();
  ok &= check(fleet.manager(0).pose_graph_sources_ == std::set<unsigned int>{1, 2} &&
                  fleet.manager(0).aggregate_pose_graph_.second->size() == 300,
              "robot 0 collected robots 1 and 2 and solves {0,1,2}");
  // Robot 1's solve outlasts the claim: the revoked round stays revoked.
  fleet.manager(1).claim_deadline_ = std::chrono::steady_clock::now();
  ok &= fleet.step_until(1, idle);
  fleet.settle();
  ok &= check(!reported_by(*fleet.robots[1], 1) && !reported_by(*fleet.robots[2], 1),
              "robot 1 publishes nothing for {1,2}");
  ok &= fleet.step_until(0, idle);
  fleet.settle();
  ok &= owned_by(fleet, {0, 0, 0}, 0, {0, 1, 2});
  return ok;
}

// The only interleaving left: robot 1 shares its {1,2} result after robot 0
// asked for its graph but before robot 1 handled the request. Robot 1's reply
// then carries that result's clock, so robot 0's result orders after it, and
// every robot ends on robot 0's solution after at most one transient one.
bool escaped_result_orders_before_the_owner() {
  std::cout << "robot 1 shares {1,2} before it handles robot 0's request" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(1, 2);
  bool ok = fleet.wait_for_discovery();
  fleet.start_round(*fleet.robots[1]);
  ok &= fleet.step_until(1, solving);
  fleet.manager(1).optimization_result_.wait();
  fleet.link_robots(0, 2, {0, 2});
  fleet.start_round(*fleet.robots[0]);
  fleet.manager(0).optimization_loop_callback();  // publishes the requests, unspun
  fleet.manager(1).optimization_loop_callback();  // robot 1 shares {1,2} first
  ok &= fleet.step_until(0, idle);
  fleet.settle();
  const auto &to2 = fleet.robots[2]->reports;
  uint64_t escaped = 0, owner = 0;
  size_t escaped_count = 0;
  for (const auto &report : to2) {
    if (report.optimizer_robot_id == 1) { escaped = report.solution_clock; ++escaped_count; }
    if (report.optimizer_robot_id == 0) owner = report.solution_clock;
  }
  ok &= check(escaped_count == 1 && owner > escaped,
              "one escaped result at clock " + std::to_string(escaped) +
                  ", robot 0's result orders after it at " + std::to_string(owner));
  ok &= check(fleet.manager(1).applied_optimizer_id_ == 0 &&
                  fleet.manager(2).applied_optimizer_id_ == 0 &&
                  fleet.manager(2).applied_solution_clock_ == owner,
              "robots 1 and 2 end on robot 0's solution");
  ok &= check(fleet.participants(1) == std::set<unsigned int>{0, 1, 2} &&
                  fleet.participants(2) == std::set<unsigned int>{0, 1, 2},
              "latest reports are robot 0's {0,1,2}");
  return ok;
}

// Robot 2 receives the old owner's {1,2} result and the new owner's {0,1,2}
// at the same clock, in either order: it ends on robot 0's, the election's
// priority (lowest origin, then lowest optimizer id).
bool equal_clock_prefers_priority(bool new_owner_first) {
  std::cout << "equal clocks, " << (new_owner_first ? "robot 0's" : "robot 1's")
            << " result first" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  auto result = [&fleet](unsigned int optimizer, std::vector<uint32_t> participants, double x) {
    Result msg;
    fleet.manager(optimizer).epochs_->stamp(msg);
    msg.success = true;
    msg.solution_clock = 5;
    msg.optimizer_robot_id = optimizer;
    msg.origin_robot_id = optimizer;
    msg.participant_robot_ids = participants;
    gtsam::Values estimates;
    for (const auto &key_value : *fleet.manager(2).odometry_pose_estimates_)
      estimates.insert(key_value.key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0, 0))
                                          .compose(key_value.value.cast<gtsam::Pose3>()));
    msg.estimates = gtsam_values_to_msg(estimates);
    gtsam::Values anchor;
    anchor.insert(pose_key(optimizer, 0), gtsam::Pose3());
    msg.anchor_estimates = gtsam_values_to_msg(anchor);
    return std::make_shared<const Result>(msg);
  };
  const auto old_owner = result(1, {1, 2}, 1.0), new_owner = result(0, {0, 1, 2}, 2.0);
  auto &m = fleet.manager(2);
  if (new_owner_first) {
    m.optimized_estimates_callback(new_owner);
    m.optimized_estimates_callback(old_owner);
  } else {
    m.optimized_estimates_callback(old_owner);
    m.optimized_estimates_callback(new_owner);
  }
  const auto first = m.current_pose_estimates_->at<gtsam::Pose3>(pose_key(2, 0));
  return check(m.applied_solution_clock_ == 5 && m.applied_optimizer_id_ == 0 &&
                   m.origin_robot_id_ == 0 && std::abs(first.x() - 2.0) < 1e-9,
               "robot 2 applies robot 0's solution, optimizer " +
                   std::to_string(m.applied_optimizer_id_));
}

// Review r1: robot 0's collection must not be satisfied by an older graph
// from robot 1 on the shared topic, here a delayed reply to robot 0's
// previous request, carrying a clock from before robot 1's revocation.
// Robot 1 is solving {1,2}; the 0-2 closure reaches robots 0 and 2 only;
// robot 0 requests, the stale reply and robot 2's reply arrive, and robot 1
// shares {1,2} before it handles robot 0's request. Robot 0 waits for robot
// 1's reply to this request, so its result orders strictly after the escaped
// one; robots 1 and 2 end on it whether the escaped result arrives before
// robot 0's (as delivered) or after it (delivered again at the end).
bool stale_reply_does_not_satisfy_collection() {
  std::cout << "a stale reply from robot 1 arrives before robot 0's request is handled" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(1, 2);
  bool ok = fleet.wait_for_discovery();
  // Robot 1's reply to robot 0's previous request, still in flight.
  cslam_common_interfaces::msg::RobotIds previous;
  fleet.manager(0).epochs_->stamp(previous);
  previous.ids = {1, 2, 0};
  previous.request_id = fleet.manager(0).request_id_;
  const auto stale = fleet.manager(1).fill_pose_graph_msg(previous);
  fleet.start_round(*fleet.robots[1]);
  ok &= fleet.step_until(1, solving);
  fleet.manager(1).optimization_result_.wait();
  fleet.link_robots(0, 2, {0, 2});
  fleet.start_round(*fleet.robots[0]);
  fleet.manager(0).optimization_loop_callback();  // requests robots 1 and 2
  fleet.manager(1).pose_graph_publisher_->publish(stale);
  for (int i = 0; i < 100 && !fleet.manager(0).received_pose_graphs_[2]; ++i) {
    rclcpp::spin_some(fleet.robots[0]->node);
    rclcpp::spin_some(fleet.robots[2]->node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  for (int i = 0; i < 20; ++i) {
    rclcpp::spin_some(fleet.robots[0]->node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ok &= check(fleet.manager(0).received_pose_graphs_[2] && !fleet.manager(0).received_pose_graphs_[1] &&
                  fleet.manager(0).optimizer_state_ == OptimizerState::WAITING_FOR_NEIGHBORS_POSEGRAPHS,
              "robot 0 ignores the stale graph and waits for robot 1's reply");
  fleet.manager(1).optimization_loop_callback();  // robot 1 shares {1,2} first
  // Robot 0 runs before robot 1 handles its request: had it accepted the
  // stale graph, it would share now, at the escaped result's clock.
  for (int i = 0; i < 200 && !idle(fleet.manager(0)); ++i) {
    fleet.manager(0).optimization_loop_callback();
    if (solving(fleet.manager(0))) fleet.manager(0).optimization_result_.wait();
    rclcpp::spin_some(fleet.robots[0]->node);
    rclcpp::spin_some(fleet.robots[2]->node);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ok &= fleet.step_until(0, idle);
  fleet.settle();
  const Result *escaped = nullptr;
  uint64_t owner = 0;
  for (const auto &report : fleet.robots[2]->reports) {
    if (report.optimizer_robot_id == 1) escaped = &report;
    if (report.optimizer_robot_id == 0) owner = report.solution_clock;
  }
  ok &= check(escaped && owner > escaped->solution_clock,
              "robot 0's result orders strictly after the escaped one, " + std::to_string(owner) +
                  " > " + (escaped ? std::to_string(escaped->solution_clock) : "none"));
  auto on_owner = [&fleet, owner](const std::string &when) {
    return check(fleet.manager(1).applied_optimizer_id_ == 0 &&
                     fleet.manager(2).applied_optimizer_id_ == 0 &&
                     fleet.manager(2).applied_solution_clock_ == owner &&
                     fleet.manager(2).origin_robot_id_ == 0,
                 "robots 1 and 2 on robot 0's solution, escaped result " + when);
  };
  ok &= on_owner("delivered first");
  if (escaped) {
    const auto late = std::make_shared<const Result>(*escaped);
    fleet.manager(2).optimized_estimates_callback(late);
    ok &= on_owner("delivered again after robot 0's");
  }
  return ok;
}

// Equal clocks under correlation (review r2): robot 0 has the new 0-2
// closure but not yet the older 1-2 one, so it never asks robot 1 and
// nothing revokes robot 1's round. Robot 0 solves {0,2} and robot 1 shares
// {1,2} at the same clock. Robot 2 ends on robot 0's result in either
// delivery order (the election's priority, autonomy/solution_rank.py), and
// once the 1-2 closure reaches robot 0 its next round owns all three at a
// strictly larger clock.
bool uncollected_old_owner_resolves_to_priority() {
  std::cout << "robot 0 lacks the 1-2 link and never asks robot 1" << std::endl;
  Fleet fleet;
  for (auto &robot : fleet.robots) robot->drive_straight();
  fleet.link_robots(1, 2, {1, 2});
  bool ok = fleet.wait_for_discovery();
  fleet.start_round(*fleet.robots[1]);
  ok &= fleet.step_until(1, solving);
  fleet.manager(1).optimization_result_.wait();
  fleet.link_robots(0, 2, {0, 2});
  fleet.start_round(*fleet.robots[0]);
  ok &= fleet.step_until(0, solving);
  fleet.manager(0).optimization_result_.wait();
  ok &= check(fleet.manager(0).pose_graph_sources_ == std::set<unsigned int>{2},
              "robot 0 asks only robot 2");
  ok &= fleet.step_until(1, idle) && fleet.step_until(0, idle);
  fleet.settle();
  std::optional<Result> old_owner, new_owner;
  for (const auto &report : fleet.robots[2]->reports) {
    if (report.optimizer_robot_id == 1) old_owner = report;
    if (report.optimizer_robot_id == 0) new_owner = report;
  }
  if (!old_owner || !new_owner) return check(false, "both owners published to robot 2");
  const uint64_t clock = new_owner->solution_clock;
  ok &= check(old_owner->solution_clock == clock,
              "both owners at clock " + std::to_string(clock));
  auto on_new_owner = [&fleet, clock](const std::string &when) {
    auto &m = fleet.manager(2);
    return check(m.applied_optimizer_id_ == 0 && m.origin_robot_id_ == 0 &&
                     m.applied_solution_clock_ == clock,
                 "robot 2 on robot 0's result, " + when);
  };
  ok &= on_new_owner("robot 1's delivered first");
  fleet.manager(2).optimized_estimates_callback(std::make_shared<const Result>(*old_owner));
  ok &= on_new_owner("robot 1's delivered again after robot 0's");
  // The delayed 1-2 closure reaches robot 0; its next round asks robot 1.
  fleet.link_robots(1, 2, {0});
  auto since = fleet.report_counts();
  ok &= fleet.round() && owned_by(fleet, since, 0, {0, 1, 2});
  ok &= check(fleet.manager(1).applied_optimizer_id_ == 0 &&
                  fleet.manager(2).applied_optimizer_id_ == 0 &&
                  fleet.manager(2).applied_solution_clock_ > clock,
              "next round: robots 1 and 2 on robot 0's {0,1,2} at clock " +
                  std::to_string(fleet.manager(2).applied_solution_clock_));
  return ok;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  bool ok = unlinked_robots_optimize_alone();
  ok &= linked_pair_beside_unlinked_lower_id();
  ok &= transitive_chain_has_one_optimizer();
  ok &= link_moves_ownership(false);
  ok &= link_moves_ownership(true);
  ok &= stale_view_defers();
  ok &= unacknowledged_link_is_not_solved();
  ok &= delayed_link_during_solve_is_revoked();
  ok &= escaped_result_orders_before_the_owner();
  ok &= stale_reply_does_not_satisfy_collection();
  ok &= uncollected_old_owner_resolves_to_priority();
  ok &= equal_clock_prefers_priority(false);
  ok &= equal_clock_prefers_priority(true);
  rclcpp::shutdown();
  std::cout << (ok ? "election: all passed" : "election: FAILED") << std::endl;
  return ok ? 0 : 1;
}
