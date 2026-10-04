#ifndef CSLAM_MESH_TOPICS_H
#define CSLAM_MESH_TOPICS_H

// Directional mesh topics for C-SLAM peer endpoints (exploration v2, spec 9.2).
// The C++ twin of cslam/mesh_topics.py; both are checked against the same
// case table, deploy/cslam/tests/mesh_topic_cases.json.
//
// Disabled, every function returns its legacy input unchanged. Enabled, a peer
// publishes on /swarmdeck/mesh/tx/robot_<local>/<channel> and hears each source
// on /swarmdeck/mesh/rx/robot_<local>/robot_<source>/<channel>, where <channel>
// is the logical topic resolved in the /r<local> namespace, without its
// leading slash and with '/' replaced by '_'. Mesh endpoints are volatile.

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace cslam {

inline const char* const kMeshTopicsParameter = "swarmdeck.mesh_topics";

inline std::string mesh_robot_name(int robot) {
  if (robot < 0) throw std::invalid_argument("C-SLAM robot index must be non-negative");
  return "robot_" + std::to_string(robot);
}

inline std::string mesh_channel(int local_robot, const std::string& logical_topic) {
  mesh_robot_name(local_robot);
  if (logical_topic.find_first_not_of('/') == std::string::npos)
    throw std::invalid_argument("invalid logical topic '" + logical_topic + "'");
  std::string resolved = logical_topic[0] == '/'
      ? logical_topic.substr(1)
      : "r" + std::to_string(local_robot) + "/" + logical_topic;
  std::replace(resolved.begin(), resolved.end(), '/', '_');
  return resolved;
}

inline std::string mesh_publish_topic(int local_robot, const std::string& logical_topic,
                                      bool enabled) {
  if (!enabled) return logical_topic;
  const auto channel = mesh_channel(local_robot, logical_topic);
  return "/swarmdeck/mesh/tx/" + mesh_robot_name(local_robot) + "/" + channel;
}

inline std::string mesh_receive_topic(int local_robot, int source_robot,
                                      const std::string& logical_topic, bool enabled) {
  if (!enabled) return logical_topic;
  const auto channel = mesh_channel(local_robot, logical_topic);
  return "/swarmdeck/mesh/rx/" + mesh_robot_name(local_robot) + "/" +
         mesh_robot_name(source_robot) + "/" + channel;
}

// The single legacy subscription when disabled; one receive topic per robot
// when enabled (a robot's own messages come back through the relay).
inline std::vector<int> mesh_sources(int local_robot, int robot_count, bool enabled) {
  mesh_robot_name(local_robot);
  if (!enabled) return {local_robot};
  if (local_robot >= robot_count)
    throw std::invalid_argument("C-SLAM robot index outside the fleet");
  std::vector<int> sources(robot_count);
  for (int robot = 0; robot < robot_count; ++robot) sources[robot] = robot;
  return sources;
}

inline rclcpp::QoS mesh_qos(rclcpp::QoS qos, bool enabled) {
  if (enabled) qos.durability_volatile();
  return qos;
}

// False unless the node declared and set swarmdeck.mesh_topics.
inline bool mesh_topics_enabled(const std::shared_ptr<rclcpp::Node>& node) {
  bool enabled = false;
  node->get_parameter_or(kMeshTopicsParameter, enabled, false);
  return enabled;
}

}  // namespace cslam

#endif
