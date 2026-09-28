#pragma once
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Pose3.h>

namespace cslam {
// Registration time is immutable measurement provenance, not arrival time.
class StampedBetweenFactor : public gtsam::BetweenFactor<gtsam::Pose3> {
 public:
  uint64_t stamp_ns;
  StampedBetweenFactor(gtsam::Key a, gtsam::Key b, const gtsam::Pose3& pose,
                       const gtsam::SharedNoiseModel& noise, uint64_t stamp = 0)
      : gtsam::BetweenFactor<gtsam::Pose3>(a, b, pose, noise), stamp_ns(stamp) {}
};
}
