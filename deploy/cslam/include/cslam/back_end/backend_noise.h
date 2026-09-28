#pragma once
#include <gtsam/linear/NoiseModel.h>
#include <cmath>
#include <stdexcept>

namespace cslam {
struct BackendNoise {
  // Hardware retains upstream's constant per-factor sigma until qualified.
  double odometry_translation_floor_m = 0.1;
  double odometry_rotation_floor_rad = 0.01;
  double odometry_translation_per_m = 0.0;
  double odometry_rotation_per_m = 0.0;
  double closure_translation_m = 0.1;
  double closure_rotation_rad = 0.01;
  static BackendNoise simulation() {
    BackendNoise n;
    n.odometry_translation_floor_m = 0.002;
    n.odometry_rotation_floor_rad = 0.02 * M_PI / 180.0;
    n.odometry_translation_per_m = 0.02;
    n.odometry_rotation_per_m = 0.2 * M_PI / 180.0;
    n.closure_translation_m = 0.4;
    n.closure_rotation_rad = 2.5 * M_PI / 180.0;
    return n;
  }
  static gtsam::noiseModel::Diagonal::shared_ptr model(double rotation, double translation) {
    if (!std::isfinite(rotation) || !std::isfinite(translation) || rotation <= 0 || translation <= 0)
      throw std::invalid_argument("Backend noise sigma must be finite and positive");
    return gtsam::noiseModel::Diagonal::Sigmas(
        (gtsam::Vector(6) << rotation, rotation, rotation,
                             translation, translation, translation).finished());
  }
  gtsam::noiseModel::Diagonal::shared_ptr odometry(double step_m) const {
    if (!std::isfinite(step_m) || step_m < 0 ||
        odometry_translation_per_m < 0 || odometry_rotation_per_m < 0)
      throw std::invalid_argument("Backend odometry step and drift must be nonnegative");
    return model(odometry_rotation_floor_rad + odometry_rotation_per_m * step_m,
                 odometry_translation_floor_m + odometry_translation_per_m * step_m);
  }
  gtsam::noiseModel::Diagonal::shared_ptr closure() const {
    return model(closure_rotation_rad, closure_translation_m);
  }
};
}
