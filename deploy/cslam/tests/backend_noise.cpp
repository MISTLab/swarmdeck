#include <cslam/back_end/backend_noise.h>
#include <cassert>
#include <cmath>
#include <iostream>
int main() {
  cslam::BackendNoise hardware;
  for (double step : {0.0, 0.25, 1.0, 10.0}) {
    auto sigma = hardware.odometry(step)->sigmas();
    assert(std::abs(sigma(0)-0.01)<1e-12);
    assert(std::abs(sigma(3)-0.1)<1e-12);
  }
  const auto sim = cslam::BackendNoise::simulation();
  auto sigma=sim.odometry(0.25)->sigmas();
  assert(std::abs(sigma(3)-0.007)<1e-12);
  assert(std::abs(sigma(0)-0.07*M_PI/180)<1e-12);
  assert(sim.odometry(0)->sigmas().minCoeff()>0);
  assert(sim.odometry(1)->sigmas()(3)>sigma(3));
  assert(std::abs(sim.closure()->sigmas()(3)-0.4)<1e-12);
  assert(std::abs(sim.closure()->sigmas()(0)-2.5*M_PI/180)<1e-12);
  assert(std::abs(hardware.closure()->sigmas()(0)-0.01)<1e-12);
  std::cout<<"Hardware unchanged; simulation step-scaled odometry and closure sigmas passed\n";
}
