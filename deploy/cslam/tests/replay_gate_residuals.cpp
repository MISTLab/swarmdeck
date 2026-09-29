// Replay persisted gate residuals through the same predicate as the optimizer.
// stdin: translation_m rotation_rad path_m; stdout: old_accept new_accept.
#include <cslam/back_end/inter_robot_gate.h>
#include <iostream>
int main() {
  auto current=cslam::GateParameters::simulation(), old=current;
  old.translation_floor=1.; old.translation_per_m=.02;
  old.rotation_floor=3.*M_PI/180.; old.rotation_per_m=.02*M_PI/180.;
  double translation,rotation,path;
  while (std::cin>>translation>>rotation>>path)
    std::cout<<cslam::gate_residual_consistent(translation,rotation,path,old)<<' '
             <<cslam::gate_residual_consistent(translation,rotation,path,current)<<'\n';
}
