#include "loop_functions/ground_truth_twist.h"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace argos;

void Check(const CVector3& actual, const CVector3& expected) {
   if(!std::isfinite(actual.GetX()) || !std::isfinite(actual.GetY()) ||
      !std::isfinite(actual.GetZ()) || (actual - expected).Length() > 1e-9) {
      throw std::runtime_error("incorrect or non-finite ground-truth rotation rate");
   }
}

int main() {
   using swarmdeck::AngularVelocityBetween;
   Check(AngularVelocityBetween(CQuaternion(), CQuaternion(), 0.1), CVector3::ZERO);
   Check(AngularVelocityBetween(CQuaternion(), CQuaternion(), 0.0), CVector3::ZERO);
   // Roundoff in inverse(previous)*current can put w just outside acos's
   // domain while the vector part remains tiny but nonzero at rest.
   Check(AngularVelocityBetween(CQuaternion(), CQuaternion(1.0000000000000002,
         1e-17, -1e-17, 1e-17), 0.1), CVector3::ZERO);
   Check(AngularVelocityBetween(CQuaternion(), CQuaternion(-1,0,0,0), 0.1), CVector3::ZERO);
   Check(AngularVelocityBetween(CQuaternion(), CQuaternion(CRadians(-0.02), CVector3::Z), 0.1),
         CVector3(0,0,-0.2));
   Check(AngularVelocityBetween(CQuaternion(), CQuaternion(CRadians(0.02), CVector3::X), 0.1),
         CVector3(0.2,0,0));
   Check(AngularVelocityBetween(CQuaternion(), CQuaternion(-std::cos(0.01),
         -std::sin(0.01),0,0), 0.1), CVector3(0.2,0,0));
   Check(AngularVelocityBetween(CQuaternion(CRadians(3.13), CVector3::Z),
         CQuaternion(CRadians(-3.13), CVector3::Z), 0.1), CVector3(0,0,(2*ARGOS_PI-6.26)/0.1));
   std::cout << "ground-truth rotation rates finite and signed\n";
}
