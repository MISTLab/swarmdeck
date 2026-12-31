#pragma once

#include <argos3/core/utility/math/quaternion.h>
#include <cmath>

namespace swarmdeck {

/* Body-frame rotation rate between two origin-anchor observations. */
inline argos::CVector3 AngularVelocityBetween(const argos::CQuaternion& previous,
                                             const argos::CQuaternion& current,
                                             argos::Real dt) {
   using namespace argos;
   CQuaternion delta = previous.Inverse() * current;
   CVector3 vector(delta.GetX(), delta.GetY(), delta.GetZ());
   Real length = vector.Length();
   if(length == 0.0 || dt <= 0.0) return CVector3::ZERO;
   // atan2 is well-conditioned near identity even when roundoff puts w
   // outside [-1,1]. ToAngleAxis uses acos(w), which then produces NaN.
   Real radians = 2.0 * std::atan2(length, delta.GetW());
   if(radians > ARGOS_PI) radians -= 2.0 * ARGOS_PI;
   return vector * (radians / (length * dt));
}

}
