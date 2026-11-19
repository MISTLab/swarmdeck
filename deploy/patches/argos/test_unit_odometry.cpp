// The drift odometry sensor of an installed ARGoS, driven for 1000 simulated
// seconds at 100 ticks a second with the float32 quaternions a physics engine
// hands it and no drift configured: the distance it reports must be the
// distance driven. Exit 0 if it is within 0.01 %, 1 if not (the unpatched
// sensor over-reads the last 100 m by about 1 %).
#include <argos3/core/simulator/entity/composable_entity.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/core/simulator/simulator.h>
#include <argos3/plugins/robots/generic/simulator/odometry_default_sensor.h>
#include <cmath>
#include <cstdio>
#include <random>

using namespace argos;

struct Robot : CComposableEntity {
   Robot() : CComposableEntity(nullptr, "robot") {
      Body = new CEmbodiedEntity(this, "body", CVector3(), CQuaternion());
      AddComponent(*Body);
   }
   std::string GetTypeDescription() const override { return "robot"; }
   CEmbodiedEntity* Body;
};

// One physics tick of a body turning at f_yaw_rate, as a float32 engine
// integrates and normalises it.
static void Turn(float q[4], float f_yaw_rate) {
   const float h = 0.5f * 0.01f * f_yaw_rate;
   const float r[4] = {q[0] - h * q[3], q[1] - h * q[2], q[2] + h * q[1], q[3] + h * q[0]};
   const float n = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);
   for(int i = 0; i < 4; ++i) q[i] = r[i] / n;
}

int main(int argc, char** argv) {
   if(argc != 2) return 2;
   CSimulator& cSimulator = CSimulator::GetInstance();
   cSimulator.SetExperimentFileName(argv[1]);
   cSimulator.LoadExperiment(true);
   Robot cRobot;
   COdometryDriftSensor cSensor;
   cSensor.SetRobot(cRobot);
   TConfigurationNode tNode("odometry");
   cSensor.Init(tNode);
   SAnchor& sAnchor = cRobot.Body->GetOriginAnchor();
   std::mt19937 cRandom(1);
   std::normal_distribution<float> cYawRate(0.0f, 0.3f);
   float q[4] = {1.0f, 0.0f, 0.0f, 0.0f}, fYawRate = 0.0f;
   CVector3 cTruth, cReported;
   Real fDriven = 0.0, fReported = 0.0;
   const int nTicks = 100000, nLast = 10000;
   for(int nTick = 0; nTick < nTicks; ++nTick) {
      if(nTick % 500 == 0) fYawRate = cYawRate(cRandom);
      Turn(q, fYawRate);
      const CQuaternion cOrientation(q[0], q[1], q[2], q[3]);
      CVector3 cStep(0.01, 0.0, 0.0);
      cStep.Rotate(cOrientation);
      cTruth += cStep;
      sAnchor.Position = cTruth;
      sAnchor.Orientation = cOrientation;
      cSensor.Update();
      const CVector3 cNow = cSensor.GetReading().Position;
      if(nTick >= nTicks - nLast) {
         fDriven += cStep.Length();
         fReported += (cNow - cReported).Length();
      }
      cReported = cNow;
   }
   const Real fScale = fReported / fDriven;
   std::printf("odometry reports %.5f of the last %.0f m driven\n", fScale, fDriven);
   return std::fabs(fScale - 1.0) < 1e-4 ? 0 : 1;
}
