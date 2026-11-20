// Replays a ground-truth track through the drift odometry sensor of an
// installed ARGoS and prints what the sensor reports.
//
//   odometry_replay EXPERIMENT.argos POSITION_DRIFT ORIENTATION_DRIFT < track
//
// stdin: one pose a simulation tick, "x y z qw qx qy qz" (the body's origin
// anchor, as the physics engine hands it to the sensor). stdout: the sensor's
// reading after each tick, in the same form. The experiment only supplies the
// tick length and the random seed; an empty arena will do.
#include <argos3/core/simulator/entity/composable_entity.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/core/simulator/simulator.h>
#include <argos3/plugins/robots/generic/simulator/odometry_default_sensor.h>
#include <cstdio>

using namespace argos;

struct Robot : CComposableEntity {
   Robot() : CComposableEntity(nullptr, "robot") {
      Body = new CEmbodiedEntity(this, "body", CVector3(), CQuaternion());
      AddComponent(*Body);
   }
   std::string GetTypeDescription() const override { return "robot"; }
   CEmbodiedEntity* Body;
};

int main(int argc, char** argv) {
   if(argc != 4) return 2;
   CSimulator& cSimulator = CSimulator::GetInstance();
   cSimulator.SetExperimentFileName(argv[1]);
   cSimulator.LoadExperiment(true);
   Robot cRobot;
   COdometryDriftSensor cSensor;
   cSensor.SetRobot(cRobot);
   TConfigurationNode tNode("odometry");
   tNode.SetAttribute("position_drift", argv[2]);
   tNode.SetAttribute("orientation_drift", argv[3]);
   cSensor.Init(tNode);
   SAnchor& sAnchor = cRobot.Body->GetOriginAnchor();
   double x, y, z, qw, qx, qy, qz;
   while(std::scanf("%lf %lf %lf %lf %lf %lf %lf", &x, &y, &z, &qw, &qx, &qy, &qz) == 7) {
      sAnchor.Position.Set(x, y, z);
      sAnchor.Orientation = CQuaternion(qw, qx, qy, qz);
      cSensor.Update();
      const CVector3& p = cSensor.GetReading().Position;
      const CQuaternion& q = cSensor.GetReading().Orientation;
      std::printf("%.9g %.9g %.9g %.17g %.17g %.17g %.17g\n", p.GetX(), p.GetY(), p.GetZ(),
                  q.GetW(), q.GetX(), q.GetY(), q.GetZ());
   }
   return 0;
}
