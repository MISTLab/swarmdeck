/**
 * @file mesh_medium.h
 *
 * The simulated robot mesh (spec §9.1) as an ARGoS medium. Every tick it
 * samples the robots' positions and recomputes the routes between every
 * ordered pair of nodes: the robots plus a fixed base station.
 *
 *   <media>
 *     <mesh_medium id="mesh" robots="robot_0,robot_1" range_m="50"
 *                  unlimited="false" cap_bandwidth="true"
 *                  base_id="base_station" base_position="x,y,z" />
 *   </media>
 *
 * There is no `library` attribute: ARGoS ignores one on media
 * (CSimulator::InitMedia only calls CFactory<CMedium>::New). This class is
 * compiled into libswarmdeck_argos, and registers because the controllers'
 * and the loop function's `library=` load that module before the media are
 * created.
 *
 * `cap_bandwidth` is not used here; it is carried for the bridge, whose relay
 * applies the per-pair budget.
 */

#ifndef SWARMDECK_MESH_MEDIUM_H
#define SWARMDECK_MESH_MEDIUM_H

#include "media/mesh_graph.h"

#include <argos3/core/simulator/medium/medium.h>
#include <argos3/core/utility/math/vector3.h>

#include <cstdint>
#include <string>
#include <vector>

namespace argos {
   class CEmbodiedEntity;
}

class CSwarmdeckMeshMedium : public argos::CMedium {

public:

   CSwarmdeckMeshMedium() = default;
   virtual ~CSwarmdeckMeshMedium() {}

   virtual void Init(argos::TConfigurationNode& t_tree) override;
   /* Resolves the robots' bodies, which exist only once the space has. */
   virtual void PostSpaceInit() override;
   virtual void Reset() override;
   virtual void Update() override;
   virtual void Destroy() override;

   /* The routes computed at Tick(): every ordered pair, self pairs included,
    * sorted by source then destination. */
   const std::vector<MeshRoute>& Routes() const { return m_vecRoutes; }
   /* The simulation clock when Routes() was computed; 0 after Init and Reset. */
   uint32_t Tick() const { return m_unTick; }

   double RangeM() const { return m_fRangeM; }
   bool Unlimited() const { return m_bUnlimited; }
   bool CapBandwidth() const { return m_bCapBandwidth; }
   const std::string& BaseId() const { return m_strBaseId; }

private:

   void ComputeRoutes();

   std::vector<std::string> m_vecRobotIds;
   std::vector<argos::CEmbodiedEntity*> m_vecBodies;
   double m_fRangeM = 50.0;
   bool m_bUnlimited = false;
   bool m_bCapBandwidth = true;
   std::string m_strBaseId = "base_station";
   argos::CVector3 m_cBasePosition;
   std::vector<MeshRoute> m_vecRoutes;
   uint32_t m_unTick = 0;
};

#endif
