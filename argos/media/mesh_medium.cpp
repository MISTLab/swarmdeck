#include "media/mesh_medium.h"

#include <argos3/core/simulator/entity/composable_entity.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/space/space.h>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

using namespace argos;

void CSwarmdeckMeshMedium::Init(TConfigurationNode& t_tree) {
   CMedium::Init(t_tree);
   std::string strRobots;
   GetNodeAttribute(t_tree, "robots", strRobots);
   m_vecRobotIds.clear();
   std::stringstream cRobots(strRobots);
   for(std::string strId; std::getline(cRobots, strId, ',');) {
      if(!strId.empty()) m_vecRobotIds.push_back(strId);
   }
   if(m_vecRobotIds.empty()) {
      THROW_ARGOSEXCEPTION("[mesh_medium] no robots listed; set robots=\"id,id,...\"");
   }
   GetNodeAttributeOrDefault(t_tree, "range_m", m_fRangeM, 50.0);
   GetNodeAttributeOrDefault(t_tree, "unlimited", m_bUnlimited, false);
   GetNodeAttributeOrDefault(t_tree, "cap_bandwidth", m_bCapBandwidth, true);
   GetNodeAttributeOrDefault(t_tree, "base_id", m_strBaseId, std::string("base_station"));
   GetNodeAttribute(t_tree, "base_position", m_cBasePosition);
   if(!(std::isfinite(m_fRangeM) && m_fRangeM > 0.0)) {
      THROW_ARGOSEXCEPTION("[mesh_medium] range_m must be finite and positive");
   }
   if(!m_bCapBandwidth && !m_bUnlimited) {
      THROW_ARGOSEXCEPTION("[mesh_medium] cap_bandwidth=\"false\" needs unlimited=\"true\"");
   }
   if(std::find(m_vecRobotIds.begin(), m_vecRobotIds.end(), m_strBaseId) != m_vecRobotIds.end()) {
      THROW_ARGOSEXCEPTION("[mesh_medium] robot id \"" << m_strBaseId
                           << "\" is reserved for the base station");
   }
}

void CSwarmdeckMeshMedium::PostSpaceInit() {
   m_vecBodies.clear();
   for(const std::string& strId : m_vecRobotIds) {
      try {
         auto* pcComposable = dynamic_cast<CComposableEntity*>(&GetSpace().GetEntity(strId));
         if(pcComposable == nullptr) {
            THROW_ARGOSEXCEPTION("Entity \"" << strId << "\" is not composable.");
         }
         m_vecBodies.push_back(&pcComposable->GetComponent<CEmbodiedEntity>("body"));
      }
      catch(CARGoSException& ex) {
         THROW_ARGOSEXCEPTION_NESTED("[mesh_medium] error locating robot \"" << strId << "\".", ex);
      }
   }
   m_unTick = 0;
   ComputeRoutes();
}

void CSwarmdeckMeshMedium::Reset() {
   /* CSimulator::Reset resets the space, and with it the bodies, first. */
   m_unTick = 0;
   ComputeRoutes();
}

void CSwarmdeckMeshMedium::Update() {
   m_unTick = GetSpace().GetSimulationClock();
   ComputeRoutes();
}

void CSwarmdeckMeshMedium::Destroy() {
   m_vecBodies.clear();
   m_vecRoutes.clear();
}

void CSwarmdeckMeshMedium::ComputeRoutes() {
   std::vector<MeshNode> vecNodes;
   vecNodes.reserve(m_vecBodies.size() + 1);
   for(size_t i = 0; i < m_vecBodies.size(); ++i) {
      const CVector3& cPosition = m_vecBodies[i]->GetOriginAnchor().Position;
      vecNodes.push_back({m_vecRobotIds[i], cPosition.GetX(), cPosition.GetY(), cPosition.GetZ()});
   }
   vecNodes.push_back({m_strBaseId, m_cBasePosition.GetX(), m_cBasePosition.GetY(),
                       m_cBasePosition.GetZ()});
   try {
      m_vecRoutes = compute_mesh_routes(vecNodes, m_fRangeM, m_bUnlimited);
   }
   catch(const std::invalid_argument& ex) {
      THROW_ARGOSEXCEPTION("[mesh_medium] " << ex.what());
   }
}

REGISTER_MEDIUM(CSwarmdeckMeshMedium,
                "mesh_medium",
                "SwarmDeck",
                "1.0",
                "Multi-hop connectivity between the robots and a base station.",
                "Every tick, routes (reachability, hops, rate) between every ordered\n"
                "pair of the listed robots and the base station. Links exist up to\n"
                "range_m in 3-D, at 300 Mbps close up falling to 2 Mbps at range_m;\n"
                "a path's rate is its slowest link divided by its hop count.\n"
                "Attributes: robots, range_m (50), unlimited (false), cap_bandwidth\n"
                "(true), base_id (base_station), base_position.\n",
                "Usable");
