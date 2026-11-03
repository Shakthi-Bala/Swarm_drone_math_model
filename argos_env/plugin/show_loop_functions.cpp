#include "show_loop_functions.h"
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <algorithm>
#include <limits>
#include <sys/stat.h>
#include <argos3/plugins/simulator/entities/quadrotor_entity.h>

/****************************************/
/****************************************/

static UInt32 DroneIndex(const std::string& str_id) {
   size_t unPos = str_id.find_last_of("_");
   return FromString<UInt32>(str_id.substr(unPos == std::string::npos ? 0 : unPos + 1));
}

static const CVector3& Pos(CSpiriEntity* pc) {
   return pc->GetEmbodiedEntity().GetOriginAnchor().Position;
}

/****************************************/
/****************************************/

void CShowLoopFunctions::Init(TConfigurationNode& t_tree) {
   m_strOutputDir = "results";
   m_fCollisionDistance = 0.7;
   m_fWallDistance = 0.35;
   m_cRoomSize.Set(20.0, 20.0, 8.0);
   m_unLogEvery = 5;
   m_fMaxAccel = 2.0;
   GetNodeAttributeOrDefault(t_tree, "output_dir", m_strOutputDir, m_strOutputDir);
   GetNodeAttributeOrDefault(t_tree, "collision_distance", m_fCollisionDistance, m_fCollisionDistance);
   GetNodeAttributeOrDefault(t_tree, "wall_distance", m_fWallDistance, m_fWallDistance);
   GetNodeAttributeOrDefault(t_tree, "room_size", m_cRoomSize, m_cRoomSize);
   GetNodeAttributeOrDefault(t_tree, "log_every", m_unLogEvery, m_unLogEvery);
   GetNodeAttributeOrDefault(t_tree, "max_accel", m_fMaxAccel, m_fMaxAccel);
   mkdir(m_strOutputDir.c_str(), 0755);
   /* Collect drones by numeric id */
   CSpace::TMapPerType& tMap = GetSpace().GetEntitiesByType("spiri");
   for(auto& it : tMap) {
      CSpiriEntity* pc = any_cast<CSpiriEntity*>(it.second);
      UInt32 unIdx = DroneIndex(pc->GetId());
      if(unIdx >= m_vecDrones.size()) m_vecDrones.resize(unIdx + 1, NULL);
      m_vecDrones[unIdx] = pc;
   }
   for(size_t i = 0; i < m_vecDrones.size(); ++i)
      if(!m_vecDrones[i])
         THROW_ARGOSEXCEPTION("Drone ids must be 0..N-1 without gaps; missing " << i);
   Reset();
}

/****************************************/
/****************************************/

void CShowLoopFunctions::Reset() {
   size_t unN = m_vecDrones.size();
   m_vecPos.resize(unN);
   for(size_t i = 0; i < unN; ++i) m_vecPos[i] = Pos(m_vecDrones[i]);
   m_vecVel.assign(unN, CVector3::ZERO);
   m_vecPrevPos = m_vecPos;
   m_vecPathLength.assign(unN, 0.0);
   m_vecPairContact.assign(unN * unN, 0);
   m_vecWallContact.assign(unN, 0);
   m_unDroneEvents = m_unWallEvents = 0;
   m_fMinSep = std::numeric_limits<Real>::infinity();
   m_unMinSepTick = m_unMinSepA = m_unMinSepB = 0;
   OpenFiles();
}

/****************************************/
/****************************************/

void CShowLoopFunctions::OpenFiles() {
   CloseFiles();
   m_cMetrics.open(m_strOutputDir + "/metrics.csv");
   m_cMetrics << "tick,time,min_separation,pairs_in_contact,drone_collisions,wall_collisions\n";
   m_cCollisions.open(m_strOutputDir + "/collisions.csv");
   m_cCollisions << "tick,time,type,a,b,distance\n";
   m_cTrajectory.open(m_strOutputDir + "/trajectory.csv");
   m_cTrajectory << "tick,time,id,x,y,z,vx,vy,vz\n";
}

void CShowLoopFunctions::CloseFiles() {
   if(m_cMetrics.is_open()) m_cMetrics.close();
   if(m_cCollisions.is_open()) m_cCollisions.close();
   if(m_cTrajectory.is_open()) m_cTrajectory.close();
}

/****************************************/
/****************************************/

void CShowLoopFunctions::Integrate(Real f_dt) {
   Real fMaxDv = m_fMaxAccel * f_dt;
   CVector3 cLo(-m_cRoomSize.GetX() / 2, -m_cRoomSize.GetY() / 2, 0.0);
   CVector3 cHi( m_cRoomSize.GetX() / 2,  m_cRoomSize.GetY() / 2, m_cRoomSize.GetZ());
   for(size_t i = 0; i < m_vecDrones.size(); ++i) {
      const CVector3& cCmd = m_vecDrones[i]->GetQuadRotorEntity().GetSpeedControlData().Velocity;
      CVector3 cDv = cCmd - m_vecVel[i];
      if(cDv.Length() > fMaxDv) cDv *= fMaxDv / cDv.Length();
      m_vecVel[i] += cDv;
      CVector3 cNew = m_vecPos[i] + m_vecVel[i] * f_dt;
      /* Walls, floor and ceiling are hard limits */
      for(int k = 0; k < 3; ++k) {
         Real fLo = cLo[k], fHi = cHi[k];
         if(cNew[k] < fLo) { cNew[k] = fLo; m_vecVel[i][k] = 0.0; }
         if(cNew[k] > fHi) { cNew[k] = fHi; m_vecVel[i][k] = 0.0; }
      }
      m_vecPos[i] = cNew;
      m_vecDrones[i]->GetEmbodiedEntity().MoveTo(cNew, CQuaternion(), false, true);
   }
}

/****************************************/
/****************************************/

void CShowLoopFunctions::PostStep() {
   UInt32 unTick = GetSpace().GetSimulationClock();
   Real fDt = CPhysicsEngine::GetSimulationClockTick();
   Real fTime = unTick * fDt;
   size_t unN = m_vecDrones.size();
   Integrate(fDt);
   const std::vector<CVector3>& vecPos = m_vecPos;
   for(size_t i = 0; i < unN; ++i)
      m_vecPathLength[i] += (vecPos[i] - m_vecPrevPos[i]).Length();
   /* Drone-drone separation; a collision is the onset of a contact */
   Real fStepMin = std::numeric_limits<Real>::infinity();
   UInt32 unContacts = 0;
   for(size_t a = 0; a < unN; ++a) {
      for(size_t b = a + 1; b < unN; ++b) {
         Real fD = (vecPos[a] - vecPos[b]).Length();
         if(fD < fStepMin) fStepMin = fD;
         if(fD < m_fMinSep) {
            m_fMinSep = fD; m_unMinSepTick = unTick; m_unMinSepA = a; m_unMinSepB = b;
         }
         char& cContact = m_vecPairContact[a * unN + b];
         if(fD < m_fCollisionDistance) {
            ++unContacts;
            if(!cContact) {
               ++m_unDroneEvents;
               m_cCollisions << unTick << "," << fTime << ",drone," << a << "," << b << "," << fD << "\n";
            }
            cContact = 1;
         }
         else cContact = 0;
      }
   }
   /* Walls and ceiling (room centered on x=y=0, floor at z=0) */
   for(size_t i = 0; i < unN; ++i) {
      const CVector3& p = vecPos[i];
      Real fD = std::min({ m_cRoomSize.GetX() / 2 - Abs(p.GetX()),
                           m_cRoomSize.GetY() / 2 - Abs(p.GetY()),
                           m_cRoomSize.GetZ() - p.GetZ() });
      if(fD < m_fWallDistance) {
         if(!m_vecWallContact[i]) {
            ++m_unWallEvents;
            m_cCollisions << unTick << "," << fTime << ",wall," << i << ",-1," << fD << "\n";
         }
         m_vecWallContact[i] = 1;
      }
      else m_vecWallContact[i] = 0;
   }
   m_cMetrics << unTick << "," << fTime << "," << fStepMin << "," << unContacts << ","
              << m_unDroneEvents << "," << m_unWallEvents << "\n";
   if(m_unLogEvery > 0 && unTick % m_unLogEvery == 0) {
      for(size_t i = 0; i < unN; ++i) {
         const CVector3& v = m_vecVel[i];
         m_cTrajectory << unTick << "," << fTime << "," << i << ","
                       << vecPos[i].GetX() << "," << vecPos[i].GetY() << "," << vecPos[i].GetZ() << ","
                       << v.GetX() << "," << v.GetY() << "," << v.GetZ() << "\n";
      }
   }
   m_vecPrevPos = m_vecPos;
}

/****************************************/
/****************************************/

void CShowLoopFunctions::PostExperiment() {
   size_t unN = m_vecDrones.size();
   Real fTotal = 0.0, fMax = 0.0;
   for(Real f : m_vecPathLength) { fTotal += f; fMax = std::max(fMax, f); }
   std::ofstream cOut(m_strOutputDir + "/summary.json");
   cOut << "{\n"
        << "  \"num_drones\": " << unN << ",\n"
        << "  \"ticks\": " << GetSpace().GetSimulationClock() << ",\n"
        << "  \"time\": " << GetSpace().GetSimulationClock() * CPhysicsEngine::GetSimulationClockTick() << ",\n"
        << "  \"collision_distance\": " << m_fCollisionDistance << ",\n"
        << "  \"max_accel\": " << m_fMaxAccel << ",\n"
        << "  \"drone_collisions\": " << m_unDroneEvents << ",\n"
        << "  \"wall_collisions\": " << m_unWallEvents << ",\n"
        << "  \"min_separation\": " << m_fMinSep << ",\n"
        << "  \"min_separation_tick\": " << m_unMinSepTick << ",\n"
        << "  \"min_separation_pair\": [" << m_unMinSepA << ", " << m_unMinSepB << "],\n"
        << "  \"path_length_total\": " << fTotal << ",\n"
        << "  \"path_length_mean\": " << (unN ? fTotal / unN : 0.0) << ",\n"
        << "  \"path_length_max\": " << fMax << ",\n"
        << "  \"path_length\": [";
   for(size_t i = 0; i < unN; ++i) cOut << (i ? ", " : "") << m_vecPathLength[i];
   cOut << "]\n}\n";
   CloseFiles();
}

void CShowLoopFunctions::Destroy() {
   CloseFiles();
}

/****************************************/
/****************************************/

REGISTER_LOOP_FUNCTIONS(CShowLoopFunctions, "show_loop_functions");
