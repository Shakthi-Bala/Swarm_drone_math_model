#ifndef SHOW_LOOP_FUNCTIONS_H
#define SHOW_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/plugins/robots/spiri/simulator/spiri_entity.h>
#include <fstream>
#include <vector>

using namespace argos;

/*
 * Drone dynamics and ground-truth monitor. Nothing here is visible to the drones.
 *
 * Dynamics: in the installed ARGoS 3.0.0-beta59 package, pointmass3d does not move quadrotors,
 * so each tick this class reads every drone's velocity command (quadrotor_speed
 * actuator) and integrates a velocity-tracking model with acceleration limit
 * max_accel. Drones stay inside the room and above the floor; they pass through
 * each other, so contacts are detected and counted instead.
 *
 * Outputs in output_dir:
 *   metrics.csv     one row per tick: min separation, pairs in contact, totals
 *   collisions.csv  one row per collision onset (drone-drone or drone-wall)
 *   trajectory.csv  positions/velocities of every drone every log_every ticks
 *   summary.json    totals at the end of the experiment
 */
class CShowLoopFunctions : public CLoopFunctions {

public:

   virtual void Init(TConfigurationNode& t_tree);
   virtual void Reset();
   virtual void PostStep();
   virtual void PostExperiment();
   virtual void Destroy();

private:

   void Integrate(Real f_dt);
   void OpenFiles();
   void CloseFiles();

   std::string m_strOutputDir;
   Real m_fCollisionDistance;
   Real m_fWallDistance;
   CVector3 m_cRoomSize;
   UInt32 m_unLogEvery;
   Real m_fMaxAccel;

   std::vector<CSpiriEntity*> m_vecDrones;   // indexed by drone id
   std::vector<CVector3> m_vecPos;          // true state
   std::vector<CVector3> m_vecVel;
   std::vector<CVector3> m_vecPrevPos;
   std::vector<Real> m_vecPathLength;
   std::vector<char> m_vecPairContact;       // N*N upper triangle used
   std::vector<char> m_vecWallContact;
   UInt32 m_unDroneEvents;
   UInt32 m_unWallEvents;
   Real m_fMinSep;
   UInt32 m_unMinSepTick, m_unMinSepA, m_unMinSepB;

   std::ofstream m_cMetrics, m_cCollisions, m_cTrajectory;
};

#endif
