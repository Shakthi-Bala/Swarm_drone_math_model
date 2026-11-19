#ifndef SHOW_CONTROLLER_H
#define SHOW_CONTROLLER_H

#include <buzz/argos/buzz_controller.h>
#include <argos3/plugins/robots/generic/control_interface/ci_quadrotor_speed_actuator.h>
#include "formations.h"
#include "orca.h"

/*
 * Buzz controller for one show drone (ARGoS spiri body).
 *
 * Everything a drone knows comes from its own sensors, its radio, or the show
 * file loaded on every drone before launch. Exposed to Buzz:
 *
 *   odom.position, odom.velocity  own state (positioning sensor + optional noise)
 *   odom.yaw
 *   tick, time                    synchronized show clock (steps, seconds)
 *   cfg.*                         fleet/vehicle constants (see Init)
 *   params.*                      experiment parameters (run.py --param key=value)
 *   set_velocity(vx, vy, vz)      velocity command for this step (m/s, world frame)
 *   formation_count()             number of formations, including launch pad 0
 *   formation_size(f)             number of slots in formation f
 *   formation_slot(f, i)          slot i of formation f as {.x, .y, .z}
 *   formation_name(f)             name string
 *   orca_velocity(pref, nbr, p)   ORCA velocity given the preferred one, a
 *                                 neighbor table {rid: {.p, .v}} and parameters
 *                                 {.tau, .radius, .max_neighbors, .walls}
 *
 * Neighbor information is NOT provided here: use the standard Buzz
 * neighbors.broadcast/listen, neighbors.foreach and stigmergy, which go over
 * the range-and-bearing radio with range cfg.comm_range.
 */
class CShowController : public CBuzzController {

public:

   CShowController();
   virtual ~CShowController() {}

   virtual void Init(TConfigurationNode& t_node);
   virtual void Reset();
   virtual void ControlStep();

   void SetVelocity(const CVector3& c_vel);
   const TShow& GetShow() const { return m_tShow; }
   Real GetMaxSpeed() const { return m_fMaxSpeed; }
   const CVector3& GetRoomSize() const { return m_cRoomSize; }
   /* Own state for ORCA: odometry position and the velocity commanded last
      step, which is also what this drone tells its neighbors (lib/show.bzz) */
   orca::SAgent GetOwnState() const { return { m_cOdomPos, m_cLastCmdVel }; }

protected:

   virtual buzzvm_state RegisterFunctions();
   virtual void UpdateSensors();

private:

   CCI_QuadRotorSpeedActuator* m_pcSpeed;
   TShow m_tShow;
   /* Parameters */
   Real m_fMaxSpeed;
   Real m_fOdomNoise;
   Real m_fRadius;
   Real m_fCommRange;
   CVector3 m_cRoomSize;
   UInt32 m_unNumDrones;
   std::vector<std::pair<std::string, Real>> m_vecParams;
   /* State */
   CVector3 m_cCmdVel;
   CVector3 m_cLastCmdVel;
   CVector3 m_cPrevPos;
   CVector3 m_cOdomPos;
   CVector3 m_cOdomVel;
   bool m_bHavePrev;
   UInt32 m_unTick;
   CRandom::CRNG* m_pcNoiseRNG;
};

#endif
