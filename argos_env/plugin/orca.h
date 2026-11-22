#ifndef ORCA_H
#define ORCA_H

#include <argos3/core/utility/math/vector3.h>
#include <vector>

using namespace argos;

/*
 * Optimal Reciprocal Collision Avoidance in 3D.
 *
 * J. van den Berg, S. J. Guy, M. Lin, D. Manocha, "Reciprocal n-body
 * collision avoidance", Robotics Research, STAR vol. 70, 2011.
 * The linear programs follow the structure of the authors' RVO2-3D library.
 *
 * Everything is local: a drone needs its own state and the positions and
 * velocities of the neighbors it has heard from.
 */
namespace orca {

   /* Velocities v with (v - Point) . Normal >= 0 are allowed */
   struct SPlane {
      CVector3 Point;
      CVector3 Normal;
   };

   struct SAgent {
      CVector3 Position;
      CVector3 Velocity;
   };

   struct SParams {
      Real TimeHorizon = 3.0;    // s, how far ahead neighbors are avoided
      Real Radius = 0.45;        // m, own radius including safety margin
      Real MaxSpeed = 1.0;       // m/s
      Real TimeStep = 0.1;       // s, used when already overlapping
      size_t MaxNeighbors = 10;  // only the closest ones get a constraint
   };

   /*
    * The ORCA half-space induced by one neighbor, assuming both drones
    * take half of the responsibility for avoiding each other.
    */
   SPlane NeighborPlane(const SAgent& s_self,
                        const SAgent& s_other,
                        const SParams& s_params);

   /*
    * Velocity closest to c_preferred that satisfies all half-spaces and the
    * speed limit. When the constraints are infeasible (very dense traffic),
    * returns the velocity that violates them least.
    * c_extra holds additional half-spaces, e.g. walls.
    */
   CVector3 NewVelocity(const SAgent& s_self,
                        const CVector3& c_preferred,
                        std::vector<SAgent> vec_neighbors,
                        const SParams& s_params,
                        const std::vector<SPlane>& vec_extra = {});

}

#endif
