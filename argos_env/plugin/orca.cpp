#include "orca.h"
#include <algorithm>
#include <cmath>

namespace orca {

   namespace {

      const Real EPSILON = 1e-5;

      struct SLine {
         CVector3 Point;
         CVector3 Direction;
      };

      Real Dot(const CVector3& a, const CVector3& b) { return a.DotProduct(b); }

      CVector3 Cross(const CVector3& a, const CVector3& b) {
         return CVector3(a.GetY() * b.GetZ() - a.GetZ() * b.GetY(),
                         a.GetZ() * b.GetX() - a.GetX() * b.GetZ(),
                         a.GetX() * b.GetY() - a.GetY() * b.GetX());
      }

      /*
       * Direction of c_w, or, when c_w vanishes, a direction perpendicular to the
       * line between the drones. c_w vanishes when the relative velocity points
       * exactly along that line (a perfectly symmetric head-on approach): every
       * sideways escape is then equally short. Cross(relpos, Z) makes both drones
       * pick opposite sides, like a keep-right rule, instead of dividing by zero.
       */
      CVector3 Direction(const CVector3& c_w, const CVector3& c_rel_pos) {
         Real fLen = c_w.Length();
         if(fLen > EPSILON) return c_w / fLen;
         CVector3 cSide = Cross(c_rel_pos, CVector3::Z);
         if(cSide.SquareLength() <= EPSILON) cSide = Cross(c_rel_pos, CVector3::X);  // stacked vertically
         return cSide.Normalize();
      }

      /* How far v is on the wrong side of the plane; <= 0 means satisfied */
      Real Violation(const SPlane& s_plane, const CVector3& c_v) {
         return Dot(s_plane.Point - c_v, s_plane.Normal);
      }

      /*
       * Optimize along a line inside the speed sphere, subject to planes [0, un_count).
       * b_direction: c_opt is a direction to go as far as possible along,
       * otherwise a point to get as close as possible to.
       */
      bool SolveOnLine(const std::vector<SPlane>& vec_planes, size_t un_count,
                       const SLine& s_line, Real f_radius,
                       const CVector3& c_opt, bool b_direction, CVector3& c_result) {
         Real fDot = Dot(s_line.Point, s_line.Direction);
         Real fDisc = fDot * fDot + f_radius * f_radius - s_line.Point.SquareLength();
         if(fDisc < 0.0) return false;  // line misses the speed sphere
         Real fT0 = -fDot - std::sqrt(fDisc);
         Real fT1 = -fDot + std::sqrt(fDisc);
         for(size_t i = 0; i < un_count; ++i) {
            Real fNum = Dot(vec_planes[i].Point - s_line.Point, vec_planes[i].Normal);
            Real fDen = Dot(s_line.Direction, vec_planes[i].Normal);
            if(fDen * fDen <= EPSILON) {
               if(fNum > 0.0) return false;  // parallel and on the wrong side
               continue;
            }
            Real fT = fNum / fDen;
            if(fDen > 0.0) fT0 = std::max(fT0, fT);
            else           fT1 = std::min(fT1, fT);
            if(fT0 > fT1) return false;
         }
         Real fT;
         if(b_direction) fT = Dot(c_opt, s_line.Direction) > 0.0 ? fT1 : fT0;
         else            fT = std::clamp(Dot(s_line.Direction, c_opt - s_line.Point), fT0, fT1);
         c_result = s_line.Point + fT * s_line.Direction;
         return true;
      }

      /* Optimize on plane un_plane inside the speed sphere, subject to planes [0, un_plane) */
      bool SolveOnPlane(const std::vector<SPlane>& vec_planes, size_t un_plane, Real f_radius,
                        const CVector3& c_opt, bool b_direction, CVector3& c_result) {
         const SPlane& sPlane = vec_planes[un_plane];
         Real fDist = Dot(sPlane.Point, sPlane.Normal);
         if(fDist * fDist > f_radius * f_radius) return false;  // plane misses the sphere
         Real fDiskRadiusSq = f_radius * f_radius - fDist * fDist;
         CVector3 cCenter = fDist * sPlane.Normal;
         if(b_direction) {
            CVector3 cInPlane = c_opt - Dot(c_opt, sPlane.Normal) * sPlane.Normal;
            Real fLenSq = cInPlane.SquareLength();
            c_result = fLenSq <= EPSILON ? cCenter
                                         : cCenter + std::sqrt(fDiskRadiusSq / fLenSq) * cInPlane;
         }
         else {
            c_result = c_opt + Dot(sPlane.Point - c_opt, sPlane.Normal) * sPlane.Normal;
            if(c_result.SquareLength() > f_radius * f_radius) {
               CVector3 cFromCenter = c_result - cCenter;
               c_result = cCenter + std::sqrt(fDiskRadiusSq / cFromCenter.SquareLength()) * cFromCenter;
            }
         }
         for(size_t i = 0; i < un_plane; ++i) {
            if(Violation(vec_planes[i], c_result) <= 0.0) continue;
            /* Move to the intersection line of plane i and this plane */
            CVector3 cDir = Cross(vec_planes[i].Normal, sPlane.Normal);
            if(cDir.SquareLength() <= EPSILON) return false;  // parallel: this plane is infeasible
            cDir.Normalize();
            CVector3 cToLine = Cross(cDir, sPlane.Normal);
            SLine sLine;
            sLine.Direction = cDir;
            sLine.Point = sPlane.Point +
               (Dot(vec_planes[i].Point - sPlane.Point, vec_planes[i].Normal) /
                Dot(cToLine, vec_planes[i].Normal)) * cToLine;
            if(!SolveOnLine(vec_planes, i, sLine, f_radius, c_opt, b_direction, c_result))
               return false;
         }
         return true;
      }

      /* Incremental 3D LP. Returns the index of the first plane that made it infeasible,
         or the number of planes on success. */
      size_t Solve(const std::vector<SPlane>& vec_planes, Real f_radius,
                   const CVector3& c_opt, bool b_direction, CVector3& c_result) {
         if(b_direction)
            c_result = c_opt * f_radius;
         else if(c_opt.SquareLength() > f_radius * f_radius)
            c_result = CVector3(c_opt).Normalize() * f_radius;
         else
            c_result = c_opt;
         for(size_t i = 0; i < vec_planes.size(); ++i) {
            if(Violation(vec_planes[i], c_result) <= 0.0) continue;
            CVector3 cPrevious = c_result;
            if(!SolveOnPlane(vec_planes, i, f_radius, c_opt, b_direction, c_result)) {
               c_result = cPrevious;
               return i;
            }
         }
         return vec_planes.size();
      }

      /*
       * Infeasible case: find the velocity minimizing the largest violation,
       * by solving a 4D LP as a sequence of 3D LPs in the space of plane i.
       */
      void SolveLeastViolation(const std::vector<SPlane>& vec_planes, size_t un_first,
                               Real f_radius, CVector3& c_result) {
         Real fWorst = 0.0;
         for(size_t i = un_first; i < vec_planes.size(); ++i) {
            if(Violation(vec_planes[i], c_result) <= fWorst) continue;
            std::vector<SPlane> vecProjected;
            for(size_t j = 0; j < i; ++j) {
               SPlane sPlane;
               CVector3 cDir = Cross(vec_planes[j].Normal, vec_planes[i].Normal);
               if(cDir.SquareLength() <= EPSILON) {
                  if(Dot(vec_planes[i].Normal, vec_planes[j].Normal) > 0.0) continue;  // same direction
                  sPlane.Point = 0.5 * (vec_planes[i].Point + vec_planes[j].Point);
               }
               else {
                  CVector3 cToLine = Cross(cDir, vec_planes[i].Normal);
                  sPlane.Point = vec_planes[i].Point +
                     (Dot(vec_planes[j].Point - vec_planes[i].Point, vec_planes[j].Normal) /
                      Dot(cToLine, vec_planes[j].Normal)) * cToLine;
               }
               sPlane.Normal = (vec_planes[j].Normal - vec_planes[i].Normal).Normalize();
               vecProjected.push_back(sPlane);
            }
            CVector3 cPrevious = c_result;
            if(Solve(vecProjected, f_radius, vec_planes[i].Normal, true, c_result) < vecProjected.size())
               c_result = cPrevious;  // only reachable through rounding errors
            fWorst = Violation(vec_planes[i], c_result);
         }
      }

   }

   /****************************************/
   /****************************************/

   SPlane NeighborPlane(const SAgent& s_self,
                        const SAgent& s_other,
                        const SParams& s_params) {
      CVector3 cRelPos = s_other.Position - s_self.Position;
      CVector3 cRelVel = s_self.Velocity - s_other.Velocity;
      Real fDistSq = cRelPos.SquareLength();
      Real fR = 2.0 * s_params.Radius;
      Real fRSq = fR * fR;
      CVector3 cW, cU;
      SPlane sPlane;
      if(fDistSq > fRSq) {
         /* Velocity obstacle: cone truncated by a sphere of radius R/tau around relpos/tau */
         Real fInvTau = 1.0 / s_params.TimeHorizon;
         cW = cRelVel - fInvTau * cRelPos;
         Real fWLenSq = cW.SquareLength();
         Real fDot = Dot(cW, cRelPos);
         if(fDot < 0.0 && fDot * fDot > fRSq * fWLenSq) {
            /* Closest boundary point is on the truncating sphere */
            sPlane.Normal = Direction(cW, cRelPos);
            cU = (fR * fInvTau - std::sqrt(fWLenSq)) * sPlane.Normal;
         }
         else {
            /* Closest boundary point is on the side of the cone */
            Real fA = fDistSq;
            Real fB = Dot(cRelPos, cRelVel);
            Real fC = cRelVel.SquareLength() -
                      Cross(cRelPos, cRelVel).SquareLength() / (fDistSq - fRSq);
            Real fT = (fB + std::sqrt(std::max(0.0, fB * fB - fA * fC))) / fA;
            cW = cRelVel - fT * cRelPos;
            sPlane.Normal = Direction(cW, cRelPos);
            cU = (fR * fT - cW.Length()) * sPlane.Normal;
         }
      }
      else {
         /* Already overlapping: separate within one time step */
         Real fInvDt = 1.0 / s_params.TimeStep;
         cW = cRelVel - fInvDt * cRelPos;
         sPlane.Normal = Direction(cW, cRelPos);
         cU = (fR * fInvDt - cW.Length()) * sPlane.Normal;
      }
      sPlane.Point = s_self.Velocity + 0.5 * cU;
      return sPlane;
   }

   /****************************************/
   /****************************************/

   CVector3 NewVelocity(const SAgent& s_self,
                        const CVector3& c_preferred,
                        std::vector<SAgent> vec_neighbors,
                        const SParams& s_params,
                        const std::vector<SPlane>& vec_extra) {
      auto fnCloser = [&s_self](const SAgent& a, const SAgent& b) {
         return (a.Position - s_self.Position).SquareLength() <
                (b.Position - s_self.Position).SquareLength();
      };
      if(vec_neighbors.size() > s_params.MaxNeighbors) {
         std::partial_sort(vec_neighbors.begin(),
                           vec_neighbors.begin() + s_params.MaxNeighbors,
                           vec_neighbors.end(), fnCloser);
         vec_neighbors.resize(s_params.MaxNeighbors);
      }
      std::vector<SPlane> vecPlanes(vec_extra);
      for(const SAgent& sOther : vec_neighbors) {
         /* Coincident drones give no direction to separate in */
         if((sOther.Position - s_self.Position).SquareLength() < EPSILON) continue;
         vecPlanes.push_back(NeighborPlane(s_self, sOther, s_params));
      }
      CVector3 cResult;
      size_t unFailed = Solve(vecPlanes, s_params.MaxSpeed, c_preferred, false, cResult);
      if(unFailed < vecPlanes.size())
         SolveLeastViolation(vecPlanes, unFailed, s_params.MaxSpeed, cResult);
      return cResult;
   }

}
