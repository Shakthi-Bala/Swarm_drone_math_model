/*
 * Checks the ORCA solver without ARGoS: agents with perfect velocity tracking
 * must never come closer than twice the radius, and must reach their goals.
 */
#include "../plugin/orca.h"
#include <argos3/core/utility/math/rng.h>
#include <cmath>
#include <cstdio>
#include <limits>

struct SResult {
   Real MinSep = std::numeric_limits<Real>::infinity();
   Real Time = 0.0;
   bool Arrived = false;
};

static SResult Simulate(std::vector<CVector3> vec_pos,
                        const std::vector<CVector3>& vec_goal,
                        const orca::SParams& s_params,
                        Real f_max_time) {
   size_t unN = vec_pos.size();
   std::vector<CVector3> vecVel(unN);
   CRandom::CRNG* pcRNG = CRandom::CreateRNG("argos");
   SResult sRes;
   for(Real t = 0.0; t < f_max_time; t += s_params.TimeStep) {
      std::vector<CVector3> vecNext(unN);
      bool bAll = true;
      for(size_t i = 0; i < unN; ++i) {
         CVector3 cPref = vec_goal[i] - vec_pos[i];
         if(cPref.Length() > 0.05) bAll = false;
         if(cPref.Length() > s_params.MaxSpeed) cPref *= s_params.MaxSpeed / cPref.Length();
         /* Small perturbation breaks perfectly symmetric deadlocks */
         cPref += CVector3(pcRNG->Uniform(CRange<Real>(-1e-2, 1e-2)),
                           pcRNG->Uniform(CRange<Real>(-1e-2, 1e-2)),
                           pcRNG->Uniform(CRange<Real>(-1e-2, 1e-2)));
         std::vector<orca::SAgent> vecOthers;
         for(size_t j = 0; j < unN; ++j)
            if(j != i) vecOthers.push_back({ vec_pos[j], vecVel[j] });
         vecNext[i] = orca::NewVelocity({ vec_pos[i], vecVel[i] }, cPref, vecOthers, s_params);
      }
      for(size_t i = 0; i < unN; ++i) {
         vecVel[i] = vecNext[i];
         vec_pos[i] += vecVel[i] * s_params.TimeStep;
      }
      for(size_t i = 0; i < unN; ++i)
         for(size_t j = i + 1; j < unN; ++j)
            sRes.MinSep = std::min(sRes.MinSep, (vec_pos[i] - vec_pos[j]).Length());
      sRes.Time = t;
      if(bAll) { sRes.Arrived = true; break; }
   }
   return sRes;
}

static bool Report(const char* str_name, const SResult& s_res, const orca::SParams& s_params) {
   /* Discrete steps allow a sliver of overlap; 5% of the radius is the tolerance */
   bool bOk = s_res.Arrived && s_res.MinSep > 2.0 * s_params.Radius * 0.95;
   std::printf("%-22s %s  min separation %.3f m (protected %.3f m), %s after %.1f s\n",
               str_name, bOk ? "PASS" : "FAIL", s_res.MinSep, 2.0 * s_params.Radius,
               s_res.Arrived ? "arrived" : "NOT arrived", s_res.Time);
   return bOk;
}

int main() {
   CRandom::CreateCategory("argos", 1);
   orca::SParams sParams;
   bool bOk = true;

   /* Two drones flying straight at each other */
   bOk &= Report("head-on",
                 Simulate({ CVector3(-5, 0, 3), CVector3(5, 0, 3) },
                          { CVector3(5, 0, 3), CVector3(-5, 0, 3) }, sParams, 60.0),
                 sParams);

   /* 50 drones on a sphere swapping to the antipodal point */
   std::vector<CVector3> vecStart, vecGoal;
   const size_t unN = 50;
   const Real fR = 3.5;
   for(size_t k = 0; k < unN; ++k) {
      Real fPhi = std::acos(1.0 - 2.0 * (k + 0.5) / unN);
      Real fTheta = M_PI * (1.0 + std::sqrt(5.0)) * (k + 0.5);
      CVector3 cP(fR * std::cos(fTheta) * std::sin(fPhi),
                  fR * std::sin(fTheta) * std::sin(fPhi),
                  fR * std::cos(fPhi));
      vecStart.push_back(cP + CVector3(0, 0, 4));
      vecGoal.push_back(-cP + CVector3(0, 0, 4));
   }
   bOk &= Report("antipodal sphere (50)", Simulate(vecStart, vecGoal, sParams, 120.0), sParams);

   return bOk ? 0 : 1;
}
