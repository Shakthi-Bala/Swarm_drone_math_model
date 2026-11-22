#include "show_controller.h"
#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <sstream>

/****************************************/
/****************************************/

static CShowController* GetController(buzzvm_t vm) {
   buzzvm_pushs(vm, buzzvm_string_register(vm, "controller", 1));
   buzzvm_gload(vm);
   CShowController* pc = reinterpret_cast<CShowController*>(buzzvm_stack_at(vm, 1)->u.value);
   buzzvm_pop(vm);
   return pc;
}

/* Reads local argument n_idx as a number; returns false (and sets the VM error) otherwise */
static bool GetNumber(buzzvm_t vm, int n_idx, const char* str_fun, Real& f_out) {
   buzzvm_lload(vm, n_idx);
   buzzobj_t o = buzzvm_stack_at(vm, 1);
   buzzvm_pop(vm);
   if(o->o.type == BUZZTYPE_INT)   { f_out = o->i.value; return true; }
   if(o->o.type == BUZZTYPE_FLOAT) { f_out = o->f.value; return true; }
   buzzvm_seterror(vm, BUZZVM_ERROR_TYPE, "%s: argument %d must be a number, got %s",
                   str_fun, n_idx, buzztype_desc[o->o.type]);
   return false;
}

static bool GetIndex(buzzvm_t vm, int n_idx, const char* str_fun, size_t un_max, size_t& un_out) {
   Real f;
   if(!GetNumber(vm, n_idx, str_fun, f)) return false;
   if(f < 0 || static_cast<size_t>(f) >= un_max) {
      buzzvm_seterror(vm, BUZZVM_ERROR_TYPE, "%s: index %d out of range [0,%zu)",
                      str_fun, static_cast<int>(f), un_max);
      return false;
   }
   un_out = static_cast<size_t>(f);
   return true;
}

static void PushVec(buzzvm_t vm, const CVector3& c_v) {
   buzzvm_pusht(vm);
   buzzobj_t t = buzzvm_stack_at(vm, 1);
   const char* keys[3] = { "x", "y", "z" };
   Real vals[3] = { c_v.GetX(), c_v.GetY(), c_v.GetZ() };
   for(int i = 0; i < 3; ++i) {
      buzzvm_push(vm, t);
      buzzvm_pushs(vm, buzzvm_string_register(vm, keys[i], 1));
      buzzvm_pushf(vm, vals[i]);
      buzzvm_tput(vm);
   }
}

/* t[key] for a table object, nil if absent */
static buzzobj_t TableGet(buzzvm_t vm, buzzobj_t t, const char* str_key) {
   buzzvm_push(vm, t);
   buzzvm_pushs(vm, buzzvm_string_register(vm, str_key, 1));
   buzzvm_tget(vm);
   buzzobj_t o = buzzvm_stack_at(vm, 1);
   buzzvm_pop(vm);
   return o;
}

static bool ToReal(buzzobj_t o, Real& f_out) {
   if(o->o.type == BUZZTYPE_INT)   { f_out = o->i.value; return true; }
   if(o->o.type == BUZZTYPE_FLOAT) { f_out = o->f.value; return true; }
   return false;
}

static bool ToVec(buzzvm_t vm, buzzobj_t t, CVector3& c_out) {
   if(t->o.type != BUZZTYPE_TABLE) return false;
   Real x, y, z;
   if(!ToReal(TableGet(vm, t, "x"), x) ||
      !ToReal(TableGet(vm, t, "y"), y) ||
      !ToReal(TableGet(vm, t, "z"), z)) return false;
   c_out.Set(x, y, z);
   return true;
}

static void CollectValues(const void*, void* pv_data, void* pv_out) {
   static_cast<std::vector<buzzobj_t>*>(pv_out)->push_back(*static_cast<buzzobj_t*>(pv_data));
}

/****************************************/
/****************************************/

static int BuzzSetVelocity(buzzvm_t vm) {
   buzzvm_lnum_assert(vm, 3);
   Real v[3];
   for(int i = 0; i < 3; ++i)
      if(!GetNumber(vm, i + 1, "set_velocity(vx,vy,vz)", v[i])) return vm->state;
   GetController(vm)->SetVelocity(CVector3(v[0], v[1], v[2]));
   return buzzvm_ret0(vm);
}

static int BuzzFormationCount(buzzvm_t vm) {
   buzzvm_lnum_assert(vm, 0);
   buzzvm_pushi(vm, GetController(vm)->GetShow().size());
   return buzzvm_ret1(vm);
}

static int BuzzFormationSize(buzzvm_t vm) {
   buzzvm_lnum_assert(vm, 1);
   const TShow& tShow = GetController(vm)->GetShow();
   size_t f;
   if(!GetIndex(vm, 1, "formation_size(f)", tShow.size(), f)) return vm->state;
   buzzvm_pushi(vm, tShow[f].Slots.size());
   return buzzvm_ret1(vm);
}

static int BuzzFormationSlot(buzzvm_t vm) {
   buzzvm_lnum_assert(vm, 2);
   const TShow& tShow = GetController(vm)->GetShow();
   size_t f, i;
   if(!GetIndex(vm, 1, "formation_slot(f,i)", tShow.size(), f)) return vm->state;
   if(!GetIndex(vm, 2, "formation_slot(f,i)", tShow[f].Slots.size(), i)) return vm->state;
   PushVec(vm, tShow[f].Slots[i]);
   return buzzvm_ret1(vm);
}

static int BuzzFormationName(buzzvm_t vm) {
   buzzvm_lnum_assert(vm, 1);
   const TShow& tShow = GetController(vm)->GetShow();
   size_t f;
   if(!GetIndex(vm, 1, "formation_name(f)", tShow.size(), f)) return vm->state;
   buzzvm_pushs(vm, buzzvm_string_register(vm, tShow[f].Name.c_str(), 0));
   return buzzvm_ret1(vm);
}

/*
 * orca_velocity(pref, nbr, params)
 *   pref    preferred velocity {.x, .y, .z}
 *   nbr     {rid: {.p = position, .v = velocity}}, as kept by lib/show.bzz
 *   params  {.tau, .radius, .max_neighbors, .walls}; missing fields keep defaults
 */
static int BuzzOrcaVelocity(buzzvm_t vm) {
   buzzvm_lnum_assert(vm, 3);
   const char* strFun = "orca_velocity(pref, nbr, params)";
   CShowController* pcCtrl = GetController(vm);
   buzzvm_lload(vm, 1); buzzobj_t tPref   = buzzvm_stack_at(vm, 1); buzzvm_pop(vm);
   buzzvm_lload(vm, 2); buzzobj_t tNbr    = buzzvm_stack_at(vm, 1); buzzvm_pop(vm);
   buzzvm_lload(vm, 3); buzzobj_t tParams = buzzvm_stack_at(vm, 1); buzzvm_pop(vm);
   CVector3 cPref;
   if(!ToVec(vm, tPref, cPref) || tNbr->o.type != BUZZTYPE_TABLE || tParams->o.type != BUZZTYPE_TABLE) {
      buzzvm_seterror(vm, BUZZVM_ERROR_TYPE, "%s: expected a vector and two tables", strFun);
      return vm->state;
   }
   orca::SParams sParams;
   sParams.MaxSpeed = pcCtrl->GetMaxSpeed();
   sParams.TimeStep = CPhysicsEngine::GetSimulationClockTick();
   Real f;
   if(ToReal(TableGet(vm, tParams, "tau"), f))           sParams.TimeHorizon = f;
   if(ToReal(TableGet(vm, tParams, "radius"), f))        sParams.Radius = f;
   if(ToReal(TableGet(vm, tParams, "max_neighbors"), f)) sParams.MaxNeighbors = static_cast<size_t>(f);
   bool bWalls = ToReal(TableGet(vm, tParams, "walls"), f) && f != 0.0;

   std::vector<buzzobj_t> vecEntries;
   buzzdict_foreach(tNbr->t.value, CollectValues, &vecEntries);
   std::vector<orca::SAgent> vecNeighbors;
   for(buzzobj_t tEntry : vecEntries) {
      orca::SAgent sAgent;
      if(tEntry->o.type == BUZZTYPE_TABLE &&
         ToVec(vm, TableGet(vm, tEntry, "p"), sAgent.Position) &&
         ToVec(vm, TableGet(vm, tEntry, "v"), sAgent.Velocity))
         vecNeighbors.push_back(sAgent);
   }

   orca::SAgent sSelf = pcCtrl->GetOwnState();
   std::vector<orca::SPlane> vecWalls;
   if(bWalls) {
      /* Side walls and ceiling: never close the remaining gap faster than within tau */
      const CVector3& cRoom = pcCtrl->GetRoomSize();
      const CVector3 cNormals[5] = { -CVector3::X, CVector3::X, -CVector3::Y, CVector3::Y, -CVector3::Z };
      const Real fGaps[5] = {
         cRoom.GetX() / 2 - sSelf.Position.GetX(), cRoom.GetX() / 2 + sSelf.Position.GetX(),
         cRoom.GetY() / 2 - sSelf.Position.GetY(), cRoom.GetY() / 2 + sSelf.Position.GetY(),
         cRoom.GetZ() - sSelf.Position.GetZ() };
      for(int i = 0; i < 5; ++i) {
         Real fClearance = fGaps[i] - sParams.Radius;
         if(fClearance > sParams.TimeHorizon * sParams.MaxSpeed) continue;
         vecWalls.push_back({ -(fClearance / sParams.TimeHorizon) * cNormals[i], cNormals[i] });
      }
   }
   PushVec(vm, orca::NewVelocity(sSelf, cPref, vecNeighbors, sParams, vecWalls));
   return buzzvm_ret1(vm);
}

/****************************************/
/****************************************/

CShowController::CShowController() :
   m_pcSpeed(NULL),
   m_fMaxSpeed(1.0),
   m_fOdomNoise(0.0),
   m_fRadius(0.35),
   m_fCommRange(5.0),
   m_cRoomSize(20.0, 20.0, 8.0),
   m_unNumDrones(0),
   m_bHavePrev(false),
   m_unTick(0),
   m_pcNoiseRNG(NULL) {}

/****************************************/
/****************************************/

void CShowController::Init(TConfigurationNode& t_node) {
   /* Everything below must exist before the base class runs the script */
   try {
      m_pcSpeed = GetActuator<CCI_QuadRotorSpeedActuator>("quadrotor_speed");
      std::string strShow;
      GetNodeAttribute(t_node, "formations_file", strShow);
      m_tShow = LoadShow(strShow);
      GetNodeAttributeOrDefault(t_node, "max_speed",  m_fMaxSpeed,  m_fMaxSpeed);
      GetNodeAttributeOrDefault(t_node, "odom_noise", m_fOdomNoise, m_fOdomNoise);
      GetNodeAttributeOrDefault(t_node, "radius",     m_fRadius,    m_fRadius);
      GetNodeAttributeOrDefault(t_node, "comm_range", m_fCommRange, m_fCommRange);
      GetNodeAttributeOrDefault(t_node, "room_size",  m_cRoomSize,  m_cRoomSize);
      m_unNumDrones = m_tShow[0].Slots.size();
      GetNodeAttributeOrDefault(t_node, "num_drones", m_unNumDrones, m_unNumDrones);
      /* "key=value;key=value", numbers only */
      std::string strParams;
      GetNodeAttributeOrDefault(t_node, "params", strParams, strParams);
      m_vecParams.clear();
      std::stringstream cParams(strParams);
      std::string strItem;
      while(std::getline(cParams, strItem, ';')) {
         size_t unEq = strItem.find('=');
         if(unEq == std::string::npos)
            THROW_ARGOSEXCEPTION("Bad parameter \"" << strItem << "\", expected key=value");
         m_vecParams.emplace_back(strItem.substr(0, unEq), std::stod(strItem.substr(unEq + 1)));
      }
      m_pcNoiseRNG = CRandom::CreateRNG("argos");
   }
   catch(CARGoSException& ex) {
      THROW_ARGOSEXCEPTION_NESTED("Error initializing show controller " << GetId(), ex);
   }
   CBuzzController::Init(t_node);
}

/****************************************/
/****************************************/

void CShowController::Reset() {
   m_cCmdVel = CVector3::ZERO;
   m_cLastCmdVel = CVector3::ZERO;
   m_bHavePrev = false;
   m_cOdomVel = CVector3::ZERO;
   m_unTick = 0;
   CBuzzController::Reset();
}

/****************************************/
/****************************************/

void CShowController::ControlStep() {
   /* Own velocity by finite differences of own position: "odometry" */
   const CVector3& cPos = m_pcPos->GetReading().Position;
   if(m_bHavePrev)
      m_cOdomVel = (cPos - m_cPrevPos) * CPhysicsEngine::GetInverseSimulationClockTick();
   m_cPrevPos = cPos;
   m_bHavePrev = true;
   ++m_unTick;
   /* Commands last one step: a script that stops calling set_velocity() hovers */
   m_cLastCmdVel = m_cCmdVel;
   m_cCmdVel = CVector3::ZERO;
   CBuzzController::ControlStep();
   m_pcSpeed->SetLinearVelocity(m_cCmdVel);
}

/****************************************/
/****************************************/

void CShowController::SetVelocity(const CVector3& c_vel) {
   m_cCmdVel = c_vel;
   if(m_cCmdVel.Length() > m_fMaxSpeed)
      m_cCmdVel *= m_fMaxSpeed / m_cCmdVel.Length();
}

/****************************************/
/****************************************/

void CShowController::UpdateSensors() {
   CBuzzController::UpdateSensors();
   CVector3 cPos = m_pcPos->GetReading().Position;
   if(m_fOdomNoise > 0.0)
      cPos += CVector3(m_pcNoiseRNG->Gaussian(m_fOdomNoise),
                       m_pcNoiseRNG->Gaussian(m_fOdomNoise),
                       m_pcNoiseRNG->Gaussian(m_fOdomNoise));
   m_cOdomPos = cPos;
   CRadians cYaw, cPitch, cRoll;
   m_pcPos->GetReading().Orientation.ToEulerAngles(cYaw, cPitch, cRoll);
   buzzvm_pushs(m_tBuzzVM, buzzvm_string_register(m_tBuzzVM, "odom", 1));
   buzzvm_pusht(m_tBuzzVM);
   buzzobj_t tOdom = buzzvm_stack_at(m_tBuzzVM, 1);
   buzzvm_gstore(m_tBuzzVM);
   TablePut(tOdom, "position", cPos);
   TablePut(tOdom, "velocity", m_cOdomVel);
   TablePut(tOdom, "yaw", cYaw);
   Register("tick", static_cast<SInt32>(m_unTick));
   Register("time", static_cast<Real>(m_unTick * CPhysicsEngine::GetSimulationClockTick()));
}

/****************************************/
/****************************************/

buzzvm_state CShowController::RegisterFunctions() {
   if(CBuzzController::RegisterFunctions() != BUZZVM_STATE_READY)
      return m_tBuzzVM->state;
   struct { const char* Name; buzzvm_funp Fun; } sFuns[] = {
      { "set_velocity",    BuzzSetVelocity },
      { "formation_count", BuzzFormationCount },
      { "formation_size",  BuzzFormationSize },
      { "formation_slot",  BuzzFormationSlot },
      { "formation_name",  BuzzFormationName },
      { "orca_velocity",   BuzzOrcaVelocity },
   };
   for(auto& s : sFuns) {
      buzzvm_pushs(m_tBuzzVM, buzzvm_string_register(m_tBuzzVM, s.Name, 1));
      buzzvm_pushcc(m_tBuzzVM, buzzvm_function_register(m_tBuzzVM, s.Fun));
      buzzvm_gstore(m_tBuzzVM);
   }
   /* Constants known to every drone before the show */
   buzzvm_pushs(m_tBuzzVM, buzzvm_string_register(m_tBuzzVM, "cfg", 1));
   buzzvm_pusht(m_tBuzzVM);
   buzzobj_t tCfg = buzzvm_stack_at(m_tBuzzVM, 1);
   buzzvm_gstore(m_tBuzzVM);
   TablePut(tCfg, "num_drones", static_cast<SInt32>(m_unNumDrones));
   TablePut(tCfg, "max_speed",  m_fMaxSpeed);
   TablePut(tCfg, "radius",     m_fRadius);
   TablePut(tCfg, "comm_range", m_fCommRange);
   TablePut(tCfg, "room_size",  m_cRoomSize);
   TablePut(tCfg, "dt",         static_cast<Real>(CPhysicsEngine::GetSimulationClockTick()));
   buzzvm_pushs(m_tBuzzVM, buzzvm_string_register(m_tBuzzVM, "params", 1));
   buzzvm_pusht(m_tBuzzVM);
   buzzobj_t tParams = buzzvm_stack_at(m_tBuzzVM, 1);
   buzzvm_gstore(m_tBuzzVM);
   for(const auto& cParam : m_vecParams)
      TablePut(tParams, cParam.first, cParam.second);
   return m_tBuzzVM->state;
}

/****************************************/
/****************************************/

REGISTER_CONTROLLER(CShowController, "show_controller");
