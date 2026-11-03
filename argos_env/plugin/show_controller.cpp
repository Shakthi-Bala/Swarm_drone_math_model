#include "show_controller.h"
#include <argos3/core/simulator/physics_engine/physics_engine.h>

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
   return m_tBuzzVM->state;
}

/****************************************/
/****************************************/

REGISTER_CONTROLLER(CShowController, "show_controller");
